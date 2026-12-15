"""
Finds a way past the opponent.

Pure Python (no ROS).
"""

from dataclasses import dataclass
from typing import NamedTuple
import casadi as ca
import numpy as np
from numba import njit

from overtake_planner.overtake import EgoCar, Limits, Trajectory, check_plan, raceline_plan


@dataclass
class Track:
    """The track ahead of us, cut into slices."""
    s: np.ndarray       # position of each slice along the raceline [m]
    kappa: np.ndarray   # curvature of the raceline [1/m], > 0 => left turn
    d_min: np.ndarray   # how far right of the raceline is driveable [m]
    d_max: np.ndarray   # how far left [m]
    nose_min: np.ndarray    # the same for the corners of our nose, when the rear axle is at this slice [m]
    nose_max: np.ndarray


def track_ahead(
    s_now: float,
    length: float,
    ds: float,
    line_s: np.ndarray,
    line_kappa: np.ndarray,
    d_left: np.ndarray,
    d_right: np.ndarray,
    track_length: float,
    ego: EgoCar,
    margin_wall: float
) -> Track:
    """
    Cut the next length metres into slices of ds metres.

        - line_s, line_kappa: the raceline's positions [m] and curvature [1/m]
        - d_left, d_right: distance from the raceline to the walls [m]
    """
    # Never ask for more room than the raceline itself has
    margin = min(margin_wall, d_left.min() - ego.width / 2, d_right.min() - ego.width / 2)

    s = s_now + np.arange(0.0, length + ds, ds)
    kappa = np.interp(s, line_s, line_kappa, period=track_length)
    left, right = (np.interp(s, line_s, d, period=track_length) - margin for d in (d_left, d_right))

    # Where the nose is, the raceline has already turned away from straight ahead: by kappa * nose^2 / 2
    nose = (ego.wheelbase + ego.length) / 2
    turned = kappa * nose**2 / 2
    nose_left, nose_right = (np.interp(s + nose, line_s, d, period=track_length) - margin for d in (d_left, d_right))
    return Track(s=s, kappa=kappa,
                 d_min=ego.width / 2 - right, d_max=left - ego.width / 2,
                 nose_min=turned - nose_right, nose_max=turned + nose_left)


@njit(cache=True)
def drive_step(v: float, accel: float, d: float, d_next: float, ds: float,
               kappa: float, limits: Limits) -> tuple[float, float, bool]:
    """
    Drive one slice: from d to d_next at constant acceleration.

        - v, accel: our speed [m/s] and acceleration [m/s^2], < 0 = braking
        - ds, kappa: length of the slice [m] and curvature of the raceline there [1/m]

    Returns the time it takes [s], the speed at the end [m/s], and whether the car can do it.
    """

    # Inside is shorter, outside is longer
    path = np.hypot(ds * (1 - kappa * d), d_next - d)

    v_next = np.sqrt(max(v**2 + 2 * accel * path, 0.1**2))  # v^2 = v0^2 + 2 * a * distance
    time = path / ((v + v_next) / 2)

    # Grip is shared between braking and cornering
    lateral = v**2 * abs(kappa / (1 - kappa * d))  # a = v^2 / r => a = v^2 * kappa
    grip = (accel / limits.brake)**2 + (lateral / limits.lateral)**2  # friction circle

    # Braking + cornering can add up to more than 1.0, add some tolerance. Above that it's beyond the car's limits
    tolerance = 1.03
    ok = grip <= tolerance and accel <= tolerance * limits.accel and v_next <= tolerance * limits.speed
    return time, v_next, ok


# Check the box for collisions at these moments within a step
CHECKS = (0.25, 0.5, 0.75, 1.0)

# Time between two predicted positions in the box [s]
BOX_DT = 0.01


class Box(NamedTuple):
    """The opponent's predicted drive, and how much room they need (matches check_plan)."""
    t: np.ndarray   # time from now [s]
    s: np.ndarray   # their position [m]
    d: np.ndarray   # offset from the raceline [m]
    s_now: float    # where they are now [m]
    side: float     # room beside them, middle to middle [m]
    behind: float   # room behind them [m]

    # The room in front of them grows by this much per metre they drive (as
    # the prediction error propagates, if speed prediction is off)
    growth: float


@njit(cache=True)
def step_is_clear(t: float, time: float, s: float, ds: float, d: float, d_next: float, box: Box) -> bool:
    """
    Whether we stay out of the (opponent) box during one step.

        - t, time: when the step starts, and how long it takes [s]
        - s: the middle of our car at the start of the step [m]
    """
    for part in CHECKS:
        # The prediction is evenly spaced in time, so we can calculate the index
        i = min(int((t + part * time - box.t[0]) / BOX_DT + 0.5), len(box.t) - 1)
        s_opp, d_opp = box.s[i], box.d[i]

        # Compute the gap along and across the raceline
        gap = s_opp - (s + part * ds)
        side = abs(d_opp - (d + part * (d_next - d)))

        # Room ahead grows as speed prediction errors propagate
        ahead = box.behind + box.growth * (s_opp - box.s_now)

        if side < box.side and -ahead < gap < box.behind:
            return False
    return True


# Cut the track into a grid
D_GRID = np.arange(-15, 16) * 0.1      # Offset from the raceline [m]
PACE_GRID = np.arange(5, 12) * 0.1      # Speed as a fraction of the raceline's speed
LATE_GRID = np.arange(-20, 41) * 0.1    # How long after the opponent we reach a slice [s]


@njit(cache=True)
def nearest(grid: np.ndarray, value: float) -> int:
    """Index of the grid value closest to value."""
    i = int(round((value - grid[0]) / (grid[1] - grid[0])))
    return min(max(i, 0), len(grid) - 1)


@njit(cache=True)
def search(s, kappa, d_min, d_max, v_line, d_now, v_now, limits, box):
    """
    Dynamic Programming: try stepping from every state, slice by slice. For each state, keep
    only the earliest (fastest) arrival.

        - s: the middle of our car at each slice [m]
        - v_line: the raceline's speed at each slice [m/s]

    Returns for each state: the arrival time, the speed, and where we came from.
    """
    shape = (len(s), len(D_GRID), len(PACE_GRID), len(LATE_GRID))

    # Initialize the grid with inf => we can't reach it
    arrival = np.full(shape, np.inf)
    speed = np.zeros(shape)
    came_from = np.zeros(shape + (3,), np.int16)

    # When the opponent reaches each slice
    opp_passes = np.interp(s, box.s, box.t)

    # Start from the current pose and current timestamp
    start = (0, nearest(D_GRID, d_now), nearest(PACE_GRID, v_now / v_line[0]), nearest(LATE_GRID, -opp_passes[0]))
    arrival[start] = 0.0
    speed[start] = v_now

    for i in range(len(s) - 1):
        ds = s[i + 1] - s[i]
        for a, b, c in zip(*np.where(arrival[i] < np.inf)):
            t, v = arrival[i, a, b, c], speed[i, a, b, c]
            d = d_now if i == 0 else D_GRID[a]

            # For each slice, how to change the speed? We could try all possible
            # accelerations, but that would be too long. Instead, we try 4 options:
            # brake hard (limited by strongest braking in the raceline), brake gently, hold pace, or accelerate hard
            same_pace = ((v * v_line[i + 1] / v_line[i])**2 - v**2) / (2 * ds)
            accels = (-limits.brake, -limits.brake / 2, same_pace, limits.accel)

            for a_next in range(max(a - 4, 0), min(a + 5, len(D_GRID))):
                d_next = D_GRID[a_next]
                if not d_min[i + 1] <= d_next <= d_max[i + 1]:
                    continue
                for accel in accels:
                    # Step forward
                    time, v_next, ok = drive_step(v, accel, d, d_next, ds, kappa[i], limits)
                    if not ok:
                        continue
                    state = (i + 1, a_next, nearest(PACE_GRID, v_next / v_line[i + 1]),
                             nearest(LATE_GRID, t + time - opp_passes[i + 1]))

                    # Keep this approach if it the best we found
                    if t + time < arrival[state] and step_is_clear(t, time, s[i], ds, d, d_next, box):
                        arrival[state] = t + time
                        speed[state] = v_next
                        came_from[state] = (a, b, c)
    return arrival, speed, came_from


# Slices after the pass is over, as room for the smooth line to settle on the raceline
ROOM = 4


def opponent_box(s_now: float, opponent: Trajectory, track_length: float, ego: EgoCar, p) -> Box:
    """
    The box to stay out of, the same as in check_plan.

        - s_now: our position [m]
        - opponent: predicted trajectory (middle of the car)
        - p: planner parameters
    """
    # Find the opponent's position in the same lap
    s_opp = np.interp(0.0, opponent.t, opponent.s)
    lap = track_length * np.round((s_opp - (s_now + ego.wheelbase / 2)) / track_length)

    # Evenly spaced in time, for step_is_clear
    t = np.arange(opponent.t[0], opponent.t[-1], BOX_DT)
    return Box(t=t, s=np.interp(t, opponent.t, opponent.s) - lap, d=np.interp(t, opponent.t, opponent.d),
               s_now=s_opp - lap,
               side=(ego.width + max(p.car_width_range)) / 2 + p.margin_side,
               behind=(ego.length + max(p.car_length_range)) / 2 + p.margin_length,
               growth=p.prediction_error)


def rough_line(track: Track, v_line: np.ndarray, d_now: float, v_now: float,
               box: Box, ego: EgoCar, limits: Limits) -> Trajectory | None:
    """
    The fastest way to the end of the track ahead that stays out of the opponent's box and ends on the raceline.

        - v_line: the raceline's speed at each slice [m/s]
        - d_now, v_now: ego offset from the raceline [m] and speed [m/s]
    """
    # Base link is the rear axle, the box needs the middle
    middle = track.s + ego.wheelbase / 2

    # Run the DP and compute the grid
    arrival, speed, came_from = search(middle, track.kappa, track.d_min, track.d_max,
                                       v_line, d_now, v_now, limits, box)

    # Earliest arrival on the raceline, for each slice
    on_line = nearest(D_GRID, 0.0)
    earliest = arrival[:, on_line].min(axis=(1, 2))

    # The pass is over at the first slice where we are on the raceline and ahead of them
    s_opp = (middle - box.behind + box.growth * box.s_now) / (1 + box.growth)
    over = np.flatnonzero(earliest < np.interp(s_opp, box.s, box.t, left=-1.0))
    if len(over) == 0:
        return None
    last = min(over[0] + ROOM, len(track.s) - 1)
    if np.isinf(earliest[last]):
        last = over[0]
    b, c = np.unravel_index(np.argmin(arrival[last, on_line]), arrival[last, on_line].shape)
    state = (on_line, b, c)

    # Run up the chain to get the rough line
    t, d, v = np.zeros((3, last + 1))
    for i in reversed(range(last + 1)):
        t[i], d[i], v[i] = arrival[i][state], D_GRID[state[0]], speed[i][state]
        state = tuple(came_from[i][state])
    d[0] = d_now

    return Trajectory(t, track.s[:last + 1], d, v)


class Rules(NamedTuple):
    """Rules to stay out of the box at each slice. Only the switched on rules count."""
    behind: np.ndarray          # True: stay behind them, so arrive after
    arrive_after: np.ndarray    # [s]
    ahead: np.ndarray           # True: stay ahead of them, so arrive before ...
    arrive_before: np.ndarray   # [s]
    beside: np.ndarray          # True: stay beside them


def choose_rules(s: np.ndarray, t: np.ndarray, d: np.ndarray, v: np.ndarray, box: Box) -> Rules:
    """
    Decide from a line whether we are behind, beside or ahead of the opponent, at each slice.

        - s: the middle of our car at each slice [m]
        - t, d, v: the line's time [s], offset [m] and speed [m/s] at each slice
    """

    # Behind: ego gets here after the opponent
    arrive_after = np.interp(s + box.behind, box.s, box.t, left=-1.0)

    # Ahead: we get here before they are too close. That distance grows as they drive:
    # s - s_opp = behind + growth * (s_opp - s_now), solved for s_opp. -1 = they are already too close
    s_opp = (s - box.behind + box.growth * box.s_now) / (1 + box.growth)
    arrive_before = np.interp(s_opp, box.s, box.t, left=-1.0)

    # By how many metres the line breaks each rule (negative = it keeps it)
    broken = np.array([(arrive_after - t) * v,
                       (t - arrive_before) * v,
                       box.side - np.abs(d - np.interp(t, box.t, box.d))])

    # Between two slices the same rule must hold at both ends, otherwise we could cut the box's corner.
    # Take the least broken rule. If several are kept: the first one
    between = np.maximum(broken[:, :-1], broken[:, 1:])
    rule = np.argmin(np.maximum(between, 0.0), axis=0)
    behind, ahead, beside = (np.append(rule == i, False) | np.append(False, rule == i) for i in range(3))
    return Rules(behind, arrive_after, ahead, arrive_before, beside)


# Seconds we give up for smoother steering
SMOOTHNESS = 0.5

# Seconds it costs to cut 1 m into the box
CUT_PRICE = 20.0

# Extra room to the box [m]
SPARE = 0.015


def smooth_line(
        track: Track,
        rough: Trajectory,
        v_end: float,
        heading_now: float,
        box: Box,
        ego: EgoCar,
        limits: Limits,
        max_curvature: float) -> tuple[Trajectory, float] | None:
    """
    The fastest steerable line, using the DP estimated rough line as an initial guess.

        - track: finer slices than the rough line's
        - v_end: raceline speed at the last slice [m/s]
        - heading_now: our heading relative to the raceline [rad]
        - max_curvature: tightest turn the car can steer [1/m]

    Returns the line and how far it cuts into the box [m].
    """
    ds = track.s[1] - track.s[0]
    n = len(track.s)
    d_rough, v_rough, t_rough = (np.interp(track.s, rough.s, x) for x in (rough.d, rough.v, rough.t))

    # Solver changes values at each slice and what happens between slices
    opti = ca.Opti()
    d, heading, v, t = (opti.variable(n) for _ in range(4))
    curvature, accel = opti.variable(n - 1), opti.variable(n - 1)

    # Metres we drive per metre of raceline, at each slice and on average between two slices
    stretch = (1 - track.kappa * d) / ca.cos(heading)
    path = ds * (stretch[:-1] + stretch[1:]) / 2
    sideways = stretch * ca.sin(heading)
    raceline_turn = ds * (track.kappa[:-1] + track.kappa[1:]) / 2

    # Constraints: each slice follows from the one before it
    opti.subject_to(d[1:] == d[:-1] + ds * (sideways[:-1] + sideways[1:]) / 2)
    opti.subject_to(heading[1:] == heading[:-1] + curvature * path - raceline_turn)
    opti.subject_to(v[1:]**2 == v[:-1]**2 + 2 * accel * path)
    opti.subject_to(t[1:] == t[:-1] + path / ((v[:-1] + v[1:]) / 2))

    # Constraints: start where we are, end on the raceline
    for x, start in ((d, rough.d[0]), (heading, heading_now), (v, rough.v[0]), (t, 0.0)):
        opti.subject_to(x[0] == start)
    opti.subject_to(d[-1] == 0)
    opti.subject_to(heading[-1] == 0)
    opti.subject_to(v[-1] <= v_end)

    # Constraints: stay on the track and within the car's limits (same as in drive_step)
    tolerance = 1.03
    opti.subject_to(opti.bounded(track.d_min[1:], d[1:], track.d_max[1:]))

    # The nose swings out when we drive at an angle: keep its corners off the walls too
    nose = d + (ego.wheelbase + ego.length) / 2 * ca.sin(heading)
    half_width = ego.width / 2 * ca.cos(heading)
    opti.subject_to(nose[1:] - half_width[1:] >= track.nose_min[1:])
    opti.subject_to(nose[1:] + half_width[1:] <= track.nose_max[1:])
    opti.subject_to(opti.bounded(-max_curvature, curvature, max_curvature))
    opti.subject_to(opti.bounded(-1.0, heading, 1.0))
    opti.subject_to(opti.bounded(0.1, v, tolerance * limits.speed))
    opti.subject_to(accel <= tolerance * limits.accel)
    lateral = v[:-1]**2 * curvature
    opti.subject_to((accel / limits.brake)**2 + (lateral / limits.lateral)**2 <= tolerance)

    # Constraints: stay out of the opponent box. Slack: can cut into the box, but at high cost
    rules = choose_rules(track.s + ego.wheelbase / 2, t_rough, d_rough, v_rough, box)
    cut = opti.variable(n)
    opti.subject_to(cut >= 0)
    i = np.flatnonzero(rules.behind)
    if len(i):
        opti.subject_to((t[i] - rules.arrive_after[i]) * v_rough[i] >= SPARE - cut[i])
    i = np.flatnonzero(rules.ahead)
    if len(i):
        opti.subject_to((rules.arrive_before[i] - t[i]) * v_rough[i] >= SPARE - cut[i])
    i = np.flatnonzero(rules.beside)
    if len(i):
        # Their offset when we get there: as for the rough line, corrected for arriving earlier or later
        d_opp = np.interp(t_rough, box.t, box.d)
        drift = (np.interp(t_rough + 0.05, box.t, box.d) - d_opp) / 0.05    # [m/s]
        side = np.sign(d_rough - d_opp)                                     # 1: we pass on the left, -1: right
        d_opp_then = d_opp[i] + drift[i] * (t[i] - t_rough[i])
        opti.subject_to(side[i] * (d[i] - d_opp_then) >= box.side + SPARE - cut[i])

    # Objective: arrive as early as possible, without jerking the steering
    steering_changes = ca.sumsqr(curvature[1:] - curvature[:-1]) / ds
    opti.minimize(t[-1] + SMOOTHNESS * steering_changes + CUT_PRICE * ca.sum1(cut))

    # Initial guess from the DP rough line
    opti.set_initial(d, d_rough)
    opti.set_initial(v, v_rough)
    opti.set_initial(t, t_rough)
    opti.set_initial(curvature, track.kappa[:-1])

    opti.solver('ipopt', {'print_time': False}, {'print_level': 0, 'sb': 'yes', 'max_iter': 300})
    try:
        solution = opti.solve()
    except RuntimeError:
        return None
    line = Trajectory(solution.value(t), track.s, solution.value(d), solution.value(v))
    return line, float(solution.value(cut).max())


@dataclass
class Raceline:
    """The scaled raceline, all the way around the track."""
    s: np.ndarray           # position [m]
    v: np.ndarray           # speed [m/s]
    kappa: np.ndarray       # curvature [1/m]
    d_left: np.ndarray      # distance to the left wall [m]
    d_right: np.ndarray     # distance to the right wall [m]
    length: float           # length of the lap [m]


def find_pass(s_now: float, d_now: float, heading_now: float, v_now: float, opponent: Trajectory,
              raceline: Raceline, ego: EgoCar, limits: Limits, max_curvature: float, p) -> Trajectory | None:
    """
    Find a way past the opponent that check_plan accepts. None if there is none.

        - s_now, d_now: our position along and offset from the raceline [m]
        - heading_now: our heading relative to the raceline [rad]
        - opponent: predicted trajectory (middle of the car)
        - max_curvature: tightest turn the car can steer [1/m]
        - p: planner parameters
    """
    # Look as far ahead as we would get on the raceline
    on_raceline = raceline_plan(s_now, v_now, raceline.s, raceline.v, raceline.length, limits, p.plan_duration)
    one_lap = raceline.length - v_now * p.solve_time - 1.0
    distance = min(on_raceline.s[-1] - s_now, one_lap)
    coarse, fine = (track_ahead(s_now, distance, ds, raceline.s, raceline.kappa, raceline.d_left,
                    raceline.d_right, raceline.length, ego, p.margin_wall) for ds in (1.0, 0.25))

    v_coarse, v_fine = (np.interp(track.s, raceline.s, raceline.v, period=raceline.length) for track in (coarse, fine))

    box = opponent_box(s_now, opponent, raceline.length, ego, p)
    line = rough_line(coarse, v_coarse, d_now, v_now, box, ego, limits)

    if line is None:
        return None

    # Smooth it, up to where the pass is over
    keep = fine.s <= line.s[-1] + 1e-6
    fine = Track(*(x[keep] for x in (fine.s, fine.kappa, fine.d_min, fine.d_max, fine.nose_min, fine.nose_max)))
    v_fine = v_fine[keep]
    for _ in range(3):
        result = smooth_line(fine, line, v_fine[-1], heading_now, box, ego, limits, max_curvature)
        if result is None:
            return None
        line, cut = result
        if cut < 0.005:
            break

    t = np.arange(0.0, line.t[-1], 0.05)
    plan = Trajectory(t, *(np.interp(t, line.t, x) for x in (line.s, line.d, line.v)))
    clear, passes = check_plan(plan, opponent, raceline.length, ego, p)
    return plan if clear and passes else None
