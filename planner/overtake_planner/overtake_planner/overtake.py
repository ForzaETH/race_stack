"""
Overtaking logic: opponent prediction and safety-checking plans.

Pure Python (no ROS).
"""

from dataclasses import dataclass
import numpy as np
from numba import njit
from typing import NamedTuple


@dataclass
class Trajectory:
    """Where a car will be, and when."""
    t: np.ndarray   # time from now [s]
    s: np.ndarray   # position along the raceline [m]
    d: np.ndarray   # sideways offset from the raceline [m]
    v: np.ndarray   # speed along the raceline [m/s]


def travel_time(s: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Time [s] at which a car reaches each point driving throgh positions s [m] at speeds v [m/s]"""
    v_avg = (v[:-1] + v[1:]) / 2
    # Timestep: step [s] = distance [m] / average speed [m/s]
    return np.concatenate([np.zeros(1), np.cumsum(np.diff(s) / v_avg)])


def predict_opponent(
    s_seen: float,
    age: float,
    gp_s: np.ndarray,
    gp_d: np.ndarray,
    gp_v: np.ndarray,
    track_length: float,
    duration: float,
    ds: float = 0.05
) -> Trajectory:
    """
    Step the opponent from where we saw it, according to the line and speed given by the GP prediction.

        - s_seen: where perception saw it [m]
        - age: how long ago perception saw it [s]
        - gp_s, gp_d, gp_v: the learned lap lateral offset [m] and speed [m/s] at track positions gp_s [m]
        - duration: how far ahead to predict (step) [s]
    """

    # Upper bound using the top seen speed
    distance = gp_v.max() * (duration + age)
    s = s_seen + np.arange(0.0, distance + ds, ds)

    # Obtain GP predictions
    d = np.interp(s, gp_s, gp_d, period=track_length)
    v = np.interp(s, gp_s, gp_v, period=track_length)
    v = np.maximum(v, 0.1)  # guard to not divide by 0
    t = travel_time(s, v) - age

    return Trajectory(t, s, d, v)


@dataclass
class EgoCar:
    length: float       # bumper to bumper [m]
    width: float        # [m]
    wheelbase: float    # rear to front axle [m]


class Limits(NamedTuple):
    """How hard we drive, taken from our raceline at its current speed."""
    accel: float    # [m/s^2]
    brake: float    # [m/s^2]
    lateral: float  # [m/s^2]
    speed: float    # [m/s]


def raceline_limits(v_full: np.ndarray, ax_full: np.ndarray, kappa: np.ndarray, v_scaled: np.ndarray) -> Limits:
    """
    The hardest accelerating, braking and cornering our scaled raceline asks for, over the entire lap.

        - v_full, ax_full: speed [m/s] and acceleration [m/s^2] of the unscaled raceline
        - kappa: curvature [1/m]
        - v_scaled: the speed we really drive [m/s]
    """
    ax = ax_full * (v_scaled / v_full) ** 2  # scale speed by x => scale accel by x^2
    return Limits(
        accel=float(ax.max()),
        brake=float(-ax.min()),
        lateral=float((v_scaled**2 * np.abs(kappa)).max()),  # a = v^2 / r
        speed=float(v_scaled.max())
    )


@njit(cache=True)
def follow_speeds(v_now: float, v_line: np.ndarray, ds: float, limits: Limits) -> np.ndarray:
    """
    Our speed [m/s] every ds metres: as close to v_line as the acceleration limits allow.

        - v_now: our speed at the start [m/s]
        - v_line: the speed we want at each point [m/s]
    """
    v = np.empty_like(v_line)
    v[0] = max(v_now, 0.1)
    for i in range(len(v) - 1):
        # v^2 = v_0^2 + 2 * a * ds
        fastest = np.sqrt(v[i]**2 + 2 * limits.accel * ds)
        slowest = np.sqrt(max(v[i]**2 - 2 * limits.brake * ds, 0.1**2))
        v[i + 1] = min(max(v_line[i + 1], slowest), fastest)
    return v


def raceline_plan(
    s_now: float,
    v_now: float,
    line_s: np.ndarray,
    line_v: np.ndarray,
    track_length: float,
    limits: Limits,
    duration: float,
    ds: float = 0.05
) -> Trajectory:
    """
    The plan if the ego simply drives the raceline from this point.

        - s_now, v_now: our position [m] and speed [m/s]
        - line_s, line_v: the scaled raceline's positions [m] and speed [m/s]
        - duration: how far ahead to plan [s]
    """
    # Upper bound to cover the duration. At least 0.1 m/s, the slowest follow_speeds goes: when we stand still
    distance = max(v_now, line_v.max(), 0.1) * duration
    s = s_now + np.arange(0.0, distance + ds, ds)
    v_line = np.interp(s, line_s, line_v, period=track_length)

    # Race at the raceline speed, capped at the acceleration limits
    v = follow_speeds(v_now, v_line, ds, limits)

    t = travel_time(s, v)
    keep = t <= duration
    return Trajectory(t[keep], s[keep], np.zeros(keep.sum()), v[keep])


def check_plan(plan: Trajectory, opponent: Trajectory, track_length: float,
               ego: EgoCar, p, margins: bool = True) -> tuple[bool, bool]:
    """
    Checks whether the plan keeps out of a box around the opponent for the whole trajectory.

        - plan: our trajectory (in base_link frame) from now
        - opponent: predicted trajectory (middle of the car, from perception)
        - p: planner parameters
        - margins: keep the safety margins, or (False) only check that the cars don't touch
    """
    # Positions of the opponent at each moment of the plan
    s_opp = np.interp(plan.t, opponent.t, opponent.s)
    d_opp = np.interp(plan.t, opponent.t, opponent.d)

    # Middle to middle gap: gap > 0 => opponent is ahead
    gap = s_opp - (plan.s + ego.wheelbase / 2)
    gap -= track_length * np.round(gap[0] / track_length)  # handle wrap around
    side = np.abs(d_opp - plan.d)

    # Box is defined as half of each car + margin. Where we are in front of the opponent, it
    # grows with the distance they drive: their predicted speed may be off, and we can't react there
    need_side = (ego.width + max(p.car_width_range)) / 2
    need_behind = (ego.length + max(p.car_length_range)) / 2
    need_ahead = need_behind
    if margins:
        need_side += p.margin_side
        need_behind += p.margin_length
        # distance = where they are predicted to be at each point in in the plan - where they are now
        # We assume our prediction gets worse with distance
        need_ahead = need_behind + p.prediction_error * (s_opp - s_opp[0])

    # Safe: if any one of the conditions hold
    beside = side >= need_side
    behind = gap >= need_behind
    ahead = -gap >= need_ahead
    return bool(np.all(beside | behind | ahead)), bool(ahead[-1])  # clear (safe) + plan ends ahead of the opponent
