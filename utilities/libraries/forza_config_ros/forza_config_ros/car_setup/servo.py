"""
Servo and erpm gain, measured by driving slowly in one session -> vesc.yaml, car_model.yaml, joy_teleop.yaml, MPC.

curvature := dΨ / ds (change of direction angle / unit of path )
=> (chain rule) curvature := dΨ / dt · dt / ds = (dΨ/dt) / (ds/dt) = yaw rate / speed
We can use the IMU for this!

steering_angle = atan(wheelbase · curvature) (kinematic bicycle model)

    1. We find the servo value for straight by probing around 0.5 and calculating how much it drifts over 2 m. Going
       left => curvature > 0, going right => curvature < 0, straight => curvature = 0. Then based on the obtained
       drifts we fit a line with least squares. The 0 crossing is the centre value.

    2. To empirically obtain the ERPM gain, we drive a known distance and count how far the motor turned. The distance
       travelled is the difference of the LiDAR range before and after the run (median straight ahead, averaged over
       1 s at standstill, needs to point towards a wall). The VESC tachometer counts 6 per electrical revolution, i.e.

       electrical_revolutions = counts / 6 =>
       electrical_revolutions_per_m = counts / 6 / travelled_distance_in_m

       The gain is electrical revolutions per minute at 1 m/s;

       gain = counts / 6 / travelled_distance_in_m · 60 = 10 · counts / travelled_distance_in_m

    3. The servo endstops are computed by sending commands to the servo (controllable with arrows). When the servo
       buzzes, back off once, drive at it (up/down) to measure the lock angle from the curvature, then enter. The gain
       then follows from both locks:

       steering_angle_to_servo_gain = (servo_left − servo_right) / (angle_left + angle_right)

    4. To compute how fast the steering follows a command (critical for MPC), we drive straight for some time and then
       command a servo angle. We record the yaw rate and speed throughout the procedure. We have:

       angle(t) = atan(wheelbase · curvature) = atan(wheelbase · |yaw_rate| / |speed|)

       tau_steer is computed as the time to reach 63% of the final angle. The maximum steering rate is computed as the
       angle change from 10% to 90% of the final angle, divided by the time it took.
"""
import math
import numpy as np
import statistics

import yaml

from forza_config_ros.config import car_config_dir

from .rig import RUN_TIME, Rig, nudge
from .utils import update_yaml

PROBE = 0.03          # servo values either side of the middle for the first two straight-search runs
MAX_DRIFT = 0.02      # [m] over 2 m: straight enough
MAX_RUNS = 6
MAX_HEADING = math.radians(3.0)  # an erpm run that turned more than this is rejected
T_STEP = 1.5          # [s] into the run, after speeding up, the servo steps
STEP_SHARE = 0.6      # step to 60 % of the way to one lock


def drive_print(rig, servo, direction):
    curvature = rig.drive(servo, direction)
    print(f'  servo {servo:.3f}: drift {200 * curvature:+.1f} cm over 2 m')
    return curvature


def find_straight(rig):
    """Drive forward and backward, probing values around 0.5 PWM. Then fit a line and take the 0-crossing."""
    points, direction = [], 1
    for servo in (0.5 - PROBE, 0.5 + PROBE):
        points.append((servo, drive_print(rig, servo, direction)))
        direction = -direction
    while len(points) < MAX_RUNS:
        # Fit a line using least squares
        servo, curvature = zip(*points)
        slope, intercept = np.polyfit(servo, curvature, 1).tolist()
        s0 = -intercept / slope
        curvature = drive_print(rig, s0, direction)
        points.append((s0, curvature))
        direction = -direction
        if abs(2 * curvature) < MAX_DRIFT:
            return s0, slope
    raise SystemExit('no straight value found: is the servo moving? check the drift numbers above')


def measure_erpm(rig, s0):
    """2 runs towards the wall and 2 back at the straight servo value, returns the mean gain."""
    gains = []
    for direction in (1, -1, 1, -1):
        range_before, tacho_before = rig.wall_distance(s0), rig.tacho
        curvature = drive_print(rig, s0, direction)
        range_after, tacho_after = rig.wall_distance(s0), rig.tacho

        lidar = abs(range_before - range_after)
        counts = abs(tacho_after - tacho_before)
        heading = abs(curvature) * lidar
        print(f'  lidar {lidar:.3f} m, spec-gain estimate {10 * counts / rig.erpm_gain:.3f} m, '
              f'heading change {math.degrees(heading):.1f} deg')
        if heading > MAX_HEADING:
            print('  rejected: the run was not straight')
            continue
        gains.append(10 * counts / lidar)
    if len(gains) < 2:
        raise SystemExit('fewer than 2 straight erpm runs: nothing written')
    gain = statistics.mean(gains)
    print(f'  erpm gain {gain:.1f} (spec {rig.erpm_gain:.1f}, {100 * (gain / rig.erpm_gain - 1):+.1f} %), '
          f'runs spread {100 * (max(gains) - min(gains)) / gain:.1f} %')
    return gain


def first_time(angles, level):
    """First time after the step at which the angle reaches level."""
    t = next((t for t, a in angles if a >= level), None)
    if t is None:
        raise SystemExit('the steering never reached the step angle: check the servo step')
    return t


def step_response(rig, wheelbase, s0, target, direction):
    """Drive straight, step the servo to target, return (tau, rate, final angle)."""
    samples = rig.record(lambda t: s0 if t < T_STEP else target, direction)
    angles = [(t - T_STEP, math.atan(wheelbase * abs(w) / abs(v)))
              for t, w, v in samples if t >= T_STEP and abs(v) > 0.2]
    final = statistics.mean(a for t, a in angles if t > RUN_TIME - T_STEP - 0.5)
    tau = first_time(angles, 0.632 * final)
    rate = 0.8 * final / (first_time(angles, 0.9 * final) - first_time(angles, 0.1 * final))
    return tau, rate, final


def run(args) -> None:
    car_dir = car_config_dir(args.car)
    wheelbase = yaml.safe_load((car_dir / 'car_model.yaml').read_text())['wheelbase']
    erpm_gain = yaml.safe_load((car_dir / 'vesc.yaml').read_text())['/**']['ros__parameters']['speed_to_erpm_gain']
    if wheelbase is None or erpm_gain is None:
        raise SystemExit('run geometry and motor first')

    print('Mark the start position (tape), car facing a flat wall ~3 m away, nothing in between,\n'
          '~1.5 m free to the sides and ~2 m behind.\n'
          'Keep it still for 2 s (gyro bias).')
    rig = Rig(erpm_gain)
    try:
        rig.measure_bias(0.5)
        input('\nSTRAIGHT: the car drives short runs forward and back by itself. Enter to start '
              '(Ctrl+C stops)...')
        s0, slope = find_straight(rig)
        print(f'  straight at servo {s0:.3f}')

        input('\nERPM: put the car back on the start mark, facing the wall. It drives 2 runs towards the wall '
              'and 2 back. Enter to start...')
        erpm_gain = measure_erpm(rig, s0)
        rig.erpm_gain = erpm_gain  # speeds from here on are measured ones

        lock, curvature = {}, {}
        for side in ('left', 'right'):
            while curvature.get(side) is None:
                lock[side], curvature[side] = nudge(
                    rig, lock.get(side, s0),
                    f'{side.upper()} LOCK: nudge to just before the servo buzzes, then drive up and down '
                    '(forward and back) to measure.',
                    left=1 if slope > 0 else -1)  # curvature > 0 is left, so the slope says which way is left

        delta = {side: math.atan(wheelbase * abs(curvature[side])) for side in lock}
        gain = (lock['left'] - lock['right']) / (delta['left'] + delta['right'])

        target = s0 + STEP_SHARE * (max(lock.values()) - s0)
        input('\nDYNAMICS: put the car back on the start mark, facing the wall. It drives straight, then steers. '
              '2 runs, forward and back. Enter to start...')
        taus, rates = [], []
        for direction in (1, -1):
            tau, rate, final = step_response(rig, wheelbase, s0, target, direction)
            taus.append(tau)
            rates.append(rate)
            print(f'  angle {final:.3f} rad (servo mapping says {abs((target - s0) / gain):.3f}), '
                  f'tau {tau:.3f} s, rate {rate:.2f} rad/s')
    finally:
        rig.close()

    centre_gain = 1 / (abs(slope) * wheelbase)
    print(f'  angle left {delta["left"]:.3f} rad, right {delta["right"]:.3f} rad')
    print(f'  gain from the locks {abs(gain):.4f}, around straight {centre_gain:.4f} '
          '(a large difference means the steering linkage is not linear)')
    tau, rate = statistics.mean(taus), statistics.mean(rates)
    print(f'  tau_steer {tau:.3f} s, max steering rate {rate:.2f} rad/s')

    steering_max = (lock['left'] - s0) / gain
    steering_min = (lock['right'] - s0) / gain
    max_angle = min(steering_max, -steering_min)

    update_yaml(car_dir / 'vesc.yaml', {
        '/**': {'ros__parameters': {
            'speed_to_erpm_gain': round(erpm_gain, 1),
            'steering_angle_to_servo_gain': round(gain, 4), 'steering_angle_to_servo_offset': round(s0, 4),
            'servo_min': round(min(lock.values()), 4), 'servo_max': round(max(lock.values()), 4),
        }},
        'actuation_manager': {'ros__parameters': {
            'steering_min': round(steering_min, 4), 'steering_max': round(steering_max, 4),
            'max_steering_rate': round(rate, 2),
        }},
    })
    update_yaml(car_dir / 'car_model.yaml', {
        'C_v': round(erpm_gain, 1), 'C_d': round(gain, 4), 'C_0d': round(s0, 4),
        'max_steering_angle': round(max_angle, 4),
        'min_radius_curv_m': round(wheelbase / math.tan(max_angle), 3),
        'tau_steer': round(tau, 4), 'max_steering_velocity': round(rate, 2),
    })
    # the MPC must not plan what actuation_manager clips away
    update_yaml(car_dir / 'single_track_mpc_params.yaml', {
        'delta_min': round(steering_min, 4), 'delta_max': round(steering_max, 4),
        'ddelta_min': -round(rate, 2), 'ddelta_max': round(rate, 2),
    })
    # full steering stick reaches the lock on both sides (actuation_manager clips the shorter side)
    update_yaml(car_dir / 'joy_teleop.yaml', {'joy_teleop': {'ros__parameters': {'human_control': {
        'axis_mappings': {'drive-steering_angle': {'scale': round(max(steering_max, -steering_min), 4)}}}}}})
