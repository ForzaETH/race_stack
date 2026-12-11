"""
Gearing and motor specs for the ERPM gains and to set driving limits in vesc.yaml.

The ERPM gain is a starting value, then measured in the servo step.
"""

import math
from forza_config_ros.config import car_config_dir
from .utils import ask, update_yaml


def run(args) -> None:
    print('Drivetrain: use values from the car and the motor specifications\n')
    pinion = ask('pinion teeth')
    spur = ask('spur gear teeth')
    diff_ring = ask('diff ring gear teeth (enter 1 if the spur drives the diff directly)')
    diff_drive = ask('diff drive gear teeth (enter 1 if the spur drives the diff directly)')
    r_wheel = ask('loaded wheel radius [m]')
    poles = ask('motor poles')
    kv = ask('motor KV')
    v_full = ask('battery voltage when full [V]')
    current_max = ask('current limit [A] (lower of motor and VESC rating)')

    internal = diff_ring / diff_drive
    ratio = spur / pinion * internal  #  final drive ratio

    # ERPM = gain · speed + offset => gain = (ERPM - offset) / speed (offset = 0.0)
    # wheel_rpm = speed / (2 · π · r_wheel) · 60
    # motor_rpm = wheel_rpm · ratio
    # ERPM = motor_rpm · n_pole_pairs = motor_rpm · poles / 2
    # => gain = motor_rpm · poles / (2 · speed)  = wheel_rpm · ratio · poles / (2 · speed) =
    # = 60 · ratio · poles / (4 · π · r_wheel)
    gain = 60 * ratio * poles / (4 * math.pi * r_wheel)

    # KV is RPM / V under no load. At full voltage: motor_rpm = kv · v_full => ERPM = kv · v_full · poles / 2
    erpm_max = kv * v_full * poles / 2
    top_speed = erpm_max / gain
    print(f'  gear ratio {ratio:.3f}, erpm gain {gain:.1f}, no-load top speed {top_speed:.1f} m/s')

    print('\nDriving limits, start low and raise them once the car is tuned.')
    v_fwd = ask('forward speed limit [m/s]')
    v_rev = ask('reverse speed limit [m/s]')
    acc = ask('acceleration and deceleration limit [m/s^2]')

    if max(v_fwd, v_rev) > top_speed:
        raise SystemExit(f'speed limit above the no-load top speed {top_speed:.1f} m/s')

    car_dir = car_config_dir(args.car)
    update_yaml(car_dir / 'vesc.yaml', {
        '/**': {'ros__parameters': {
            'speed_to_erpm_gain': round(gain, 1),
            'speed_min': -float(round(erpm_max)), 'speed_max': float(round(erpm_max)),
            'current_max': current_max,
        }},
        'actuation_manager': {'ros__parameters': {
            'speed_min': -v_rev, 'speed_max': v_fwd, 'max_acceleration': acc, 'max_deceleration': acc,
        }},
    })
    # full throttle stick = the forward limit
    update_yaml(car_dir / 'joy_teleop.yaml', {'joy_teleop': {'ros__parameters': {'human_control': {
        'axis_mappings': {'drive-speed': {'scale': v_fwd}}}}}})
    # the planners plan within the same limits as the car is allowed to drive: raise both together
    update_yaml(car_dir / 'car_model.yaml', {
        'C_v': round(gain, 1), 'C_0v': 0.0,
        'v_max': v_fwd, 'v_min': -v_rev, 'a_max': acc, 'a_min': -acc,
    })
    # the MPC must not plan what actuation_manager clips away
    update_yaml(car_dir / 'single_track_mpc_params.yaml', {
        'v_max': v_fwd, 'a_min': -acc, 'a_min_start': -acc, 'a_max': acc, 'a_max_start': acc,
    })
