"""VESC gyro calibration -> imu.yaml: bias at standstill, scale from turning the car by hand.

Scale: the car is turned N full turns on the spot, so the true angle is exactly N * 360 deg.
The gyro is integrated on all three axes, so the IMU mounting does not matter.
"""
import math

import yaml

from forza_config_ros.config import car_config_dir

from .rig import Rig, hold_until_enter
from .utils import update_yaml

BIAS_TIME = 30.0  # [s]
TURNS = 5


def integrated(rig):
    """Raw gyro angle [rad] and IMU stamp [s] at this moment."""
    return list(rig.gyro_angle), rig.imu_time


def run(args) -> None:
    car_dir = car_config_dir(args.car)
    vesc = yaml.safe_load((car_dir / 'vesc.yaml').read_text())['/**']['ros__parameters']
    if vesc['speed_to_erpm_gain'] is None:
        raise SystemExit('run motor first')
    s0 = vesc['steering_angle_to_servo_offset'] or 0.5

    rig = Rig(vesc['speed_to_erpm_gain'])
    try:
        print(f'BIAS: car on the floor, motor off, nobody touching it: {BIAS_TIME:.0f} s.')
        hold_until_enter(rig, s0, 'Enter to start...')
        angle0, t0 = integrated(rig)
        while rig.imu_time - t0 < BIAS_TIME:
            rig.send(s0)
        angle1, t1 = integrated(rig)
        bias = [(b - a) / (t1 - t0) for a, b in zip(angle0, angle1)]
        print(f'  gyro bias {[round(b, 5) for b in bias]} rad/s')

        print(f'\nSCALE: line the car up with a mark on the floor, then turn it by hand '
              f'{TURNS} full turns on the spot, either way, and line it up again.')
        hold_until_enter(rig, s0, 'Enter when lined up, then start turning...')
        angle0, t0 = integrated(rig)
        hold_until_enter(rig, s0, f'Enter after {TURNS} turns, lined up again...')
        angle1, t1 = integrated(rig)
    finally:
        rig.close()

    turned = math.sqrt(sum((b - a - bias_i * (t1 - t0)) ** 2 for a, b, bias_i in zip(angle0, angle1, bias)))
    scale = TURNS * 2 * math.pi / turned
    print(f'  gyro measured {math.degrees(turned):.1f} deg for {TURNS * 360} deg: scale {scale:.4f}')

    update_yaml(car_dir / 'imu.yaml', {'imu_to_base': {'ros__parameters': {
        'gyro_bias': [round(b, 6) for b in bias], 'gyro_scale': round(scale, 4),
    }}})
