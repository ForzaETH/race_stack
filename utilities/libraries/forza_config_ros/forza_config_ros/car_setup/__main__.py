"""
Set up a new car's configs from scratch in stack_master/config/<car_name>
Do these steps in order, as some depend on the previous results to compute the correct results.

    ros2 run forza_config_ros car_setup --car <car> init
    (fill in static_transforms.yaml by hand)
    ros2 run forza_config_ros car_setup --car <car> geometry
    ros2 run forza_config_ros car_setup --car <car> motor
    ros2 run forza_config_ros car_setup --car <car> servo
    ros2 run forza_config_ros car_setup --car <car> imu
"""
import argparse
from . import geometry, imu, init, motor, servo

STEPS = [
    ('init', init, 'create the car folder from config/TEMPLATE'),
    ('geometry', geometry, 'mass, centre of gravity, size, yaw inertia -> car_model.yaml'),
    ('motor', motor, 'gearing, motor, limits -> vesc.yaml, car_model.yaml, joy_teleop.yaml, MPC'),
    ('servo', servo, 'straight, erpm gain, end stops, lock angles, servo lag and rate -> vesc.yaml, car_model.yaml, joy_teleop.yaml, MPC'),
    ('imu', imu, 'gyro bias and scale -> imu.yaml'),
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--car', required=True, help='folder under stack_master/config, e.g. BEE1')
    sub = parser.add_subparsers(dest='cmd', required=True)
    for name, module, help_text in STEPS:
        sub.add_parser(name, help=help_text).set_defaults(func=module.run)

    args = parser.parse_args()
    args.func(args)


if __name__ == '__main__':
    main()
