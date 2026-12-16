"""Create the folder for the car as a copy of config/TEMPLATE."""
import shutil

from forza_config_ros.config import car_config_dir


def run(args) -> None:
    destination = car_config_dir(args.car)
    if destination.exists():
        raise SystemExit(f'{destination} already exists!')
    shutil.copytree(car_config_dir('TEMPLATE'), destination)
    print(f'Created {destination}')
