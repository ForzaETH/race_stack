from glob import glob

from setuptools import setup

package_name = 'roboracer_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        # Run in the sim's own Python env (uv), not ROS code: installed as data for the bridge to find
        ('share/' + package_name + '/sim', glob('sim/*.py')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ForzaETH',
    maintainer_email='contact@forzaeth.ch',
    description='Bridge for using the RoboRacer sim (roboracer_sim) in ROS2, a drop-in for f1tenth_gym_ros',
    license='MIT',
    entry_points={
        'console_scripts': [
            'roboracer_bridge = roboracer_bridge.roboracer_bridge:main',
        ],
    },
)
