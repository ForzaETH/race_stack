import os
from contextlib import redirect_stdout
from generate_parameter_library_py.generate_python_module import run as generate_parameter_module
from setuptools import find_packages, setup
from glob import glob

package_name = 'overtake_planner'

# Generate the parameter modules of the nodes from their YAML definitions
here = os.path.dirname(os.path.realpath(__file__))
with open(os.devnull, 'w') as devnull, redirect_stdout(devnull):
    for node in ('overtake_planner',):
        generate_parameter_module(
            os.path.join(here, package_name, f'{node}_parameters_codegen.py'),
            os.path.join(here, 'config', f'{node}_parameters.yaml'))


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ForzaETH',
    maintainer_email='contact@forzaeth.ch',
    description='Overtaking planner',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'overtake_node = overtake_planner.overtake_node:main',
            'overtake_planner = overtake_planner.overtake_planner_node:main',
        ],
    },
)
