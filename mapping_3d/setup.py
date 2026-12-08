import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mapping_3d'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ForzaETH',
    maintainer_email='contact@forzaeth.ch',
    description='3D mapping with GLIM',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mapping_3d_node = mapping_3d.mapping_3d_node:main'
        ],
    },
)
