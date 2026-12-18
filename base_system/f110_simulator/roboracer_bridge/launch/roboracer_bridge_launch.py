# MIT License

# Copyright (c) 2020 Hongrui Zheng
# Adapted from f1tenth_gym_ros/launch/gym_bridge_launch.py.

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""The RoboRacer sim in place of the gym: same nodes as gym_bridge_launch.py, roboracer_bridge as the bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    map_yaml_path = LaunchConfiguration('map_yaml_path')
    sim_setup_params = os.path.join(get_package_share_directory('stack_master'), 'config', 'SIM', 'sim.yaml')

    def bridge_setup(context):
        # named 'bridge' so the bridge: section of sim.yaml applies, as for gym_bridge
        overrides = LaunchConfiguration('sim_overrides').perform(context)
        return [Node(
            package='roboracer_bridge',
            executable='roboracer_bridge',
            name='bridge',
            output='screen',  # the sim server's log (and errors) come through the bridge
            parameters=[sim_setup_params] + ([overrides] if overrides else []) + [
                {'map_path': map_yaml_path,
                 'racecar_version': LaunchConfiguration('racecar_version'),
                 'floor': LaunchConfiguration('floor'),
                 'viewer_port': LaunchConfiguration('viewer_port')}],
        )]

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=[
            '-d', os.path.join(get_package_share_directory('stack_master'), 'config', 'SIM', 'sim.rviz'),
            '--ros-args', '--log-level', 'warn'],
    )
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        output='screen',
        arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[{'yaml_filename': map_yaml_path},
                    {'topic': 'map'},
                    {'frame_id': 'map'},
                    {'use_sim_time': True}],
    )
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[{'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['map_server']}],
    )
    ego_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', os.path.join(
            get_package_share_directory('f1tenth_gym_ros'), 'config', 'ego_racecar.xacro')]), value_type=str)}],
        remappings=[('/robot_description', 'ego_robot_description')],
    )
    map_to_odom_broadcaster = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_yaml_path', description="Path to map YAML file. Passed in via top-level launchfile."),
        DeclareLaunchArgument(
            'racecar_version', default_value='SIM', description="Car whose dynamics are simulated: 'SIM' / 'NUCx'"),
        DeclareLaunchArgument('floor', default_value='dubi', description="Floor of the car tires"),
        DeclareLaunchArgument('rviz', default_value='true', description="RViz"),
        DeclareLaunchArgument('viewer_port', default_value='8900',
                              description="Port of the sim's 3D browser viewer, 0: off"),
        DeclareLaunchArgument(
            'sim_overrides', default_value='',
            description="Optional YAML (bridge: ros__parameters: ...) applied on top of stack_master/config/SIM/sim.yaml"),
        rviz_node,
        OpaqueFunction(function=bridge_setup),
        nav_lifecycle_node,
        map_server_node,
        map_to_odom_broadcaster,
        ego_robot_publisher,
    ])
