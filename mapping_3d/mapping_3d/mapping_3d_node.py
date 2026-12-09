import os
import shutil
import subprocess
import signal
from pathlib import Path
import numpy as np
import open3d as o3d

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.node import Node
from std_srvs.srv import Trigger

from mapping_3d.map_server_3d import MapServer3D


class Mapping3DNode(Node):

    def __init__(self):
        super().__init__('mapping_3d_node')
        self.map_name = self.declare_parameter('map_name', 'latest').get_parameter_value().string_value
        self.glim_config = self.declare_parameter('glim_config', '').value

        self.map_dir = Path(os.environ['MAPS_DIR']) / self.map_name
        self.bag_dir = self.map_dir / 'bag'

        if self.map_name == 'latest' and self.map_dir.exists():
            backup_dir = Path(os.environ['MAPS_DIR']) / 'backup'
            if backup_dir.exists():
                shutil.rmtree(backup_dir)
            shutil.move(str(self.map_dir), str(backup_dir))

        self.map_dir.mkdir(parents=True)

        # Bag the data and build the map offline
        self.finished = False
        self.create_service(Trigger, '~/save', self.save_cb)

        topics = self.declare_parameter('topics', [
            '/livox/lidar', '/livox/imu', '/tf_static',
            '/scan', '/sensors/core', '/sensors/imu/raw',
        ]).get_parameter_value().string_array_value

        self.recorder = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(self.bag_dir), *topics])
        self.get_logger().info(
            f"Recording to {self.bag_dir}. Use 'ros2 service call /mapping_3d_node/save std_srvs/srv/Trigger' to save the map.")

    def save_cb(self, request, response):
        # Stop bagging
        self.recorder.send_signal(signal.SIGINT)
        self.finished = True
        self.recorder.wait()
        response.success = True
        response.message = f'Bagging stopped, building the map in {self.map_dir}.'
        return response

    def build_map(self):
        dump_dir = self.map_dir / 'glim_dump'
        subprocess.run([
            'ros2', 'run', 'glim_ros', 'glim_rosbag', str(self.bag_dir), '--ros-args',
            '-p', f'config_path:={self.glim_config}',
            '-p', f'dump_path:={dump_dir}',
            '-p', 'auto_quit:=true',
            '-r', '/livox/imu:=/glim_rosbag/unused_live_imu',
            '-r', '/livox/lidar:=/glim_rosbag/unused_live_lidar',
        ], check=True)
        pcd_path = self.map_dir / f'{self.map_name}.pcd'
        dump_to_pcd(dump_dir, pcd_path)
        self.get_logger().info(f'Map saved to {pcd_path}')


def start_pose_inverse(dump_dir):
    """Transform from GLIM's world into the map frame: origin at the first LiDAR pose.

    GLIM's world origin is not where the LiDAR started, but localization starts at the map
    origin. Only translation and yaw are removed so the map stays gravity aligned.
    """
    t, x, y, z, qx, qy, qz, qw = np.loadtxt(dump_dir / 'traj_lidar.txt', ndmin=2)[0]
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    T = np.eye(4)
    T[:3, :3] = R.T
    T[:3, 3] = -R.T @ np.array([x, y, z])
    return T


def dump_to_pcd(dump_dir, pcd_path):
    T_map_world = start_pose_inverse(dump_dir)
    xyz, intensity = [], []
    for submap in sorted(dump_dir.glob('[0-9]*')):
        lines = (submap / 'data.txt').read_text().splitlines()
        i = next(n for n, line in enumerate(lines) if line.startswith('T_world_origin'))
        T = T_map_world @ np.loadtxt(lines[i + 1:i + 5])
        p = np.fromfile(submap / 'points_compact.bin', dtype=np.float32).reshape(-1, 3)
        xyz.append(p @ T[:3, :3].T + T[:3, 3])
        intensity.append(np.fromfile(submap / 'intensities_compact.bin', dtype=np.float32))

    pcd = o3d.t.geometry.PointCloud()
    pcd.point.positions = o3d.core.Tensor.from_numpy(np.concatenate(xyz).astype(np.float32))
    pcd.point.intensity = o3d.core.Tensor.from_numpy(np.concatenate(intensity).reshape(-1, 1))
    o3d.t.io.write_point_cloud(pcd_path, pcd)


def main(args=None):
    rclpy.init(args=args)
    node = Mapping3DNode()
    try:
        # Collect data in real time
        while not node.finished:
            rclpy.spin_once(node)

        # Build and save map
        node.build_map()
        map_name = node.map_name
        node.destroy_node()

        # Publish map for visualization
        node = MapServer3D(parameter_overrides=[Parameter('map_name', value=map_name)])
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
