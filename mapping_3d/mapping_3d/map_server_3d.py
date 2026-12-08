import os
from pathlib import Path
import numpy as np
import open3d as o3d

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header

from stack_master.qos import LATCHED_QOS


class MapServer3D(Node):

    def __init__(self, **kwargs):
        super().__init__('map_server_3d', **kwargs)

        map_name = self.declare_parameter('map_name', 'latest').value
        frame_id = self.declare_parameter('frame_id', 'map').value

        # In case downsampling is required
        voxel_size = self.declare_parameter('voxel_size', 0.0).value

        # Read PCD from the map directory and publish latched
        pcd_path = Path(os.environ['MAPS_DIR']) / map_name / f'{map_name}.pcd'
        if not pcd_path.exists():
            raise FileNotFoundError(f'No 3D map at {pcd_path}')

        pcd = o3d.t.io.read_point_cloud(str(pcd_path))
        if voxel_size > 0.0:
            pcd = pcd.voxel_down_sample(voxel_size)

        points = np.hstack([pcd.point.positions.numpy(), pcd.point.intensity.numpy()])
        fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(['x', 'y', 'z', 'intensity'])]
        header = Header(frame_id=frame_id, stamp=self.get_clock().now().to_msg())

        self.map_pub = self.create_publisher(PointCloud2, '/map_3d', LATCHED_QOS)
        self.map_pub.publish(create_cloud(header, fields, points))
        self.get_logger().info(f'Published 3D map PointCloud2 on /map_3d with {len(points)} points.')


def main(args=None):
    rclpy.init(args=args)
    node = MapServer3D()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
