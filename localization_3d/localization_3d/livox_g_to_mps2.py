import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu

G = 9.80665


class LivoxImuGToMPS(Node):
    """The Livox Mid-360 publishes acceleration in g. RKO-LIO expects it in m/s²."""

    def __init__(self):
        super().__init__('livox_g_to_mps2')
        self.pub = self.create_publisher(Imu, '/livox/imu_mps2', 100)
        self.create_subscription(Imu, '/livox/imu', self.callback, 100)

    def callback(self, msg):
        a = msg.linear_acceleration
        a.x, a.y, a.z = a.x * G, a.y * G, a.z * G
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = LivoxImuGToMPS()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
