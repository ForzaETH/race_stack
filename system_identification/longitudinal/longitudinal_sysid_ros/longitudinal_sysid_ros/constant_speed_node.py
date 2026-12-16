"""Longitudinal experiment: drive straight at a constant speed for a while, then stop.

Commands the speed on `/drive`, with the steering centred, through the usual chain:
`actuation_manager` (which enforces the autonomous deadman and ramps the speed at its
`max_acceleration` / `max_deceleration`), `ackermann_to_vesc`, and the VESC speed controller.
Use `constant_speed_launch.xml`: it must run without `base_system`, whose controller also
publishes on `/drive`.

The node checks the deadman too, to start each run: hold it to drive, release it to stop at once.
After the stop, release and press the button again to repeat the experiment. Between runs the car
can be driven by hand with the human deadman, as in `base_system`.

`speed` can be changed at runtime, e.g. with rqt_reconfigure or
`ros2 param set /constant_speed speed 3.0`: it applies from the next run, so each run holds one
speed.
"""
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy

from longitudinal_sysid_ros.deadman_run import DeadmanButton, DeadmanRun


class ConstantSpeedNode(Node):
    def __init__(self):
        super().__init__('constant_speed')
        p = self.declare_parameters('', [
            ('speed', 2.0, ParameterDescriptor(
                description='[m/s] commanded speed, from the next run',
                floating_point_range=[FloatingPointRange(
                    from_value=0.0, to_value=14.0, step=0.1)])),
            ('drive_time', 5.0),
            ('stop_time', 3.0),
            ('deadman_button', 5),
            ('joy_timeout', 0.2),
            ('drive_topic', '/drive'),
        ])
        self.params = {param.name: param.value for param in p}
        if self.params['speed'] <= 0.0:
            raise ValueError('speed must be positive')
        self.add_on_set_parameters_callback(self.set_params_cb)
        self.run_speed = None  # the speed of the current run, fixed when it starts
        # nothing to wait for before driving: actuation_manager hands over from the manual commands
        self.experiment = DeadmanRun(0.0, self.params['drive_time'], self.params['stop_time'])
        self.deadman = DeadmanButton(self.params['deadman_button'], self.params['joy_timeout'])
        self.pub = self.create_publisher(AckermannDriveStamped, self.params['drive_topic'], 1)
        self.last_command = None
        self.create_subscription(Joy, '/joy', self.joy_cb, 1)
        # steady time on purpose, never sim time: this drives hardware, and so does the deadman
        # timeout. Faster than actuation_manager's command_timeout
        self.create_timer(1.0 / 50, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().warn(
            f"Hold button {self.params['deadman_button']} to start: "
            f"{self.params['speed']} m/s for {self.params['drive_time']} s, including the "
            f"acceleration, then stop for {self.params['stop_time']} s. Release to stop. Release "
            "and hold again to repeat. Drive by hand in between with the human deadman.")

    def set_params_cb(self, params):
        for param in params:
            if param.name != 'speed':
                return SetParametersResult(
                    successful=False, reason='only speed can be changed at runtime')
            if param.value <= 0.0:
                return SetParametersResult(successful=False, reason='speed must be positive')
        for param in params:
            self.params['speed'] = param.value
            self.get_logger().warn(f"Speed set to {param.value} m/s, from the next run")
        return SetParametersResult(successful=True)

    def joy_cb(self, msg):
        self.deadman.update(time.monotonic(), msg.buttons)

    def step(self):
        # this node has one publisher there: any other, even from a node with the same name, is not
        # this node's
        if self.count_publishers(self.params['drive_topic']) > 1:
            self.get_logger().fatal(
                f"Something else publishes on {self.params['drive_topic']}: "
                "stop base_system first")
            raise SystemExit
        now = time.monotonic()
        command = self.experiment.step(now, *self.deadman.state(now))
        if command != self.last_command:
            if command == 'drive':
                self.run_speed = self.params['speed']
                self.get_logger().info(f"Phase: drive at {self.run_speed} m/s")
            else:
                self.get_logger().info(f"Phase: {command}")
            if command == 'done':
                self.get_logger().warn("Done: release and hold the button again to repeat")
            self.last_command = command
        # outside a run nothing is published: actuation_manager sees no fresh command, and stops
        speeds = {'drive': self.run_speed, 'stop': 0.0}
        if command in speeds:
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.drive.speed = speeds[command]
            msg.drive.steering_angle = 0.0
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = ConstantSpeedNode()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass  # SystemExit: the node stops itself; the others: Ctrl-C
    node.destroy_node()
    rclpy.try_shutdown()
