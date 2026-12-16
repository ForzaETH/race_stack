"""Longitudinal experiment: constant motor current for a short time, then brake.

Commands the VESC driver directly, with the servo centred. It must run without `base_system`,
whose speed commands would alternate with the current commands: use `current_step_launch.xml`.

Nothing else guards the car, so the node checks the deadman itself: the experiment starts when
the button is pressed, and releasing it brakes at once. After the brake, release and press the
button again to repeat the experiment. If the node dies, the VESC driver stops the motor
`command_timeout` after the last command.

Between experiments the car can be driven by hand with the human deadman, through `TeleopGate`.
"""
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

from longitudinal_sysid_ros.deadman_run import DeadmanButton, DeadmanRun
from longitudinal_sysid_ros.teleop_gate import TeleopGate


class CurrentStepNode(Node):
    def __init__(self):
        super().__init__('current_step')
        p = self.declare_parameters('', [
            ('hold_time', 0.1),
            ('current', 20.0),
            ('accel_time', 1.0),
            ('brake_current', 20.0),
            ('brake_time', 2.0),
            ('deadman_button', 5),
            ('joy_timeout', 0.2),
            ('steering_angle_to_servo_offset', Parameter.Type.DOUBLE),  # from vesc.yaml
        ])
        self.params = {param.name: param.value for param in p}
        if self.params['steering_angle_to_servo_offset'] is None:
            raise ValueError('steering_angle_to_servo_offset is not set: pass vesc.yaml')
        # the hold commands nothing to the motor, so that the VESC driver's speed watchdog, started
        # when the manual commands stop, fires before the current starts
        self.experiment = DeadmanRun(
            self.params['hold_time'], self.params['accel_time'], self.params['brake_time'])
        self.pubs = {
            'drive': self.create_publisher(Float64, '/commands/motor/current', 1),
            'stop': self.create_publisher(Float64, '/commands/motor/brake', 1),
        }
        self.values = {'drive': self.params['current'], 'stop': self.params['brake_current']}
        self.teleop = TeleopGate(self)
        self.deadman = DeadmanButton(self.params['deadman_button'], self.params['joy_timeout'])
        self.last_command = None
        self.create_subscription(Joy, '/joy', self.joy_cb, 1)
        # steady time on purpose, never sim time: this drives hardware, and so does the deadman
        # timeout
        self.create_timer(1.0 / 100, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().warn(
            f"Hold button {self.params['deadman_button']} to start: {self.params['current']} A "
            f"for {self.params['accel_time']} s, then {self.params['brake_current']} A brake "
            f"for {self.params['brake_time']} s. Release to brake. Release and hold again to "
            "repeat. Drive by hand in between with the human deadman.")

    def joy_cb(self, msg):
        self.deadman.update(time.monotonic(), msg.buttons)

    def step(self):
        self.teleop.check_alone()
        now = time.monotonic()
        command = self.experiment.step(now, *self.deadman.state(now))
        if command != self.last_command:
            names = {'drive': 'current', 'stop': 'brake'}
            self.get_logger().info(f"Phase: {names.get(command, command)}")
            if command == 'done':
                self.get_logger().warn("Done: release and hold the button again to repeat")
            self.last_command = command
        # after a run the VESC driver sees the current commands end, and holds the car at 0 erpm
        # until manual speed commands arrive
        running = command in ('hold', 'drive', 'stop')
        self.teleop.open = not running  # manual commands are dropped during an experiment
        if running:
            self.teleop.servo_pub.publish(
                Float64(data=self.params['steering_angle_to_servo_offset']))
        if command in self.pubs:
            self.pubs[command].publish(Float64(data=self.values[command]))


def main():
    rclpy.init()
    node = CurrentStepNode()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass  # SystemExit: the node stops itself; the others: Ctrl-C
    node.destroy_node()
    rclpy.try_shutdown()
