"""Longitudinal experiment: drive by hand with motor and brake current, as in a racing game.

While the drive button (Square) is held, the right trigger (R2) commands motor current, from
`min_current` (the least that moves the car) at the first press to `max_current` at full travel,
and the left trigger brake current, up to `max_brake_current`; the brake wins when both are
pressed, and with neither the car coasts at 0 A. The left stick steers, full stick to full lock
(`servo_min` / `servo_max` in vesc.yaml).

`max_current` and `max_brake_current` can be changed at runtime, e.g. with rqt_reconfigure or
`ros2 param set /trigger_drive max_current 30.0`, and apply at once. The D-pad up and down also
step `max_current` by `max_current_step`, between `min_current` and 60 A.

Commands the VESC driver directly. It must run without `base_system`, whose speed commands would
alternate with the current commands: use `trigger_drive_launch.xml`.

Nothing else guards the car, so the node checks the drive button itself, as a deadman: releasing
it, or a joystick timeout, hands back to manual driving through `TeleopGate`: 0 speed, or the
human deadman's commands. A press starts driving only with both triggers released, and starts with
`hold_time` of nothing to the motor, so that the VESC driver's speed watchdog, started when the
manual commands stop, fires before the current starts. If the node dies, the VESC driver stops the
motor `command_timeout` after the last command.
"""
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64

from longitudinal_sysid_ros.deadman_run import DeadmanButton, DeadmanRun
from longitudinal_sysid_ros.teleop_gate import TeleopGate
from longitudinal_sysid_ros.triggers import DpadPresses, pedal_command, stick_to_servo, Trigger


MAX_CURRENT = 60.0  # [A] the most max_current and max_brake_current can be set to


def current_descriptor(description):
    return ParameterDescriptor(
        description=f'[A] {description}; can be changed at runtime',
        floating_point_range=[FloatingPointRange(from_value=0.0, to_value=MAX_CURRENT, step=0.5)])


class TriggerDriveNode(Node):
    def __init__(self):
        super().__init__('trigger_drive')
        p = self.declare_parameters('', [
            ('hold_time', 0.1),
            ('min_current', 10.0),
            ('max_current', 20.0, current_descriptor('right trigger fully pressed')),
            ('max_brake_current', 20.0, current_descriptor('left trigger fully pressed')),
            ('throttle_axis', 5),
            ('brake_axis', 2),
            ('trigger_deadzone', 0.05),
            ('max_current_axis', 7),  # D-pad up and down
            ('max_current_step', 5.0),
            ('steering_axis', 0),  # left stick
            ('steering_scale', 1.0),
            ('drive_button', 3),  # Square
            ('joy_timeout', 0.2),
            # from vesc.yaml
            ('steering_angle_to_servo_gain', Parameter.Type.DOUBLE),
            ('steering_angle_to_servo_offset', Parameter.Type.DOUBLE),
            ('servo_min', Parameter.Type.DOUBLE),
            ('servo_max', Parameter.Type.DOUBLE),
        ])
        self.params = {param.name: param.value for param in p}
        for name in ('steering_angle_to_servo_gain', 'steering_angle_to_servo_offset',
                     'servo_min', 'servo_max'):
            if self.params[name] is None:
                raise ValueError(f'{name} is not set: pass vesc.yaml')
        if not self.params['min_current'] <= self.params['max_current'] <= MAX_CURRENT:
            raise ValueError(f'max_current must be between min_current and {MAX_CURRENT} A')
        if not 0.0 <= self.params['max_brake_current'] <= MAX_CURRENT:
            raise ValueError(f'max_brake_current must be between 0 and {MAX_CURRENT} A')
        self.add_on_set_parameters_callback(self.set_params_cb)
        # drives as long as the button is held; releasing it ends the run at once
        self.experiment = DeadmanRun(self.params['hold_time'], float('inf'), 0.0)
        self.drive_button = DeadmanButton(self.params['drive_button'], self.params['joy_timeout'])
        deadzone = self.params['trigger_deadzone']
        self.throttle = Trigger(self.params['throttle_axis'], deadzone)
        self.brake = Trigger(self.params['brake_axis'], deadzone)
        self.steering = 0.0
        self.dpad = DpadPresses(self.params['max_current_axis'])
        self.pubs = {
            'current': self.create_publisher(Float64, '/commands/motor/current', 1),
            'brake': self.create_publisher(Float64, '/commands/motor/brake', 1),
        }
        self.teleop = TeleopGate(self)
        self.last_command = None
        self.create_subscription(Joy, '/joy', self.joy_cb, 1)
        # steady time on purpose, never sim time: this drives hardware, and so does the deadman
        # timeout
        self.create_timer(1.0 / 100, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().warn(
            f"Hold button {self.params['drive_button']} and press the right trigger for "
            f"{self.params['min_current']} to {self.params['max_current']} A, the left one for up "
            f"to {self.params['max_brake_current']} A of brake; steer with the left stick. "
            f"D-pad up / down: max current +/- {self.params['max_current_step']} A. Release the "
            "button to stop. Drive by hand without it with the human deadman.")

    def set_params_cb(self, params):
        tunable = ('max_current', 'max_brake_current')
        new = dict(self.params)
        for param in params:
            if param.name not in tunable:
                return SetParametersResult(
                    successful=False,
                    reason=f'only {" and ".join(tunable)} can be changed at runtime')
            new[param.name] = param.value
        if new['max_current'] < new['min_current']:
            return SetParametersResult(
                successful=False, reason=f"max_current must be at least min_current, "
                                         f"{new['min_current']} A")
        for param in params:
            self.params[param.name] = param.value
            self.get_logger().warn(f"{param.name} set to {param.value} A")
        return SetParametersResult(successful=True)

    def joy_cb(self, msg):
        self.drive_button.update(time.monotonic(), msg.buttons)
        press = self.dpad.update(msg.axes)
        if press:
            # through the parameter, so that set_params_cb checks it and rqt_reconfigure shows it
            value = self.params['max_current'] + press * self.params['max_current_step']
            value = min(max(value, self.params['min_current']), MAX_CURRENT)
            if value != self.params['max_current']:
                self.set_parameters([Parameter('max_current', value=value)])
        self.throttle.update(msg.axes)
        self.brake.update(msg.axes)
        axis = self.params['steering_axis']
        self.steering = msg.axes[axis] if axis < len(msg.axes) else 0.0

    def step(self):
        self.teleop.check_alone()
        now = time.monotonic()
        held, released = self.drive_button.state(now)
        if self.last_command not in ('hold', 'drive'):
            # start only with the triggers released: a press with a trigger in use waits for it
            held = held and self.throttle.pressed == 0.0 and self.brake.pressed == 0.0
        command = self.experiment.step(now, held, released)
        if command != self.last_command:
            self.get_logger().info(f"Phase: {command}")
            self.last_command = command
        driving = command in ('hold', 'drive')
        self.teleop.open = not driving  # manual commands are dropped while driving with triggers
        if not driving:
            return
        stick = 0.0
        if command == 'drive':
            stick = self.steering
            kind, value = pedal_command(
                self.throttle.pressed, self.brake.pressed, self.params['min_current'],
                self.params['max_current'], self.params['max_brake_current'])
            self.pubs[kind].publish(Float64(data=value))
        servo = stick_to_servo(
            stick, self.params['steering_angle_to_servo_gain'],
            self.params['steering_angle_to_servo_offset'], self.params['servo_min'],
            self.params['servo_max'], self.params['steering_scale'])
        self.teleop.servo_pub.publish(Float64(data=servo))


def main():
    rclpy.init()
    node = TriggerDriveNode()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt, ExternalShutdownException):
        pass  # SystemExit: the node stops itself; the others: Ctrl-C
    node.destroy_node()
    rclpy.try_shutdown()
