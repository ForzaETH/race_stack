"""
Drive the car from the terminal:

Starts the VESC driver, commands servo and motor, and reads gyro and speed.
"""
import math
import statistics
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import rclpy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped
from forza_config_ros.config import get_stack_master_path

FRONT_HALF_ANGLE = math.radians(1.0)

STEP = 0.005    # servo units per arrow press
V_TEST = 0.5    # [m/s] slow: no tyre slip, so the path is the steering geometry
RUN_TIME = 3.0  # [s] per drive, the first second (speeding up) is not used

LEFT, RIGHT, UP, DOWN = b'\x1b[D', b'\x1b[C', b'\x1b[A', b'\x1b[B'


class Rig:
    def __init__(self, erpm_gain: float):
        erpm_limit = 2 * V_TEST * erpm_gain  # hard clamp in the driver: at most 1 m/s, whatever the script asks
        self.driver = subprocess.Popen(
            ['ros2', 'run', 'vesc_driver', 'vesc_driver_node', '--ros-args',
             '-p', 'port:=/dev/sensors/vesc', '-p', 'servo_min:=0.0', '-p', 'servo_max:=1.0',
             '-p', 'steering_angle_to_servo_offset:=0.5',
             '-p', f'speed_min:={-erpm_limit}', '-p', f'speed_max:={erpm_limit}'],
            stdout=subprocess.DEVNULL, start_new_session=True)  # own session: Ctrl+C reaches only this script

        self.lidar = subprocess.Popen(
            ['ros2', 'run', 'urg_node', 'urg_node_driver', '--ros-args', '-r', '__node:=urg_node',
             '--params-file', str(get_stack_master_path('config/sensors.yaml'))],
            stdout=subprocess.DEVNULL, start_new_session=True)

        # no rclpy Ctrl+C handler: it would shut ROS down before the finally blocks can stop the car
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('car_setup')
        self.servo_pub = self.node.create_publisher(Float64, '/commands/servo/position', 10)
        self.motor_pub = self.node.create_publisher(Float64, '/commands/motor/speed', 10)
        self.node.create_subscription(Imu, '/sensors/imu/raw', self._imu, 10)
        self.node.create_subscription(VescStateStamped, '/sensors/core', self._core, 10)
        self.node.create_subscription(LaserScan, '/scan', self._scan, 10)
        self.front = math.nan          # [m] lidar range straight ahead
        self.tacho = 0                 # VESC tachometer, 6 counts per electrical revolution
        self.erpm_gain = erpm_gain
        self.yaw_rate = self.speed = self.bias = 0.0
        self.gyro = (0.0, 0.0, 0.0)            # [rad/s] raw, IMU frame
        self.gyro_angle = [0.0, 0.0, 0.0]      # [rad] raw gyro integrated over the IMU stamps since start
        self.imu_time = 0.0                    # [s] stamp of the last IMU message (valid once imu_seen)
        self.imu_seen = self.core_seen = False

        # the drivers take a moment to start: without this the first readings would be the zeros above
        try:
            end = time.monotonic() + 10.0
            while not (self.imu_seen and self.core_seen):
                if time.monotonic() > end:
                    raise SystemExit('no data from the VESC after 10 s: is it connected (/dev/sensors/vesc)?')
                self.send(0.5)
        except BaseException:  # also Ctrl+C: the callers' finally only covers a Rig that was built
            self.close()
            raise

    def _imu(self, msg):
        w = msg.angular_velocity
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.imu_seen:
            dt = stamp - self.imu_time
            self.gyro_angle = [a + g * dt for a, g in zip(self.gyro_angle, self.gyro)]
        self.imu_time = stamp
        self.gyro = (w.x, w.y, w.z)
        self.yaw_rate = w.z
        self.imu_seen = True

    def _core(self, msg):
        self.tacho = msg.state.displacement
        self.speed = msg.state.speed / self.erpm_gain
        self.core_seen = True

    def _scan(self, msg):
        ahead = [r for i, r in enumerate(msg.ranges)
                 if abs(msg.angle_min + i * msg.angle_increment) < FRONT_HALF_ANGLE and math.isfinite(r)]
        self.front = statistics.median(ahead) if ahead else math.nan

    def send(self, servo: float, speed: float = 0.0) -> None:
        """One tick (~20 Hz to not trigger the timeout): command servo and motor, process incoming messages. """
        self.servo_pub.publish(Float64(data=servo))
        self.motor_pub.publish(Float64(data=speed * self.erpm_gain))
        rclpy.spin_once(self.node, timeout_sec=0.05)

    def measure_bias(self, servo: float) -> None:
        """Gyro offset at standstill, subtracted from every yaw rate afterwards."""
        samples, end = [], time.monotonic() + 2.0
        while time.monotonic() < end:
            self.send(servo)
            samples.append(self.yaw_rate)
        self.bias = sum(samples) / len(samples)

    def wall_distance(self, servo: float, duration: float = 1.0) -> float:
        """Average lidar range straight ahead over duration, car standing still."""
        samples, end = [], time.monotonic() + duration
        while time.monotonic() < end:
            self.send(servo)
            if math.isfinite(self.front):
                samples.append(self.front)
        if not samples:
            raise SystemExit('no lidar range straight ahead: is there a wall within range?')
        return sum(samples) / len(samples)

    def record(self, servo_at, direction: int, duration: float = RUN_TIME):
        """Drive at V_TEST (direction +1 forward, -1 back) with the servo at servo_at(t) for duration,
        then stop (also on Ctrl+C). Returns [(t, yaw rate - bias, speed), ...]."""
        samples, start = [], time.monotonic()
        try:
            while (t := time.monotonic() - start) < duration:
                self.send(servo_at(t), direction * V_TEST)
                samples.append((t, self.yaw_rate - self.bias, self.speed))
        finally:
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                self.send(servo_at(duration), 0.0)
                if abs(self.speed) < 0.02 and time.monotonic() > end - 1.0:
                    break
        return samples

    def drive(self, servo: float, direction: int):
        """Drive RUN_TIME at a fixed servo value, return the curvature [1/m] of the path
        (the first second, speeding up, is not used)."""
        samples = self.record(lambda t: servo, direction)
        steady = [(w, v) for t, w, v in samples if t > 1.0]
        return sum(w for w, _ in steady) / sum(v for _, v in steady)

    def close(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()
        for proc in (self.driver, self.lidar):
            _stop(proc)


def _stop(proc: subprocess.Popen) -> None:
    """Stop a `ros2 run` and the node it started. Signalling only the wrapper is not enough: on SIGTERM
    it exits without passing it on, and the node keeps running. Both share the group of start_new_session."""
    def alive() -> bool:
        proc.poll()  # reap the wrapper, or it stays in the group as a zombie
        try:
            os.killpg(proc.pid, 0)
            return True
        except ProcessLookupError:
            return False

    for sig, grace in ((signal.SIGINT, 3.0), (signal.SIGKILL, 1.0)):
        if not alive():
            return
        os.killpg(proc.pid, sig)
        end = time.monotonic() + grace
        while alive() and time.monotonic() < end:
            time.sleep(0.05)


def hold_until_enter(rig: Rig, servo: float, prompt: str) -> None:
    """Keep the servo commanded (and the gyro integrating) until Enter."""
    print(prompt, end=' ', flush=True)
    while not select.select([sys.stdin], [], [], 0)[0]:
        rig.send(servo)
    sys.stdin.readline()


def nudge(rig: Rig, value: float, prompt: str, left: int = 1):
    """Left/right: steer the wheels that way. Up/down: drive forward/back and measure. Enter: accept.
    left: +1 if a higher servo value steers left, -1 if lower does (depends on the servo mounting).
    Returns the servo value and the curvature last measured at it (None if not driven since the last nudge)."""
    print(f'\n{prompt}\n  left/right: steer   up/down: drive {RUN_TIME:.0f} s forward/back   Enter: accept')
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    curvature = None
    try:
        while True:
            rig.send(value)
            if not select.select([sys.stdin], [], [], 0)[0]:
                continue
            key = os.read(fd, 3)
            if key in (b'\n', b'\r'):
                return value, curvature
            if key in (LEFT, RIGHT):
                value = min(max(value + left * (STEP if key == LEFT else -STEP), 0.0), 1.0)
                curvature = None
                print(f'\r  servo {value:.3f}          ', end='', flush=True)
            elif key in (UP, DOWN):
                curvature = rig.drive(value, 1 if key == UP else -1)
                radius = 1 / abs(curvature) if curvature else float('inf')
                print(f'\n  servo {value:.3f}: drift {200 * curvature:+.1f} cm over 2 m, radius {radius:.2f} m')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print()
