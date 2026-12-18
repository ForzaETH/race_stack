# MIT License

# Copyright (c) 2020 Hongrui Zheng
# Adapted from f1tenth_gym_ros/gym_bridge.py (parameters, topics, callbacks, message building).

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

"""
ROS bridge for the RoboRacer sim (https://roboracer.ai/sim/), a drop-in for f1tenth_gym_ros' gym_bridge.

Before starting the server it converts a 2D PNG of the map into a simulation track.

base_link is at the rear axle, but the sim's chassis origin is at the cart center, so the transform is applied.
"""

import json
import os
import subprocess
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from f110_msgs.msg import WpntArray
from forza_config import load_car_config, load_pacejka_tire_config
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from stack_master.qos import LATCHED_QOS
from std_msgs.msg import Empty, Float64MultiArray, UInt8MultiArray
from tf2_ros import TransformBroadcaster
from transforms3d import euler

# roboracer_server.py reply: pose (7), linear vel (3), angular vel (3), steer, collision, done, then the scan
STATE_SIZE = 16
FLOAT32 = np.dtype("<f4")
STEP, PLACE, STATE, START = 0, 1, 2, 3  # server commands, START: PLACE that the viewer's Restart returns to
TIMESTEP = 0.01  # [s] control interval, sent to roboracer_server.py
RANGE_MAX = 30.0  # [m] lidar range as in gym_bridge, sent to roboracer_server.py


class RoboracerBridge(Node):
    def __init__(self):
        super().__init__('roboracer_bridge', automatically_declare_parameters_from_overrides=True)

        if self.param('num_agent', 1) > 1:
            self.get_logger().error("Only the ego car is simulated, num_agent > 1 is not supported yet")
        self.car = self.load_car(self.param('racecar_version', 'SIM'), self.param('floor', 'dubi'))
        # the sim's chassis origin (midway between the axles) is ahead of our base_link (rear axle)
        self.half_wheelbase = (self.car['lf'] + self.car['lr']) / 2

        # topics and frames, as gym_bridge builds them from sim.yaml
        self.ns = self.param('ego_namespace', 'car_state')
        odom_topic = self.param('ego_odom_topic', 'odom')
        if not odom_topic.startswith('/'):  # relative names live in the ego namespace
            odom_topic = f'{self.ns}/{odom_topic}'
        pose_topic = f"{self.ns}/{self.param('ego_pose_topic', 'pose')}"
        self.beams = self.param('scan_beams', 1080)  # sent to roboracer_server.py
        self.fov = self.param('scan_fov', 4.7)  # sent to roboracer_server.py

        # command state, written by the callbacks, sent to the server by step_timer only
        self.steer = self.speed = 0.0
        self.drive_published = False
        self.started = not self.param('start_gate', False)
        self.spawned_on_raceline = False
        # (command, base_link pose) for step_timer: the spawn is the car's start, /initialpose is not
        self.pending_place = (START, (self.param('sx', 0.0), self.param('sy', 0.0), self.param('stheta', 0.0)))

        self.start_server()

        self.br = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.pose_pub = self.create_publisher(PoseStamped, pose_topic, 10)
        self.scan_pub = self.create_publisher(LaserScan, self.param('ego_scan_topic', 'scan'), 10)
        self.wall_collision_pub = self.create_publisher(UInt8MultiArray, '/sim/collision/walls', 10)
        self.state_pub = self.create_publisher(Float64MultiArray, '/sim/state/ego', 10)

        best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, depth=10)
        self.create_subscription(
            AckermannDriveStamped, self.param('ego_drive_topic', 'drive'), self.drive_callback, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.reset_callback, qos_profile=best_effort)
        self.create_subscription(WpntArray, '/global_waypoints', self.raceline_spawn_callback, LATCHED_QOS)
        if not self.started:
            self.create_subscription(Empty, '/sim/start', self.start_callback, 10)
            self.get_logger().info("Start gate active, waiting for /sim/start")

        # Single-threaded on purpose: step_timer is the only user of the server pipe
        self.create_timer(TIMESTEP, self.step_timer)
        self.create_timer(1.0 / self.param('scan_rate_hz', 40.0), self.scan_timer)

    def param(self, name, default):
        return self.get_parameter(name).value if self.has_parameter(name) else default

    # -- sim server ----------------------------------------------------------------------------------

    def start_server(self):
        default_map = Path(os.environ['MAPS_DIR']) / 'latest' / 'latest.yaml'
        map_yaml = Path(self.param('map_path', str(default_map)))  # $MAPS_DIR/<map>/<map>.yaml, from the launch file
        if not map_yaml.is_file():
            raise RuntimeError(f"map {map_yaml} does not exist")
        map_name = map_yaml.stem
        race_stack = Path(os.environ['MAPS_DIR']).parent
        sim_dir = self.param('sim_dir', str(race_stack / 'base_system' / 'f110_simulator' / 'roboracer_sim'))
        share = Path(get_package_share_directory('roboracer_bridge'))
        uv_python = ['uv', 'run', '--directory', sim_dir, 'python']

        converter = share / 'sim' / 'map_to_track.py'
        self.convert_map_if_stale(uv_python + [str(converter), map_name], map_yaml, converter)

        self.get_logger().info(f"Starting the RoboRacer sim on {map_name} (takes ~10 s)")
        # stderr is inherited: the server's logs and errors show up in the launch output
        self.server = subprocess.Popen(
            uv_python + [str(share / 'sim' / 'roboracer_server.py'), map_name, json.dumps(self.car),
                         json.dumps(self.sim_settings())],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.state = self.read_state()  # the server replies once when ready
        self.get_logger().info("RoboRacer sim ready")

    def sim_settings(self):
        """What roboracer_server.py must agree on with the bridge: the reply size and timing."""
        return {'timestep': TIMESTEP, 'beams': self.beams, 'fov': self.fov, 'range': RANGE_MAX,
                'viewer_port': self.param('viewer_port', 0)}

    def load_car(self, racecar_version, floor):
        """car_model.yaml, Pacejka tyres and laser position of a car, as roboracer_server.py takes them.
        Cars without them are simulated as the SIM car, as in gym_bridge_launch.car_sim_params."""
        config = Path(get_package_share_directory('stack_master')) / 'config' / racecar_version
        files = [config / 'car_model.yaml', config / 'pacejka' / floor / 'default.yaml',
                 config / 'static_transforms.yaml']
        if not all(f.is_file() for f in files):
            if racecar_version == 'SIM':
                raise RuntimeError(f"the SIM car needs {[str(f) for f in files]}")
            self.get_logger().warn(f"{racecar_version} has no {floor} car model, simulating the SIM car instead")
            return self.load_car('SIM', 'dubi')
        car = load_car_config(files[0]).model_dump() | load_pacejka_tire_config(files[1]).model_dump()
        laser = next(t for t in yaml.safe_load(files[2].read_text())['transforms'] if t['child'] == 'laser')
        return car | {'laser_x': laser['xyz'][0], 'laser_z': laser['xyz'][2]}

    def convert_map_if_stale(self, command, map_yaml, converter):
        map_dir = map_yaml.parent
        manifest = map_dir / 'roboracer' / map_yaml.stem / 'manifest.toml'
        image = map_dir / yaml.safe_load(map_yaml.read_text())['image']
        sources = [map_yaml, image, map_dir / 'global_waypoints.json', converter, converter.parent.parent / 'config' / 'track.yaml']
        if manifest.exists() and all(manifest.stat().st_mtime >= s.stat().st_mtime for s in sources):
            return
        self.get_logger().info(f"Converting {map_yaml.stem} into a RoboRacer sim track")
        subprocess.run(command, check=True)

    def request(self, command, a=0.0, b=0.0, c=0.0):
        """One request, one reply: always 4 floats, else both sides wait forever."""
        self.server.stdin.write(np.array([command, a, b, c], FLOAT32).tobytes())
        self.server.stdin.flush()
        self.state = self.read_state()

    def read_state(self):
        size = (STATE_SIZE + self.beams) * FLOAT32.itemsize
        raw = self.server.stdout.read(size)
        if len(raw) < size:
            raise RuntimeError("roboracer_server exited, see its error above")
        return np.frombuffer(raw, FLOAT32).astype(np.float64)

    def place(self, command, x, y, yaw):
        """PLACE or START the car's base_link at (x, y, yaw): the server places the chassis centre."""
        self.request(command, x + self.half_wheelbase * np.cos(yaw), y + self.half_wheelbase * np.sin(yaw), yaw)

    def destroy_node(self):
        self.server.stdin.close()  # the server exits when its input closes
        try:
            self.server.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.server.kill()
        super().destroy_node()

    # -- callbacks: only store, the timer talks to the server ------------------------------------------

    def start_callback(self, _):
        if not self.started:
            self.started = True
            self.get_logger().info("Start gate opened")

    def drive_callback(self, msg):
        self.speed = msg.drive.speed
        self.steer = msg.drive.steering_angle
        self.drive_published = True

    def reset_callback(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        _, _, yaw = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        self.pending_place = (PLACE, (p.x, p.y, yaw))

    def raceline_spawn_callback(self, msg):
        if self.spawned_on_raceline or not msg.wpnts:
            return
        self.spawned_on_raceline = True  # only once, later raceline updates must not teleport the car
        track_length = msg.wpnts[-1].s_m
        s = self.param('ego_spawn_s', 0.0) % track_length
        w = min(msg.wpnts, key=lambda p: abs(p.s_m - s))
        self.pending_place = (START, (w.x_m, w.y_m, w.psi_rad))
        self.get_logger().info(
            f"Spawning ego on raceline s={w.s_m:.2f}: x={w.x_m:.2f} y={w.y_m:.2f} yaw={w.psi_rad:.2f}")

    # -- timers ----------------------------------------------------------------------------------------

    def step_timer(self):
        if self.pending_place is not None:
            command, pose = self.pending_place
            self.place(command, *pose)
            self.pending_place = None
        elif self.started and self.drive_published:  # physics frozen until the first command, like the gym
            # the sim's steering lags (tau_steer) and turns at most max_steering_velocity, like ours
            self.request(STEP, self.steer, self.speed)
        else:
            self.request(STATE)  # the car may have been placed from the 3D viewer
        self.publish_state(self.get_clock().now().to_msg())

    def scan_timer(self):
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = f'{self.ns}/laser'
        scan.angle_min = -self.fov / 2
        scan.angle_max = self.fov / 2
        scan.angle_increment = self.fov / (self.beams - 1)  # the sim's beam spacing, first to last beam
        scan.range_min = 0.0
        scan.range_max = RANGE_MAX
        scan.ranges = self.state[STATE_SIZE:].tolist()
        self.scan_pub.publish(scan)

    # -- publishing ------------------------------------------------------------------------------------

    def publish_state(self, stamp):
        s = self.state
        _, _, yaw = euler.quat2euler(s[3:7], axes='sxyz')  # (qw, qx, qy, qz)
        c, sn = np.cos(yaw), np.sin(yaw)
        # chassis centre -> rear axle (base_link)
        x, y = s[0] - self.half_wheelbase * c, s[1] - self.half_wheelbase * sn
        # map-frame velocity of the centre -> body frame, then moved to the rear axle (v + w x r)
        yaw_rate = s[12]
        vx = c * s[7] + sn * s[8]
        vy = -sn * s[7] + c * s[8] - self.half_wheelbase * yaw_rate
        steer, collision = s[13], s[14] > 0.5
        quat = euler.euler2quat(0.0, 0.0, yaw, axes='sxyz')  # (w, x, y, z)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'map'
        odom.child_frame_id = f'{self.ns}/base_link'
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.w, odom.pose.pose.orientation.x = quat[0], quat[1]
        odom.pose.pose.orientation.y, odom.pose.pose.orientation.z = quat[2], quat[3]
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = yaw_rate
        self.odom_pub.publish(odom)

        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose
        self.pose_pub.publish(pose)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation = odom.pose.pose.orientation
        self.br.sendTransform(tf)

        wheel_quat = euler.euler2quat(0.0, 0.0, steer, axes='sxyz')
        for side in ('left', 'right'):
            wheel = TransformStamped()
            wheel.header.stamp = stamp
            wheel.header.frame_id = f'{self.ns}/front_{side}_hinge'
            wheel.child_frame_id = f'{self.ns}/front_{side}_wheel'
            wheel.transform.rotation.w, wheel.transform.rotation.x = wheel_quat[0], wheel_quat[1]
            wheel.transform.rotation.y, wheel.transform.rotation.z = wheel_quat[2], wheel_quat[3]
            self.br.sendTransform(wheel)

        self.wall_collision_pub.publish(UInt8MultiArray(data=[int(collision)]))
        # the gym's single-track state: [x, y, steer_angle, vel, yaw_angle, yaw_rate, slip_angle]
        speed = float(np.hypot(vx, vy))
        slip = float(np.arctan2(vy, vx)) if speed > 0.1 else 0.0
        self.state_pub.publish(Float64MultiArray(data=[x, y, steer, speed, yaw, yaw_rate, slip]))


def main(args=None):
    rclpy.init(args=args)
    bridge = RoboracerBridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        bridge.get_logger().info('Exiting roboracer_bridge')
    bridge.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
