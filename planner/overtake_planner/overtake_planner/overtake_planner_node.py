"""ROS 2 node: decides when to overtake and publishes the plan during the maneuver."""

import copy
import numpy as np
import rclpy

from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry

from f110_msgs.msg import ObstacleArray, OpponentTrajectory, OTWpntArray, WpntArray
from forza_config_ros import load_car_config_ros
from stack_master.qos import LATCHED_QOS
from overtake_planner.overtake import EgoCar, Trajectory, check_plan, predict_opponent, raceline_limits, raceline_plan
from overtake_planner.overtake_planner_parameters_codegen import overtake_planner as parameters


class OvertakePlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("overtake_planner")
        self.params = parameters.ParamListener(self).get_params()

        car = load_car_config_ros(self.params.racecar_version)
        if car.length_m is None:
            raise RuntimeError(f"length_m is missing in the car_model.yaml for {self.params.racecar_version}")

        self.ego_car = EgoCar(car.length_m, car.width_m, car.wheelbase)

        # Obtain the raceline and the scaled raceline from the global plan
        self.raceline: WpntArray | None = None
        self.scaled_raceline: WpntArray | None = None
        self.create_subscription(WpntArray, "/global_waypoints", self.raceline_cb, LATCHED_QOS)
        self.create_subscription(WpntArray, "/global_waypoints_scaled", self.scaled_raceline_cb, LATCHED_QOS)

        # State of ego and opponent
        self.ego: tuple[float, float, float] | None = None                      # s [m], d [m], v [m/s]
        self.opp_seen: tuple[float, float] | None = None                        # s [m], time of the detection [s]
        self.opp_lap: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None   # s, d, v learned by the GP
        self.opp_on_lap = False                                                 # true if opponent is driving the predicted lap
        self.create_subscription(Odometry, "/car_state/frenet/odom", self.ego_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self.obstacles_cb, 10)
        self.create_subscription(OpponentTrajectory, "/opponent_trajectory", self.opponent_cb, LATCHED_QOS)

        # The attack (overtaking pass)
        self.attacking = False
        self.tucking_in = False  # braking to get back behind the opponent
        self.plan_pub = self.create_publisher(OTWpntArray, "/planner/avoidance/otwpnts", 10)

        # 20 Hz: predict, plan, check
        self.create_timer(0.05, self.loop)

    def raceline_cb(self, msg: WpntArray) -> None:
        self.raceline = msg
        self.update_raceline()

    def scaled_raceline_cb(self, msg: WpntArray) -> None:
        self.scaled_raceline = msg
        self.update_raceline()

    def update_raceline(self) -> None:
        if self.raceline is None or self.scaled_raceline is None:
            return

        wpnts = list(self.scaled_raceline.wpnts)
        self.track_length = wpnts[-1].s_m
        self.wpnts = wpnts[:-1]  # last point = first point
        self.line_s = np.array([w.s_m for w in self.wpnts])
        self.line_v = np.array([w.vx_mps for w in self.wpnts])

        full = list(self.raceline.wpnts)[:-1]
        self.limits = raceline_limits(
            v_full=np.array([w.vx_mps for w in full]),
            ax_full=np.array([w.ax_mps2 for w in full]),
            kappa=np.array([w.kappa_radpm for w in full]),
            v_scaled=self.line_v)

        self.get_logger().info(f"Raceline: {self.track_length:.1f} m, {self.limits}")

    def ego_cb(self, msg: Odometry) -> None:
        self.ego = (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.twist.twist.linear.x)

    def obstacles_cb(self, msg: ObstacleArray) -> None:
        if self.ego is None or self.raceline is None or self.scaled_raceline is None:
            return

        # Get all dynamic obstacles
        cars = [o for o in msg.obstacles if not o.is_static and o.is_visible]
        if not cars:
            return

        # Current opponent is the closest one
        opp = min(cars, key=lambda o: abs(self.gap_to(o.s_center)))
        self.opp_seen = (opp.s_center, Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)

    def opponent_cb(self, msg: OpponentTrajectory) -> None:
        if msg.lap_count < 2:
            return
        wpnts = list(msg.oppwpnts)
        self.opp_lap = (
            np.array([w.s_m for w in wpnts]),
            np.array([w.d_m for w in wpnts]),
            np.array([w.proj_vs_mps for w in wpnts]))
        self.opp_on_lap = msg.opp_is_on_trajectory

    def gap_to(self, s: float) -> float:
        assert self.ego is not None
        half_lap = self.track_length / 2
        gap = s - (self.ego[0] + self.ego_car.wheelbase / 2)
        return (gap + half_lap) % self.track_length - half_lap  # always within half a lap

    def loop(self) -> None:
        """Checks if driving the raceline would mean a safe pass now."""
        if self.ego is None or self.opp_seen is None or self.opp_lap is None:
            return

        # Get ego state
        s, d, v = self.ego
        s_seen, t_seen = self.opp_seen
        age = max(self.get_clock().now().nanoseconds * 1e-9 - t_seen, 0.0)
        p = self.params

        # Predict opponent state
        opponent = predict_opponent(s_seen, age, *self.opp_lap, self.track_length, p.plan_duration)
        gap = self.gap_to(float(np.interp(0.0, opponent.t, opponent.s)))

        # Middle to middle distance at which the bumpers touch
        car_length = (self.ego_car.length + max(p.car_length_range)) / 2

        # Tucking in: brake until we are behind them with the margin, and not closing in anymore
        if self.tucking_in:
            behind = gap > car_length + p.margin_length and v <= opponent.v[0]
            if behind or gap < -car_length:
                self.stop(f"Tucked in at gap {gap:.2f} m")
            else:
                self.publish(self.tuck_in_plan(opponent, gap)[0])
            return

        if self.attacking:
            # Successfull pass if we are a car length + margin ahead
            if gap < -(self.ego_car.length + max(p.car_length_range)) / 2 - p.margin_length:
                self.stop("ATTACK SUCCESSFUL!")
                return

        # Only start if they are ahead, seen ahead, drive as per the prediction, and the ego is on the raceline
        elif gap < 0 or age > p.max_detection_age or not self.opp_on_lap or abs(d) > p.margin_side:
            return

        # Check if driving the raceline is safe
        plan = raceline_plan(s, v, self.line_s, self.line_v, self.track_length, self.limits, p.plan_duration)

        # Full margin satisfaction when starting a maneuver only
        clear, passes = check_plan(plan, opponent, self.track_length, self.ego_car, p, margins=not self.attacking)

        if clear and passes:
            if not self.attacking:
                self.get_logger().info(f"Passing on the raceline from {gap:.2f} m behind")
            self.attacking = True
            self.publish(plan)

        # Contact is predicted, or we will not successfully overtake: tuck in if we can, else commit if too late
        elif self.attacking:
            brake, can_tuck_in = self.tuck_in_plan(opponent, gap)
            if can_tuck_in or gap > car_length:
                self.get_logger().info(f"Tucking in at gap {gap:.2f} m: clear {clear}, ends ahead {passes}")
                self.tucking_in = True
                self.publish(brake)
            else:
                self.get_logger().warn(f"Committed at gap {gap:.2f} m", throttle_duration_sec=0.5)
                self.publish(plan)

    def tuck_in_plan(self, opponent: Trajectory, gap: float) -> tuple[Trajectory, bool]:
        """
        Drop back behind them: a bit slower than they drive, or full braking if that would touch them.
        Returns the plan, and whether it stays clear of them.
        """
        assert self.ego is not None and self.opp_lap is not None
        s, _, v = self.ego
        p = self.params

        # Slower than them by the distance we still have to drop back: takes about 1 s
        missing = (self.ego_car.length + max(p.car_length_range)) / 2 + p.margin_length - gap
        opp_s, _, opp_v = self.opp_lap
        follow = np.interp(self.line_s, opp_s, opp_v, period=self.track_length) - max(missing, 0.0)
        follow = np.minimum(follow, self.line_v)    # never faster than the raceline
        stop = np.zeros_like(follow)

        for speeds in (follow, stop):
            plan = raceline_plan(s, v, self.line_s, speeds, self.track_length, self.limits, p.plan_duration)
            clear, _ = check_plan(plan, opponent, self.track_length, self.ego_car, p, margins=False)
            if clear:
                break
        return plan, clear

    def stop(self, why: str) -> None:
        """State machine then leaves OVERTAKE."""
        self.attacking = False
        self.tucking_in = False
        self.get_logger().info(why)

    def publish(self, plan: Trajectory) -> None:
        """The raceline's waypoints from here to the end of the plan, at planned speeds."""
        step = self.line_s[1] - self.line_s[0]
        first, last = int(plan.s[0] / step), int(plan.s[-1] / step)
        speeds = np.interp(np.arange(first, last + 1) * step, plan.s, plan.v)
        msg = OTWpntArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        for i, speed in zip(range(first, last + 1), speeds):
            wpnt = copy.copy(self.wpnts[i % len(self.wpnts)])   # a copy: the raceline keeps its own speed
            wpnt.vx_mps = float(speed)
            msg.wpnts.append(wpnt)
        self.plan_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OvertakePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
