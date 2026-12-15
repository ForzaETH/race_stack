"""ROS 2 node: decides when to overtake and publishes the plan during the maneuver."""

import copy
import numpy as np
import rclpy

from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from f110_msgs.msg import ObstacleArray, OpponentTrajectory, OTWpntArray, WpntArray
from forza_config_ros import load_car_config_ros
from stack_master.qos import LATCHED_QOS
from overtake_planner.overtake import (EgoCar, Trajectory, check_plan, predict_opponent, raceline_limits,
                                       raceline_plan, travel_time)
from overtake_planner.solver import Raceline, find_pass
from overtake_planner.overtake_planner_parameters_codegen import overtake_planner as parameters


class OvertakePlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("overtake_planner")
        self.params = parameters.ParamListener(self).get_params()

        car = load_car_config_ros(self.params.racecar_version)
        if car.length_m is None:
            raise RuntimeError(f"length_m is missing in the car_model.yaml for {self.params.racecar_version}")

        self.ego_car = EgoCar(car.length_m, car.width_m, car.wheelbase)
        self.max_curvature = 1 / car.min_radius_curv_m

        # Obtain the raceline and the scaled raceline from the global plan
        self.raceline: WpntArray | None = None
        self.scaled_raceline: WpntArray | None = None
        self.create_subscription(WpntArray, "/global_waypoints", self.raceline_cb, LATCHED_QOS)
        self.create_subscription(WpntArray, "/global_waypoints_scaled", self.scaled_raceline_cb, LATCHED_QOS)

        # State of ego and opponent
        # s [m], d [m], speed [m/s], heading [rad]
        self.ego: tuple[float, float, float, float] | None = None
        self.ego_time = 0.0                                                     # when we were there [s]
        self.opp_seen: tuple[float, float] | None = None                        # s [m], time of the detection [s]
        self.opp_lap: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None   # s, d, v learned by the GP
        self.opp_on_lap = False                                                 # true if opponent is driving the predicted lap
        self.create_subscription(Odometry, "/car_state/frenet/odom", self.ego_cb, 10)
        self.create_subscription(ObstacleArray, "/perception/obstacles", self.obstacles_cb, 10)
        self.create_subscription(OpponentTrajectory, "/opponent_trajectory", self.opponent_cb, LATCHED_QOS)

        # The attack (overtaking pass)
        self.attacking = False
        self.tucking_in = False  # braking to get back behind the opponent
        # The line we attack on, at each raceline waypoint: offset [m] and speed [m/s]
        self.attack_d: np.ndarray | None = None
        self.attack_v: np.ndarray | None = None
        self.attack_end = 0.0   # where this line is back on the raceline [m]
        self.attack_s = 0.0  # where we are on this line [m]
        self.plan_pub = self.create_publisher(OTWpntArray, "/planner/avoidance/otwpnts", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/planner/avoidance/markers", 10)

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

        self.line = Raceline(
            s=self.line_s,
            v=self.line_v,
            kappa=np.array([w.kappa_radpm for w in self.wpnts]),
            d_left=np.array([w.d_left for w in self.wpnts]),
            d_right=np.array([w.d_right for w in self.wpnts]),
            length=self.track_length)

        full = list(self.raceline.wpnts)[:-1]
        self.limits = raceline_limits(
            v_full=np.array([w.vx_mps for w in full]),
            ax_full=np.array([w.ax_mps2 for w in full]),
            kappa=np.array([w.kappa_radpm for w in full]),
            v_scaled=self.line_v)

        self.get_logger().info(f"Raceline: {self.track_length:.1f} m, {self.limits}")

        # Compile the solver now instead of at the first attack: search once, with an opponent half a lap ahead
        far_away = predict_opponent(self.track_length / 2, 0.0, self.line_s, np.zeros_like(self.line_s), self.line_v,
                                    self.track_length, 2 * self.params.plan_duration)
        find_pass(0.0, 0.0, 0.0, self.line_v[0], far_away, self.line, self.ego_car, self.limits, self.max_curvature,
                  self.params)
        self.get_logger().info("Solver ready")

    def ego_cb(self, msg: Odometry) -> None:
        speed = msg.twist.twist.linear  # along (x) and across (y) the raceline
        heading = float(np.arctan2(speed.y, max(speed.x, 0.1)))
        # Our real speed: more than the speed along the raceline if we drive diagonally
        v = float(np.hypot(speed.x, speed.y))
        self.ego = (msg.pose.pose.position.x, msg.pose.pose.position.y, v, heading)
        self.ego_time = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9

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
        if msg.lap_count < self.params.min_laps_seen:
            return
        self.opp_on_lap = msg.opp_is_on_trajectory

        # Ignore a lap the GP itself is unsure about, keep the last good one
        wpnts = list(msg.oppwpnts)
        uncertainty = np.median([np.sqrt(w.vs_var) / max(w.proj_vs_mps, 0.1) for w in wpnts])
        if uncertainty > self.params.max_speed_uncertainty:
            self.get_logger().info(f"Ignoring the learned lap: speed uncertain by {100 * uncertainty:.0f} %")
            return

        self.opp_lap = (
            np.array([w.s_m for w in wpnts]),
            np.array([w.d_m for w in wpnts]),
            np.array([w.proj_vs_mps for w in wpnts]))

    def gap_to(self, s: float) -> float:
        assert self.ego is not None
        half_lap = self.track_length / 2
        gap = s - (self.ego[0] + self.ego_car.wheelbase / 2)
        return (gap + half_lap) % self.track_length - half_lap  # always within half a lap

    def loop(self) -> None:
        """Checks if driving the raceline would mean a safe pass now."""
        if self.ego is None or self.opp_seen is None or self.opp_lap is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        # Get ego state, moved to where we are now: while the solver runs, we receive no new positions
        s, d, v, heading = self.ego
        v_along = v * np.cos(heading)   # our speed along the raceline [m/s]
        s = (s + v_along * max(now - self.ego_time, 0.0)) % self.track_length
        self.ego, self.ego_time = (s, d, v, heading), now

        s_seen, t_seen = self.opp_seen
        age = max(now - t_seen, 0.0)
        p = self.params

        # Predict opponent state
        opponent = predict_opponent(s_seen, age, *self.opp_lap, self.track_length, 2 * p.plan_duration)
        gap = self.gap_to(float(np.interp(0.0, opponent.t, opponent.s)))

        # Middle to middle distance at which the bumpers touch
        car_length = (self.ego_car.length + max(p.car_length_range)) / 2

        # Tucking in: brake until we are behind them with the margin, and not closing in anymore
        if self.tucking_in:
            behind = gap > car_length + p.margin_length and v <= opponent.v[0]
            # Only stop near the raceline, otherwise the car jumps sideways
            if (behind or gap < -car_length) and abs(d) < p.margin_side:
                self.stop(f"Tucked in at gap {gap:.2f} m")
            else:
                self.publish(self.tuck_in_plan(opponent, gap)[0])
            return

        if self.attacking:
            # Successful pass if we are a car length + margin ahead, and have driven our line to its end
            line_done = self.line_left() == 0.0
            if gap < -car_length - p.margin_length and line_done:
                self.stop("ATTACK SUCCESSFUL!")
                return

        # Only start if they are ahead, seen ahead, drive as per the prediction, and the ego is on the raceline
        elif gap < 0 or age > p.max_detection_age or not self.opp_on_lap or abs(d) > p.margin_side:
            return

        # Not attacking: try the raceline first
        else:
            self.choose_line()

        # Drive the attack line from where we are now
        plan = self.plan_along(self.attack_v)

        # Full margin satisfaction when starting a maneuver only
        clear, passes = check_plan(plan, opponent, self.track_length, self.ego_car, p, margins=not self.attacking)

        # The raceline is blocked: look for another way past
        if not self.attacking and not (clear and passes):
            # It takes a moment: plan from where both cars will be by then
            s_then = (s + v_along * p.solve_time) % self.track_length
            opponent = predict_opponent(
                s_seen,
                age + p.solve_time,
                *self.opp_lap,
                self.track_length,
                2 * p.plan_duration)
            found = find_pass(
                s_then,
                d,
                heading,
                v,
                opponent,
                self.line,
                self.ego_car,
                self.limits,
                self.max_curvature,
                p)
            if found is None:
                return
            self.choose_line(found)

            # Does it still work from where we really are now?
            took = self.get_clock().now().nanoseconds * 1e-9 - now
            self.get_logger().info(f"Search took {1000 * took:.0f} ms")
            self.ego, self.ego_time = ((s + v_along * took) % self.track_length, d, v, heading), now + took
            opponent = predict_opponent(s_seen, age + took, *self.opp_lap, self.track_length, 2 * p.plan_duration)
            plan = self.plan_along(self.attack_v)
            clear, passes = check_plan(plan, opponent, self.track_length, self.ego_car, p, margins=False)
            if not (clear and passes):
                return

        if clear and passes:
            if not self.attacking:
                self.get_logger().info(
                    f"Passing from {gap:.2f} m behind, up to {np.abs(plan.d).max():.2f} m off the raceline")
                self.draw(self.to_msg(plan))
            self.attacking = True
            self.publish(plan)

        # Contact is predicted, or we will not successfully overtake: tuck in if we can, else commit if too late.
        # Never tuck in once we are ahead: we would brake right beside them
        elif self.attacking:
            brake, can_tuck_in = self.tuck_in_plan(opponent, gap)
            if gap > 0 and (can_tuck_in or gap > car_length):
                self.get_logger().info(f"Tucking in at gap {gap:.2f} m: clear {clear}, ends ahead {passes}")
                self.tucking_in = True
                self.publish(brake)
            else:
                self.get_logger().warn(f"Committed at gap {gap:.2f} m", throttle_duration_sec=0.5)
                self.publish(plan)

    def choose_line(self, found: Trajectory | None = None) -> None:
        """Attack on the raceline, or on the line that was found. After its end we continue on the raceline."""
        assert self.ego is not None
        self.attack_d, self.attack_v = np.zeros_like(self.line_s), self.line_v.copy()
        self.attack_s = self.attack_end = self.ego[0]
        if found is not None:
            # The line starts a bit ahead of us: until there, keep the offset and speed it starts with
            s = self.ego[0]
            line_s = (found.s[0] - s) % self.track_length + found.s - found.s[0]    # from us to each point of the line
            ahead = (self.line_s - s) % self.track_length                           # from us to each waypoint
            on_line = ahead <= line_s[-1]
            self.attack_end = s + line_s[-1]
            self.attack_d[on_line] = np.interp(ahead[on_line], line_s, found.d)
            self.attack_v[on_line] = np.interp(ahead[on_line], line_s, found.v)

    def line_left(self) -> float:
        """How far it is to the end of the attack line [m], 0 once we are past it."""
        assert self.ego is not None
        half_lap = self.track_length / 2
        self.attack_s += (self.ego[0] - self.attack_s + half_lap) % self.track_length - half_lap
        return max(self.attack_end - self.attack_s, 0.0)

    def plan_along(self, speeds: np.ndarray) -> Trajectory:
        """
        Drive the attack line from here, at these speeds [m/s] (one per raceline waypoint).
        The plan covers plan_duration, or more if we need longer to reach the end of the line.
        """
        assert self.ego is not None and self.attack_d is not None
        s, _, v, _ = self.ego
        duration = self.params.plan_duration
        plan = raceline_plan(s, v, self.line_s, speeds, self.track_length, self.limits, 2 * duration)
        plan.d = np.interp(plan.s, self.line_s, self.attack_d, period=self.track_length)
        left = self.line_left()
        plan.d[plan.s >= s + left] = 0.0

        # Off the raceline our path is longer or shorter: same formula as in drive_step
        kappa = np.interp(plan.s, self.line_s, self.line.kappa, period=self.track_length)
        path = np.hypot(np.diff(plan.s) * (1 - kappa * plan.d)[:-1], np.diff(plan.d))
        plan.t = travel_time(np.append(0.0, np.cumsum(path)), plan.v)
        keep = (plan.t <= duration) | (plan.s <= s + left)

        return Trajectory(plan.t[keep], plan.s[keep], plan.d[keep], plan.v[keep])

    def tuck_in_plan(self, opponent: Trajectory, gap: float) -> tuple[Trajectory, bool]:
        """
        Drop back behind them: a bit slower than they drive, or full braking if that would touch them.
        Returns the plan, and whether it stays clear of them.
        """
        assert self.ego is not None and self.opp_lap is not None and self.attack_v is not None
        p = self.params

        # Slower than them by the distance we still have to drop back: takes about 1 s
        missing = (self.ego_car.length + max(p.car_length_range)) / 2 + p.margin_length - gap
        opp_s, _, opp_v = self.opp_lap
        follow = np.interp(self.line_s, opp_s, opp_v, period=self.track_length) - max(missing, 0.0)
        follow = np.minimum(follow, self.attack_v)  # never faster than the attack line
        stop = np.zeros_like(follow)

        for speeds in (follow, stop):
            plan = self.plan_along(speeds)
            clear, _ = check_plan(plan, opponent, self.track_length, self.ego_car, p, margins=False)
            if clear:
                break
        return plan, clear

    def stop(self, why: str) -> None:
        """State machine then leaves OVERTAKE."""
        self.attacking = False
        self.tucking_in = False
        self.get_logger().info(why)

    def to_msg(self, plan: Trajectory) -> OTWpntArray:
        """The plan as waypoints: the raceline's, moved sideways and at the planned speeds."""
        step = self.line_s[1] - self.line_s[0]
        first = int(plan.s[0] / step)
        last = max(int(plan.s[-1] / step), first + 1)   # at least 2 waypoints, for the slopes
        numbers = np.arange(first, last + 1)
        offsets, speeds = (np.interp(numbers * step, plan.s, x) for x in (plan.d, plan.v))
        slopes = np.gradient(offsets, step)     # metres sideways per metre of raceline

        msg = OTWpntArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        for i, d, v, slope in zip(numbers, offsets, speeds, slopes):
            wpnt = copy.copy(self.wpnts[i % len(self.wpnts)])   # a copy: the raceline itself stays the same
            wpnt.x_m -= float(d * np.sin(wpnt.psi_rad))
            wpnt.y_m += float(d * np.cos(wpnt.psi_rad))
            wpnt.psi_rad += float(np.arctan2(slope, 1 - wpnt.kappa_radpm * d))
            wpnt.d_m = float(d)
            wpnt.vx_mps = float(v)
            msg.wpnts.append(wpnt)
        return msg

    def publish(self, plan: Trajectory) -> None:
        self.plan_pub.publish(self.to_msg(plan))

    def draw(self, msg: OTWpntArray) -> None:
        """Show the line in RViz until the next attack: red = slow, green = fast."""
        line = Marker(header=msg.header, ns="attack", type=Marker.LINE_STRIP)
        line.scale.x = 0.06             # width [m]
        line.pose.orientation.w = 1.0
        for wpnt in msg.wpnts:
            fast = min(wpnt.vx_mps / self.limits.speed, 1.0)
            line.points.append(Point(x=wpnt.x_m, y=wpnt.y_m, z=0.05))
            line.colors.append(ColorRGBA(r=1.0 - fast, g=fast, b=0.0, a=1.0))
        self.marker_pub.publish(MarkerArray(markers=[line]))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OvertakePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
