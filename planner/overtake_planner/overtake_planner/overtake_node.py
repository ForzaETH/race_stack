import multiprocessing
import os
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool

import numpy as np
import rclpy
from rclpy.node import Node
from stack_master.qos import LATCHED_QOS
from f110_msgs.msg import WpntArray, ObstacleArray, OTWpntArray, Wpnt, OpponentTrajectory
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from overtake_planner.track import Track
from overtake_planner.opponent import FrozenOpponent
from overtake_planner.dp import dp_seed
from overtake_planner.ocp import solve


class OvertakePlanner(Node):
    """Predicts the opponent with the GP (/opponent_trajectory, prediction package). While trailing, precomputes an attack from
    trigger points along the lap (start state = how we passed that point last time) and fires the plan
    when we pass a trigger point in the same state again. While the attack runs it republishes the plan on the spliner
    topic (state machine overtake_mode:=overtake_planner drives it) and stops on abort or when the plan is done."""

    def __init__(self):
        super().__init__('overtake_planner')
        p = lambda name, default: float(self.declare_parameter(name, default).value)
        self.horizon = p('horizon', 25.0)     # [m] planned ahead
        self.max_gap = p('max_gap', 10.0)     # [m] only attack when the opponent is this close
        self.trail_gap = p('trail_gap', 4.0)  # [m] only plan while trailing this close
        self.t_plan = p('plan_time', 7.0)     # [s] first guess of a plan's compute time (then measured)
        self.ay_param = p('ay_max', 0.0)      # 0: take it from our (sector-scaled) raceline
        self.v_param = p('v_max', 0.0)        # 0: take it from our (sector-scaled) raceline
        self.retry_after = p('retry_after', 3.0)   # [s] no new attack this soon after an abort
        self.a_drive = p('a_drive', 1.5)
        self.a_brake = p('a_brake', 3.0)
        self.trigger_step = p('trigger_step', 0.0)   # [m] between trigger points; 0: ~10 per lap, at least 5 m apart
        self.min_lead = p('min_lead', 0.75)   # [m] plan counts as a pass if this far ahead at its end
        self.tol_d = p('tol_d', 0.2)          # fire only if we're where the plan starts ...
        self.tol_v = p('tol_v', 0.8)          # trailing speed varies this much lap to lap
        self.gap_bin = p('gap_bin', 0.25)     # [m] plans per trigger for gaps in these steps
        self.gap_fallback = p('gap_fallback', 0.5)   # [m] may use a plan made for a gap up to this much smaller
        self.merge_margin = p('merge_margin', 0.3)   # [m] prediction + tracking error allowed for when cutting back in
        # Cutting back in front: the plan's opponent may be gap_fallback further back than the real one (plan made
        # for a smaller gap) and the prediction/tracking a bit off. Clear the opponent by all of it, on top of 0.2 m.
        self.ahead_margin = 0.2 + self.gap_fallback + self.merge_margin
        self.dp_dv = p('dp_dv', 0.4)          # [m/s] DP speed grid: coarse is fine, the NLP refines it
        self.abort_tol = p('abort_tol', 0.5)  # [m] us vs them off the plan (before committing) -> abort
        self.abort_tol_opp = p('abort_tol_opp', 1.0)   # [m] opponent this far off its prediction -> abort
        self.track: Track = None  # type: ignore[assignment]   # set by wp_cb, the callbacks wait for it
        self.opp_traj: tuple = None  # type: ignore[assignment]  # set by traj_cb (GP)
        self.ego = self.opp_s = None
        self.t_opp = 0.0    # last time perception saw the opponent
        self.pending = None  # trigger the latest plan is for: nothing new is planned until we pass it
        self.opp_on = True  # the GP's verdict: opponent on its predicted trajectory
        self.prev_s = None
        self.starts = {}    # trigger s -> (d, v, gap, time) the last time we passed it
        self.plans = {}     # (trigger s, gap bin) -> (plan, start, lead)
        self.active = None  # fired plan: (start time, plan, opponent, message)
        self.t_abort = 0.0
        self.committed = False
        self.create_subscription(WpntArray, '/global_waypoints_scaled', self.wp_cb, LATCHED_QOS)   # our real speeds
        self.create_subscription(Odometry, '/car_state/frenet/odom', self.ego_cb, 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles', self.obs_cb, 10)
        self.create_subscription(OpponentTrajectory, '/opponent_trajectory', self.traj_cb, LATCHED_QOS)
        self.pub = self.create_publisher(MarkerArray, '/planner/overtake/markers', 1)
        self.plan_pub = self.create_publisher(OTWpntArray, '/planner/avoidance/otwpnts', 1)   # what the spliner publishes
        self.create_timer(0.05, self.attack_cb)
        # DP + NLP take seconds and hold Python's lock: run them in their own, lowest-priority process (nice 19; the
        # node itself must NOT be niced: its 20 Hz republish stalls under load), so the 20 Hz attack timer
        # and the callbacks never wait for them; the thread only waits for the result
        self.pool = ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn'), initializer=os.nice, initargs=(19,))
        threading.Thread(target=self.loop, daemon=True).start()   # DP + NLP take seconds: keep them off the callbacks

    def wp_cb(self, msg):
        wp = np.array([(w.s_m, w.x_m, w.y_m, w.psi_rad, w.kappa_radpm, w.d_left, w.d_right, w.vx_mps)
                       for w in msg.wpnts])
        # our scaled raceline = what we actually drive: its limits are the model's limits (new on every speed change)
        self.ay_max = self.ay_param if self.ay_param > 0 else float(np.max(wp[:, 7]**2 * np.abs(wp[:, 4])))
        self.v_max = self.v_param if self.v_param > 0 else float(np.max(wp[:, 7]))
        self.get_logger().info(f'track {wp[-1, 0]:.1f} m, ay_max {self.ay_max:.2f}, v_max {self.v_max:.2f}')
        self.plans = {}     # made with the old limits
        self.pending = None
        self.track = Track(wp)
        self.lap_time = float(np.sum(np.diff(wp[:, 0]) / np.maximum(wp[:-1, 7], 0.5)))   # starts older than ~a lap: stale
        step = self.trigger_step if self.trigger_step > 0 else max(5.0, self.track.track_length / 10)
        self.triggers = np.arange(0, self.track.track_length - 1e-9, step)

    def ego_cb(self, msg):
        now = time.time()
        s, d, v = msg.pose.pose.position.x, msg.pose.pose.position.y, msg.twist.twist.linear.x
        self.ego = (s, d, v)
        if self.track is None:
            self.prev_s = s
            return
        L = self.track.track_length
        if self.prev_s is not None:
            step = (s - self.prev_s) % L
            for c in self.triggers:
                if step < 1.0 and (c - self.prev_s) % L < step:     # just passed trigger point c
                    if c == self.pending:
                        self.pending = None                         # its plan had its chance: plan the next one
                    if self.opp_s is not None:
                        self.passed(c, d, v, (self.opp_s - s) % L, s, now)
        self.prev_s = s

    def bin(self, gap):
        return round(np.floor(gap / self.gap_bin) * self.gap_bin, 3)   # plan for a gap <= the real one: errs on the safe side

    def target(self, gap):
        """Gap to plan for: half the fallback below the one seen, so the plan covers the seen gap +-0.25 m as the
        trailing gap varies lap to lap (never under 1 m: that would start inside the following box)."""
        return self.bin(max(gap - self.gap_fallback / 2, 1.0))

    def covered(self, c, gap):
        """A plan (or a failed attempt) exists for trigger c that may be used at this gap."""
        return any(cc == c and g <= gap + 1e-6 and gap - g <= self.gap_fallback for cc, g in list(self.plans))

    def next_job(self):
        """What to plan now, or None. Only while trailing close (opponent seen, no attack running), and only for the
        next trigger we reach after the plan is done: its start = how we passed it last lap (d, v and gap)."""
        if self.pending is not None or self.opp_traj is None or self.active is not None or self.ego is None \
                or self.opp_s is None \
                or time.time() - self.t_opp > 0.5:
            return None
        s, _, v_now = self.ego
        L = self.track.track_length
        gap = (self.opp_s - s) % L
        if gap > self.trail_gap:
            return None
        need = self.t_plan * max(v_now, 1.0)       # we pass everything closer than this before the plan is ready
        ahead = lambda c: (c - s) % L + L * np.ceil(max(need - (c - s) % L, 0.0) / L)   # (short track: a lap on)
        c = min(self.triggers, key=ahead)
        st = self.starts.get(c)
        if st is None or time.time() - st[3] > 1.5 * self.lap_time:   # no fresh start for it: wait
            return None
        # the gap at that trigger last lap, not now: trailing, the gap varies along the track (opens on straights)
        # but repeats lap to lap at the same place (bag ot_attack12: 2.07/2.09/1.87/2.01 m at one trigger)
        if self.covered(c, st[2]) or (c, self.target(st[2])) in self.plans:   # done (or tried): nothing to add
            return None
        return c, st[0], st[1], self.target(st[2])

    def passed(self, c, d, v, gap, s, now):
        passing = [(g, x) for (cc, g), x in list(self.plans.items()) if cc == c and x[2] > self.min_lead]
        # a plan for our gap or a slightly smaller one (we start further back than planned: safe side), largest first
        fits = sorted([(g, x) for g, x in passing if g <= gap + 1e-6 and gap - g <= self.gap_fallback], key=lambda y: -y[0])
        if self.active is None and fits:
            g, (plan, (d0, v0, _), lead) = fits[0]
            why = ('GP says the opponent is off its trajectory' if not self.opp_on else
                   'just aborted' if time.time() - self.t_abort < self.retry_after else
                   f'start off (d {d - d0:+.2f}, v {v - v0:+.2f})' if abs(d - d0) > self.tol_d or abs(v - v0) > self.tol_v
                   else '')
            if why:
                self.get_logger().info(f'trigger {c:.1f}: not fired, {why}')
            else:
                self.fire(c, gap, plan, s, now)
        elif self.active is None and passing and gap <= self.max_gap:   # (bigger "gap": the opponent is behind us)
            self.get_logger().info(f'trigger {c:.1f}: not fired, no passing plan for gap {gap:.2f} m '
                                   f'(have {sorted(g for g, _ in passing)})')
        if self.opp_traj is not None:
            self.starts[c] = (d, v, gap, now)   # plan from the newest trailing state

    def fire(self, c, gap, plan, s, now):
        # we are already a bit past c: start the plan's clock where it has us now, and the opponent's prediction
        # from where it actually is now (numpy only: the solver's CasADi splines take too long to build here)
        L = self.track.track_length
        t_in = float(np.interp(c + (s - c + L / 2) % L - L / 2, plan['s'], plan['t']))
        opp = FrozenOpponent(self.track, *self.opp_traj, s_now=s + gap, casadi=False)
        self.active = (now - t_in, plan, opp, self.to_msg(plan), t_in)   # opponent's t = 0 is plan time t_in
        self.committed = False
        self.get_logger().info(f'FIRE at s={c:.1f} (gap {gap:.2f} m): plan {plan["t"][-1]:.1f} s, pass expected')
        self.publish(plan, opp)

    def to_msg(self, plan):
        """Plan resampled on the raceline's waypoint grid: the local planner swaps it in index by index."""
        wp, L = self.track.wp, self.track.track_length
        step = wp[1, 0] - wp[0, 0]
        i0 = int(np.ceil(plan['s'][0] / step))
        s = np.arange(i0, int(plan['s'][-1] / step) + 1) * step           # unwrapped, like the plan
        d, v, mu = (np.interp(s, plan['s'], plan[k]) for k in ('d', 'v', 'mu'))
        x, y = self.track.xy(s, d)
        msg = OTWpntArray()
        msg.header.frame_id = 'map'
        msg.wpnts = [Wpnt(id=i, s_m=float(s[i] % L), d_m=float(d[i]), x_m=float(x[i]), y_m=float(y[i]),
                          vx_mps=float(v[i]), psi_rad=float(self.track.psi(s[i]) + mu[i])) for i in range(len(s))]
        return msg

    def attack_cb(self):
        """20 Hz while attacking. Until we are within the following distance of the opponent, abort if either car is
        off the plan (we are still behind: trailing is safe). After that the attack is committed: no abort, the plan
        runs to its end (dropping back to the raceline from alongside would drive into them). Perception is also
        unreliable alongside (it only sees their side), so it must not decide anything there."""
        if self.active is None or self.ego is None:
            return
        t0, plan, opp, msg, t_opp0 = self.active
        t = time.time() - t0
        L = self.track.track_length
        wrap = lambda x: (x + L / 2) % L - L / 2
        follow = 0.85                                    # car length + following gap, as in the plan's box
        if not self.committed:
            planned = wrap(np.interp(t, plan['t'], plan['s']) - opp.s_at_np(t - t_opp0))
            measured = wrap(self.ego[0] - self.opp_s) if self.opp_s is not None else -np.inf
            if max(planned, measured) > -follow:
                self.committed = True
                self.get_logger().info(f'COMMITTED at t={t:.1f} s (alongside): no abort from here')
        if not self.committed:
            if self.opp_s is None:
                err_opp = np.inf                         # lost the opponent before committing: don't go
            else:
                err_opp = wrap(self.opp_s - opp.s_at_np(t - t_opp0))
            err_ego = wrap(self.ego[0] - np.interp(t, plan['t'], plan['s']))
            # what matters is where we are relative to them, compared with the plan (a shared clock offset is harmless)
            if abs(err_ego - err_opp) > self.abort_tol or abs(err_opp) > self.abort_tol_opp or not self.opp_on:
                self.get_logger().warn(f'ABORT at t={t:.1f} s: opponent {err_opp:+.2f} m, us {err_ego:+.2f} m off the '
                                       f'plan, GP says opponent {"on" if self.opp_on else "OFF"} its trajectory')
                self.active = None
                self.t_abort = time.time()
                return
        if t > plan['t'][-1]:
            self.get_logger().info('attack plan finished')
            self.active = None
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
            self.plan_pub.publish(msg)

    def obs_cb(self, msg):
        dyn = [o for o in msg.obstacles if not o.is_static]
        if not dyn or self.track is None:
            self.opp_s = None
            return
        self.opp_s = dyn[0].s_center
        self.t_opp = time.time()

    def traj_cb(self, msg):
        if not msg.oppwpnts:
            return
        if self.opp_traj is None:
            self.get_logger().info('GP prediction received, precomputing attacks')
        # one lap of predicted line and speed along s (the GP's mean), refreshed with every fit
        self.opp_traj = tuple(np.array([getattr(w, f) for w in msg.oppwpnts]) for f in ('s_m', 'd_m', 'proj_vs_mps'))
        self.opp_on = msg.opp_is_on_trajectory

    def loop(self):
        while rclpy.ok():
            job = self.next_job()
            if job is None:
                time.sleep(0.2)
                continue
            c, d, v, gap = job
            d = float(np.clip(d, -self.track.d_right(c) + 0.25, self.track.d_left(c) - 0.25))   # inside the solver's bounds
            v = max(v, 0.5)
            self.plan_one(c, d, v, gap)
            if (c, gap) in self.plans:                   # planned (or failed for good): nothing new until we pass it
                self.pending = c

    def plan_one(self, c, d, v, gap):
        lim = dict(ay_max=self.ay_max, v_max=self.v_max, a_drive=self.a_drive, a_brake=self.a_brake)
        lim['ahead_margin'] = self.ahead_margin
        opp = FrozenOpponent(self.track, *self.opp_traj, s_now=c + gap, casadi=False)   # numpy only: lead + markers
        t0 = time.time()
        try:
            plan = self.pool.submit(plan_attack, self.track, self.opp_traj, c, gap, d, v, self.horizon, lim,
                                    self.dp_dv).result()
        except Exception as e:                           # DP dead end or IPOPT failure: say so, try the next one
            self.get_logger().warn(f'trigger {c:.1f}: no plan: {e}')
            if isinstance(e, BrokenProcessPool):         # the worker died (not just a failed solve): start a new one
                self.pool = ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn'),
                                                initializer=os.nice, initargs=(19,))
                return
            self.plans[(c, gap)] = (None, (d, v, gap), -np.inf)   # don't retry this one forever
            return
        self.t_plan = 0.7 * self.t_plan + 0.3 * (time.time() - t0)   # how far ahead to plan next time
        lead = plan['s'][-1] - opp.s_at_np(plan['t'][-1]) if plan['valid'] else -np.inf
        self.plans[(c, gap)] = (plan, (d, v, gap), lead)
        self.get_logger().info(f'trigger {c:.1f} (gap {gap:.2f} m, v {v:.2f}): plan in {time.time() - t0:.1f} s, '
                               f'valid {plan["valid"]}, lead at end {lead:+.2f} m' + ('' if lead > self.min_lead else ' (no pass)'))
        if self.active is None:
            self.publish(plan, opp)

    def publish(self, plan, opp):
        clear = Marker(action=Marker.DELETEALL)          # old boxes would linger when the plan gets shorter
        line = Marker(type=Marker.LINE_STRIP, ns='plan', id=0)
        line.header.frame_id = 'map'
        line.scale.x = 0.05
        # green: a pass; grey: collision-free but no pass in the horizon (fastest is to end up on their bumper),
        # never fired; red: the solver could not keep clear of them
        passes = plan['valid'] and plan['s'][-1] - opp.s_at_np(plan['t'][-1]) > self.min_lead
        line.color.r, line.color.g, line.color.b, line.color.a = ((0.0, 1.0, 0.0, 1.0) if passes else
                                                                  (0.6, 0.6, 0.6, 0.6) if plan['valid'] else
                                                                  (1.0, 0.0, 0.0, 1.0))
        x, y = self.track.xy(plan['s'], plan['d'])
        line.points = [Point(x=float(a), y=float(b)) for a, b in zip(x, y)]
        markers = [clear, line]
        # both cars every 0.5 s along the plan (blue = us, orange = them), fading with time
        T = plan['t'][-1]
        for k, tk in enumerate(np.arange(0, T, 0.5)):
            se = np.interp(tk, plan['t'], plan['s'])
            de = np.interp(tk, plan['t'], plan['d'])
            mu = np.interp(tk, plan['t'], plan['mu'])
            so = opp.s_at_np(tk)
            a = 1.0 - 0.8 * tk / T
            markers.append(self.box(2 * k, se, de, self.track.psi(se) + mu, (0.2, 0.4, 1.0, a)))
            markers.append(self.box(2 * k + 1, so, opp.d_at(so), self.track.psi(so), (1.0, 0.5, 0.0, a)))
        self.pub.publish(MarkerArray(markers=markers))

    def box(self, i, s, d, psi, rgba):
        m = Marker(type=Marker.CUBE, ns='cars', id=i)
        m.header.frame_id = 'map'
        x, y = self.track.xy(s, d)
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = float(np.sin(psi / 2)), float(np.cos(psi / 2))
        m.scale.x, m.scale.y, m.scale.z = 0.55, 0.30, 0.10
        m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in rgba)
        return m


def plan_attack(track, opp_traj, c, gap, d, v, horizon, lim, dp_dv):
    """Attack from trigger point c (runs in the worker process): DP seed, then the smooth min-time plan."""
    opp = FrozenOpponent(track, *opp_traj, s_now=c + gap)
    ahead = lim.pop('ahead_margin')
    # hand back to the raceline no faster than it goes there: its speed profile then brakes for what comes next
    # (bag ot_attack19: plan ended at top speed into a braking zone, off at the next corner)
    v_end = float(track.speed(c + horizon))
    S, D, V = dp_seed(track, opp, c, horizon, d, v, dv=dp_dv, a_ahead=0.55 + ahead, v_end=v_end, **lim)   # car + margin
    S2 = c + np.arange(0, horizon + 1e-9, 0.25)
    return solve(track, c, horizon, d, v, opponent=opp, ahead_margin=ahead, v_end=v_end,
                 d_guess=np.interp(S2, S, D), v_guess=np.interp(S2, S, V), **lim)


def main():
    rclpy.init()
    rclpy.spin(OvertakePlanner())
