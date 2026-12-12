import numpy as np
import casadi as ca


class Opponent:
    """Drives the raceline at a scaled raceline speed, the same way every lap (frozen)."""

    def __init__(self, track, s_start, speed_scale, n_laps=5, ds=0.05):
        self.s = s_start + np.arange(-track.track_length, n_laps * track.track_length, ds)
        v = speed_scale * track.speed(self.s)
        self.t = np.concatenate([np.zeros(1), np.cumsum(2 * ds / (v[:-1] + v[1:]))])
        self.t -= np.interp(s_start, self.s, self.t)          # t = 0 at s_start
        self.lap_time = np.interp(s_start + track.track_length, self.s, self.t)
        self.s_at = ca.interpolant('s_at', 'bspline', [self.t], self.s)   # where it is at time t

    def s_at_np(self, t):
        return np.interp(t, self.t, self.s)

    def t_at_np(self, s):
        return np.interp(s, self.s, self.t)

    def d_at(self, s):
        return 0.0   # on the raceline


class FrozenOpponent(Opponent):
    """Repeats one recorded lap (s, d, vs) in our Frenet frame, the same way every lap; t = 0 at s_now."""

    def __init__(self, track, s_wp, d_wp, vs_wp, s_now, n_laps=5, ds=0.05, casadi=True):
        L = track.track_length
        self.s = s_now + np.arange(-L, n_laps * L, ds)
        v = np.maximum(np.interp(self.s % L, s_wp, vs_wp, period=L), 0.3)   # floor: no infinite times
        self.t = np.concatenate([np.zeros(1), np.cumsum(2 * ds / (v[:-1] + v[1:]))])
        self.t -= np.interp(s_now, self.s, self.t)
        self.lap_time = np.interp(s_now + L, self.s, self.t)
        self.d = np.interp(self.s % L, s_wp, d_wp, period=L)
        if casadi:      # only the solver needs them; building them takes a while
            self.s_at = ca.interpolant('s_at', 'bspline', [self.t], self.s)
            self._d_ca = ca.interpolant('d_at', 'bspline', [self.s], self.d)

    def d_at(self, s):
        if isinstance(s, (ca.MX, ca.SX)):      # inside solve(): s_opp is symbolic
            return self._d_ca(s)
        return np.interp(s, self.s, self.d)    # inside the DP: numpy
