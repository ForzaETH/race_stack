import json
import numpy as np
from scipy.optimize import minimize_scalar
from scipy.integrate import cumulative_trapezoid
from scipy.interpolate import CubicHermiteSpline, CubicSpline


class RibbonTrack:
    """
    Ribbon track: representation of a 3-dimensional track with all angles and bounds (C2 splines) over the arc length s
    """

    def __init__(self, s, theta, mu, phi, d_left, d_right, C0, closed=True, ds=0.01) -> None:
        """
        s:                      arc lengths, starting at 0
        theta, mu, phi:         yaw (heading), pitch (slope, positive = downhill), roll (banking) at each s
        d_left, d_right:        distances from the centerline to left and right track bounds at each s
        C0:                     start point of the centerline in world frame
        closed:                 closed track (s = 0 <=> s = L, s[-1] = L)
        ds:                     grid spacing for integrating C(s)
        """
        s = np.asarray(s, dtype=float)
        theta = np.asarray(theta, dtype=float)
        self.L = s[-1]
        self.closed = closed
        self.C0 = np.asarray(C0, dtype=float)
        self.ds = ds
        bc = "periodic" if closed else "not-a-knot"  # not-a-knot is default

        # Detrending for the heading: theta gains 2 pi k per lap, so there is a heading mismatch at the start / finish
        # We subtract a linear ramp from 0 to 2 pi k, compute the now periodic spline, and add it back afterwards.
        k = np.round((theta[-1] - theta[0]) / (2 * np.pi)) if closed else 0
        self._theta_rate = 2 * np.pi * k / self.L
        self._theta = CubicSpline(s, theta - self._theta_rate * s, bc_type=bc)

        # The samples are saved
        self.samples = dict(s=s, theta=theta, mu=np.asarray(mu, dtype=float), phi=np.asarray(phi, dtype=float),
                            d_left=np.asarray(d_left, dtype=float), d_right=np.asarray(d_right, dtype=float))

        self._mu = CubicSpline(s, mu, bc_type=bc)
        self._phi = CubicSpline(s, phi, bc_type=bc)
        self._d_left = CubicSpline(s, d_left, bc_type=bc)
        self._d_right = CubicSpline(s, d_right, bc_type=bc)

        # Centerline: integrate the tangent (see README)
        n = int(np.ceil(self.L / ds))
        grid = np.linspace(0.0, self.L, n + 1)
        T = self.frame(grid)[:, :, 0]
        C = self.C0 + cumulative_trapezoid(T, grid, axis=0, initial=0)
        # Interpolate between grid points
        self._C = CubicHermiteSpline(grid, C, T)
        self.closure_error = np.linalg.norm(C[-1] - C[0]) if closed else 0.0

    def _wrap(self, s):
        s = np.asarray(s, dtype=float)
        return np.mod(s, self.L) if self.closed else s

    def angles(self, s):
        s = self._wrap(s)
        # Add back the ramp!
        return self._theta(s) + self._theta_rate * s, self._mu(s), self._phi(s)

    def angle_derivatives(self, s):
        """d/ds of yaw, pitch and roll at s."""
        s = self._wrap(s)
        # A CubicSpline gives the first derivative directly
        return self._theta(s, 1) + self._theta_rate, self._mu(s, 1), self._phi(s, 1)

    def frame(self, s):
        """
        Road frame R(s) = [t, l, u]: t is tangent along the road, l is the lateral vector (left is positive), and
        u is the road normal.
        """
        yaw, pitch, roll = self.angles(s)
        return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)

    def rates(self, s):
        """
        Angular rates Omega(s) = (Omega_x, Omega_y, Omega_z). Omega_x is the banking rate, Omega_y is the bend /
        crest rate, and Omega_z is turn rate (analog to curvature). See README for derivations
        """
        _, pitch, roll = self.angles(s)
        dyaw, dpitch, droll = self.angle_derivatives(s)
        omega_x = droll - dyaw * np.sin(pitch)
        omega_y = dpitch * np.cos(roll) + dyaw * np.cos(pitch) * np.sin(roll)
        omega_z = dyaw * np.cos(pitch) * np.cos(roll) - dpitch * np.sin(roll)
        return np.stack([omega_x, omega_y, omega_z], axis=-1)

    def centerline(self, s):
        """Centerline C(s) in world frame."""
        return self._C(self._wrap(s))

    def surface_point(self, s, d):
        """Surface point p(s, d) = C(s) + d * l(s)."""
        l = self.frame(s)[..., :, 1]
        return self.centerline(s) + np.asarray(d, dtype=float)[..., None] * l

    def bounds(self, s):
        """Left and right track bounds in world frame."""
        s = self._wrap(s)
        return self.surface_point(s, self._d_left(s)), self.surface_point(s, -self._d_right(s))

    def _residual(self, s, P):
        """Distance from P to the road cross-section at s."""
        l = self.frame(s)[..., :, 1]
        r = P - self.centerline(s)
        s = self._wrap(s)
        # Dot product: how far P lies to the left of the centerline
        d = np.clip(np.sum(r * l, axis=-1), -self._d_right(s), self._d_left(s))
        return np.linalg.norm(r - d[..., None] * l, axis=-1)

    def project(self, P, s_prev=None, window=1.0, step=0.1):
        """
        World point P -> (s, d), searching close to s_prev +- window. We do this in cases where there is a bridge /
        underpass scenario, as a safeguard on top of the height estimate (Pz).
        """
        P = np.asarray(P, dtype=float)
        if s_prev is None:
            lo, hi = 0.0, self.L
        else:
            lo, hi = s_prev - window, s_prev + window
            if not self.closed:
                lo, hi = max(lo, 0.0), min(hi, self.L)

        # Coarse: best candidate on a grid
        cand = np.linspace(lo, hi, int(np.ceil((hi - lo) / step)) + 1)
        i = np.argmin(self._residual(cand, P))

        # Fine: bounded 1D minimization around it
        h = cand[1] - cand[0]
        a, b = cand[i] - h, cand[i] + h
        if not self.closed:
            a, b = max(a, 0.0), min(b, self.L)
        s = minimize_scalar(lambda x: self._residual(x, P), bounds=(a, b), method="bounded",
                            options={"xatol": 1e-6}).x

        s = float(self._wrap(s))
        d = float(np.dot(P - self.centerline(s), self.frame(s)[:, 1]))
        return s, d

    def to_dict(self):
        return dict({k: v.tolist() for k, v in self.samples.items()},
                    C0=self.C0.tolist(), closed=self.closed, ds=self.ds)

    @classmethod
    def from_dict(cls, data):
        return cls(**data)

    def save(self, path):
        with open(path, "w") as f:
            json.dump(self.to_dict(), f)

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls.from_dict(json.load(f))


def rot_x(a):
    a = np.asarray(a)
    c, s = np.cos(a), np.sin(a)
    R = np.zeros(a.shape + (3, 3))
    R[..., 0, 0] = 1.0
    R[..., 1, 1] = c
    R[..., 1, 2] = -s
    R[..., 2, 1] = s
    R[..., 2, 2] = c
    return R


def rot_y(a):
    a = np.asarray(a)
    c, s = np.cos(a), np.sin(a)
    R = np.zeros(a.shape + (3, 3))
    R[..., 0, 0] = c
    R[..., 0, 2] = s
    R[..., 1, 1] = 1.0
    R[..., 2, 0] = -s
    R[..., 2, 2] = c
    return R


def rot_z(a):
    a = np.asarray(a)
    c, s = np.cos(a), np.sin(a)
    R = np.zeros(a.shape + (3, 3))
    R[..., 0, 0] = c
    R[..., 0, 1] = -s
    R[..., 1, 0] = s
    R[..., 1, 1] = c
    R[..., 2, 2] = 1.0
    return R
