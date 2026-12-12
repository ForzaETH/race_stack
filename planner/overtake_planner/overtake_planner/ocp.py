import numpy as np
import casadi as ca
from overtake_planner.model import dynamics


def solve(track, s0, length, d0=0.0, v0=1.5, opponent=None, d_guess=None, v_guess=None, v_end=None,
          ds=0.25, ay_max=2.0, a_brake=3.0, a_drive=1.5, c_max=1.5, v_max=4.5, margin=0.2,
          car_length=0.55, car_width=0.30, gap_s=0.3, gap_d=0.1, ahead_margin=0.2, p_zone=4,
          w_line=0.01, w_slack=100.0) -> dict:
    S = s0 + np.arange(0, length + 1e-9, ds)
    N = len(S) - 1
    kappa = track.curvature(S)

    opti = ca.Opti()
    d, mu, v, t = (opti.variable(N + 1) for _ in range(4))
    c, a = opti.variable(N), opti.variable(N)

    # Car must respect the dynamics
    for i in range(N):
        x0 = ca.vertcat(d[i], mu[i], v[i], t[i])
        x1 = ca.vertcat(d[i + 1], mu[i + 1], v[i + 1], t[i + 1])
        f0 = ca.vertcat(*dynamics(d[i], mu[i], v[i], c[i], a[i], kappa[i]))
        f1 = ca.vertcat(*dynamics(d[i + 1], mu[i + 1], v[i + 1], c[i], a[i], kappa[i + 1]))
        # x1 = x0 + ∫ f ds => trapezoid approximation: x1 = x0 + ds / 2 * (f0 + f1)
        opti.subject_to(x1 == x0 + ds / 2 * (f0 + f1))

    slack = ca.DM.zeros(N + 1)
    if opponent is None:
        # Closed lap
        opti.subject_to(d[N] == d[0])
        opti.subject_to(mu[N] == mu[0])
        opti.subject_to(v[N] == v[0])
        opti.subject_to(t[0] == 0)
    else:
        # Start from current state
        opti.subject_to(d[0] == d0)
        opti.subject_to(mu[0] == 0)
        opti.subject_to(v[0] == v0)
        opti.subject_to(t[0] == 0)

        # Form a box around the opponent car and stay out of it (p-norm, p=4 ~ box):
        # following gap only while behind them, just their length + margin once we're ahead
        s_opp = opponent.s_at(t)
        d_opp = opponent.d_at(s_opp)
        behind = 0.5 * (1 + ca.tanh((s_opp - S) / 0.2))      # 1 = opponent ahead of us, 0 = we are ahead
        a_box = car_length + ahead_margin + (gap_s - ahead_margin) * behind
        b_box = car_width + gap_d
        dist = (((S - s_opp) / a_box)**p_zone + ((d - d_opp) / b_box)**p_zone + 1e-9)**(1 / p_zone)  # root: well scaled
        # Soft (exact penalty): always solvable; a valid plan has slack ~ 0
        slack = opti.variable(N + 1)
        opti.subject_to(slack >= 0)
        opti.subject_to(dist >= 1 - slack)

        # Overtake done: end back on the raceline, parallel to it, at a speed it can continue with
        opti.subject_to(d[N] == 0)
        opti.subject_to(mu[N] == 0)
        if v_end is not None:
            opti.subject_to(v[N] <= v_end)

    # Car must stay on track
    opti.subject_to(opti.bounded(-track.d_right(S) + margin, d, track.d_left(S) - margin))

    # Car's braking and cornering share the tyre's friction
    v_mid = (v[:-1] + v[1:]) / 2
    opti.subject_to((a / a_brake)**2 + (v_mid**2 * c / ay_max)**2 <= 1)
    opti.subject_to(a <= a_drive)

    # Car's steering, speed and heading are bounded
    opti.subject_to(opti.bounded(-c_max, c, c_max))
    opti.subject_to(opti.bounded(0.3, v, v_max))
    opti.subject_to(opti.bounded(-1.0, mu, 1.0))

    # Solve time at the last slice (min-time), leave the raceline only where it pays
    opti.minimize(t[N] + 1e-3 * ca.sumsqr(c[1:] - c[:-1]) / ds
                  + w_line * ca.sumsqr(d) * ds
                  + (w_slack * ca.sum1(slack) if opponent is not None else 0))

    # Initial guess: the seed (e.g. from the DP), or the raceline at the current speed
    d_g = d0 * np.ones(N + 1) if d_guess is None else smooth(d_guess)
    v_g = v0 * np.ones(N + 1) if v_guess is None else smooth(v_guess)
    path = np.hypot(ds * (1 - kappa[:-1] * d_g[:-1]), np.diff(d_g))   # metres driven per slice
    # heading, curvature and accel that fit the seed (the raceline values don't when it changes lanes)
    mu_g = np.arctan2(np.gradient(d_g, ds), 1 - kappa * d_g)
    path_per_s = (1 - kappa * d_g) / np.cos(mu_g)
    c_g = (np.gradient(mu_g, ds) + kappa) / path_per_s
    a_g = v_g * np.gradient(v_g, ds) / path_per_s
    opti.set_initial(d, d_g)
    opti.set_initial(v, v_g)
    opti.set_initial(t, np.concatenate([np.zeros(1), np.cumsum(2 * path / (v_g[:-1] + v_g[1:]))]))
    opti.set_initial(mu, np.clip(mu_g, -0.9, 0.9))
    opti.set_initial(c, np.clip(c_g[:-1], -c_max, c_max))
    opti.set_initial(a, np.clip(a_g[:-1], -a_brake, a_drive))

    opti.solver('ipopt', {'print_time': False}, {'print_level': 0})
    sol = opti.solve()
    max_slack = float(np.max(sol.value(slack))) if opponent is not None else 0.0
    return dict(s=S, d=sol.value(d), mu=sol.value(mu), v=sol.value(v),
                t=sol.value(t), c=sol.value(c), a=sol.value(a),
                max_slack=max_slack, valid=max_slack < 1e-3)    # not valid = only "solved" by cutting into their box


def smooth(x, k=7):
    """Moving average (k samples, ends held) so a jagged DP seed is a usable initial guess."""
    x = np.asarray(x, dtype=float)
    return np.convolve(np.r_[np.full(k, x[0]), x, np.full(k, x[-1])], np.ones(k) / k, 'same')[k:-k]
