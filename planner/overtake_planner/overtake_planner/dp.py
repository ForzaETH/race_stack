import numpy as np
from numba import njit

# Coarse dynamic programme for the attack's first guess. Grid over (lateral offset d, speed v, time-gap bin) at
# slices along s; each cell keeps the earliest arrival time. Written as plain loops compiled by numba (same rules as
# the former numpy version, identical seeds on the recorded starts, ~28x faster). The first call compiles (~2 s);
# cache=True keeps the machine code on disk, so later runs start at full speed.


@njit(cache=True)
def _interp_u(x, x0, dx, y):
    """y sampled on the uniform grid x0 + i*dx, linear in between, clamped at the ends."""
    f = (x - x0) / dx
    if f <= 0:
        return y[0]
    i = int(f)
    if i >= len(y) - 1:
        return y[-1]
    w = f - i
    return y[i] * (1 - w) + y[i + 1] * w


@njit(cache=True)
def _dp(S, kappa, lo_d, hi_d, D, V, g0, bin_dt, n_g, i_d0, i_v0, i_g0, dd, dv,
        ay_max, a_brake, a_drive, a_ell, a_ahead, b_ell, p_zone, extra,
        o_t0, o_dt, o_s_of_t, o_s0, o_ds, o_d_of_s, o_t_of_s):
    n_s, n_d, n_v = len(S), len(D), len(V)
    INF = 1e18
    T = np.full((n_d, n_v, n_g), INF)           # earliest arrival time per (d, v, gap bin) at the current slice
    T[i_d0, i_v0, i_g0] = 0.0
    back = np.full((n_s, n_d, n_v, n_g), -1, np.int32)   # where each cell was reached from (flat index)
    for i in range(n_s - 1):
        s1, ds, k_ = S[i + 1], S[i + 1] - S[i], kappa[i]
        t_opp_s1 = _interp_u(s1, o_s0, o_ds, o_t_of_s)   # when they pass s1: our gap to them in time
        T_new = np.full((n_d, n_v, n_g), INF)
        for a in range(n_d):
            d_src = D[a]
            for b in range(n_v):
                v_src = V[b]
                lat = v_src * v_src * abs(k_ / (1 - k_ * d_src))   # lateral accel on the offset circle
                if lat > ay_max:
                    continue
                for g in range(n_g):
                    t_src = T[a, b, g]
                    if t_src >= INF:                     # not reachable
                        continue
                    for k in range(-2, 3):               # move 0, +-1, +-2 offset cells per slice
                        j_d = a + k
                        if j_d < 0 or j_d >= n_d:
                            continue
                        d1 = D[j_d]
                        if d1 < lo_d[i + 1] or d1 > hi_d[i + 1]:   # off the track
                            continue
                        path = np.hypot(ds * (1 - k_ * d_src), k * dd)   # metres driven
                        for j_v in range(n_v):
                            v1 = V[j_v]
                            # grid rounding: count only what's beyond half a cell
                            v_eff = v1 - min(max(v1 - v_src, -dv / 2), dv / 2)
                            acc = (v_eff * v_eff - v_src * v_src) / (2 * path)
                            if acc > a_drive or (acc / a_brake) ** 2 + (lat / ay_max) ** 2 > 1:   # motor / grip
                                continue
                            t_new = t_src + 2 * path / (v_src + v1)
                            # keep-out box (p-norm, p=4 ~ box): following gap behind them, only their length +
                            # margin once we're ahead; `extra` keeps the coarse DP slightly conservative
                            s_opp = _interp_u(t_new, o_t0, o_dt, o_s_of_t)
                            a_zone = (a_ell if s_opp > s1 else a_ahead) + extra
                            d_opp = _interp_u(s_opp, o_s0, o_ds, o_d_of_s)
                            if (abs((s1 - s_opp) / a_zone) ** p_zone
                                    + abs((d1 - d_opp) / (b_ell + extra)) ** p_zone) < 1:
                                continue
                            j_g = min(max(int(round((t_new - t_opp_s1 - g0) / bin_dt)), 0), n_g - 1)
                            if t_new < T_new[j_d, j_v, j_g]:
                                T_new[j_d, j_v, j_g] = t_new
                                back[i + 1, j_d, j_v, j_g] = (a * n_v + b) * n_g + g
        T = T_new
    return T, back


def dp_seed(track, opp, s0, length, d0, v0, ds=None, dd=0.2, dv=0.4, bin_dt=0.1,
            ay_max=2.0, a_brake=3.0, a_drive=1.5, v_max=4.5, margin=0.2,
            a_ell=0.85, a_ahead=0.75, b_ell=0.40, p_zone=4, extra=0.05, v_end=None):
    # a slice must be long enough to gain one speed cell at top speed within a_drive (the grid rounding counts half
    # a cell): shorter, the DP can't accelerate at speed and every seed trails (bag ot_attack11, baku)
    ds_min = ((v_max + dv / 2)**2 - v_max**2) / (2 * a_drive)
    ds = ds if ds is not None else max(1.0, np.ceil(ds_min / 0.25) * 0.25)
    assert ds >= ds_min - 1e-9, f'DP: ds {ds} too short to accelerate at {v_max} m/s (needs {ds_min:.2f})'
    S = s0 + np.arange(0, length + 1e-9, ds)
    D = np.arange(-3.0, 3.0 + 1e-9, dd)          # candidate offsets (filtered by track bounds per slice)
    V = np.linspace(0.4, v_max, int(np.ceil((v_max - 0.4) / dv)) + 1)   # candidate speeds, top = v_max
    gap_bins = np.arange(-2.0, 4.0 + 1e-9, bin_dt)
    i_d = int(np.argmin(abs(D - d0)))
    i_v = max(int(np.searchsorted(V, v0 + 1e-9)) - 1, 0)   # round the start speed down (up could break grip)
    i_g = int(np.argmin(abs(gap_bins - (0.0 - opp.t_at_np(s0)))))
    kappa = np.r_[track.curvature(S[:-1]), 0.0]  # slice i uses the curvature where it starts
    lo_d, hi_d = -track.d_right(S) + margin, track.d_left(S) - margin
    # the opponent on uniform grids, so a lookup is one index: s(t) resampled in time, d(s) and t(s) are uniform in s
    o_dt = 0.005
    t_u = np.arange(opp.t[0], opp.t[-1], o_dt)
    T, back = _dp(S, kappa, lo_d, hi_d, D, V, gap_bins[0], bin_dt, len(gap_bins), i_d, i_v, i_g, dd, dv,
                  ay_max, a_brake, a_drive, a_ell, a_ahead, b_ell, float(p_zone), extra,
                  t_u[0], o_dt, np.interp(t_u, opp.t, opp.s), opp.s[0], opp.s[1] - opp.s[0], opp.d, opp.t)

    T[np.abs(D) > dd / 2, :, :] = np.inf         # end back on the raceline, like solve()
    if v_end is not None:
        T[:, V > v_end, :] = np.inf
    if T.min() >= 1e17:
        raise RuntimeError('DP: nothing reachable')
    n_v, n_g = len(V), len(gap_bins)
    cells = [int(np.argmin(T))]                  # earliest final state = furthest ahead
    for i in range(len(S) - 1, 0, -1):
        a, b, g = np.unravel_index(cells[-1], T.shape)
        cells.append(int(back[i, a, b, g]))
    cells = np.array(cells[::-1])
    return S, D[cells // (n_v * n_g)], V[(cells % (n_v * n_g)) // n_g]
