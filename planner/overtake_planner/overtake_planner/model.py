import casadi as ca


def dynamics(d, mu, v, c, a, kappa):
    """Rates of change per m of raceline s (instead of per s)."""
    # Metres driven per metres of s
    path_per_s = (1 - kappa * d) / ca.cos(mu)
    d_s = path_per_s * ca.sin(mu)
    mu_s = path_per_s * c - kappa * 1
    v_s = path_per_s * a / v
    t_s = path_per_s / v
    return d_s, mu_s, v_s, t_s
