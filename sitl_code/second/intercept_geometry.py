import numpy as np

def intercept_point(pos_i, target_pos, target_vel, v_max):

    d = target_pos - pos_i
    a = np.dot(target_vel, target_vel) - v_max ** 2
    b = 2.0 * np.dot(d, target_vel)
    c = np.dot(d, d)

    tau = None
    if abs(a) > 1e-8:
        disc = b * b - 4.0 * a * c
        if disc >= 0.0:
            sqrt_disc = np.sqrt(disc)
            t1 = (-b + sqrt_disc) / (2.0 * a)
            t2 = (-b - sqrt_disc) / (2.0 * a)
            candidates = [t for t in (t1, t2) if t > 0.0]
            if candidates:
                tau = min(candidates)
    else:
        # |target_vel| == v_max exactly -> linear case
        if abs(b) > 1e-8:
            t_lin = -c / b
            if t_lin > 0.0:
                tau = t_lin

    if tau is None:
        tau = 0.0  # unreachable at current speed -> fall back to plain pursuit

    return target_pos + target_vel * tau
