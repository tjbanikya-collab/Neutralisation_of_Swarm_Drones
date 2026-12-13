### PP_FF.py

import numpy as np
import patrol_behaviour
from intercept_geometry import intercept_point


def f_intercept(pos_i, vel_i, epos, evel, v_max):

    aim = intercept_point(pos_i, epos, evel, v_max)
    nav_vec = aim - pos_i
    return patrol_behaviour.saturate(2.0 * nav_vec, v_max)


def fake_feints(pos_i, epos, evel, v_max, t, drone_idx, n_drones,
                 amplitude=3.0, base_freq=0.5, freq_step=0.15,
                 close_radius=4.0):

    dist_vec = epos - pos_i
    dist = np.linalg.norm(dist_vec)
    if dist < close_radius:
        return f_intercept(pos_i, None, epos, evel, v_max)

    aim = intercept_point(pos_i, epos, evel, v_max)
    nav = aim - pos_i
    nav_dist = np.linalg.norm(nav)
    if nav_dist < 1e-5:
        return np.zeros(2)
    nav_dir = nav / nav_dist
    normal = np.array([-nav_dir[1], nav_dir[0]])

    omega_i = base_freq + drone_idx * freq_step
    omega_cap = 0.3 * v_max / max(amplitude, 1e-5)   # turn-rate safety bound
    omega_i = min(omega_i, omega_cap)
    phase_i = 2.0 * np.pi * drone_idx / max(n_drones, 1)

    lateral = amplitude * np.sin(omega_i * t + phase_i)
    feint_target = aim + lateral * normal

    feint_nav = feint_target - pos_i
    return patrol_behaviour.saturate(2.0 * feint_nav, v_max)
