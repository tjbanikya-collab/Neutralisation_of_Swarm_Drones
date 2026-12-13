### PP_FF.py

import numpy as np
import patrol_behaviour


def f_pure_pursuit(pos_i, epos, v_max, k_pp=2.0):

    nav_vec = epos - pos_i
    return patrol_behaviour.saturate(k_pp * nav_vec, v_max)


def fake_feints(pos_i, epos, v_max, t, drone_idx, n_drones,           #fake_wavy
                 amplitude=3.0, base_freq=0.5, freq_step=0.15,
                 close_radius=4.0, k_pp=2.0):

    dist_vec = epos - pos_i
    dist = np.linalg.norm(dist_vec)
    if dist < close_radius:
        return f_pure_pursuit(pos_i, epos, v_max, k_pp)

    if dist < 1e-5:
        return np.zeros(2)
    nav_dir = dist_vec / dist
    normal = np.array([-nav_dir[1], nav_dir[0]])

    omega_i = base_freq + drone_idx * freq_step
    omega_cap = 0.3 * v_max / max(amplitude, 1e-5)   # turn-rate safety bound
    omega_i = min(omega_i, omega_cap)
    phase_i = 2.0 * np.pi * drone_idx / max(n_drones, 1)

    lateral = amplitude * np.sin(omega_i * t + phase_i)
    feint_target = epos + lateral * normal

    feint_nav = feint_target - pos_i
    return patrol_behaviour.saturate(k_pp * feint_nav, v_max)
    
#def feint_lioness(pos_i, epos, v_max, t, drone_idx, n_drones,           #feint_lioness
# 



# changes to be done: fake_feints: choose between 3 modes which are 
# 1. fake movement -> sinumsoidal wave movement like bees
# 2. feints -> wolf hunting schemes where fake movements to block certain ways
# 3. 
