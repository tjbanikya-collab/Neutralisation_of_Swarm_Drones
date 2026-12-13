#### Deviated_Pursuit.py

import numpy as np

from role_allocation import ALPHA_MAIN, ALPHA_WING, ALPHA_FAKER

_OFFSET_BY_SUBROLE = {'main': ALPHA_MAIN, 'wing': ALPHA_WING, 'faker': ALPHA_FAKER}


def assign_cutoff_bearings(atk_idx, epos, evel, sub_roles, side, cutoff_radius=8.0):
    
    if len(atk_idx) == 0:
        return {}

    speed = np.linalg.norm(evel)
    escape_angle = np.arctan2(evel[1], evel[0]) if speed > 0.5 else 0.0

    points = {}
    for i in atk_idx:
        role = sub_roles.get(i, 'wing')
        mag = _OFFSET_BY_SUBROLE.get(role, ALPHA_WING)
        s = side.get(i, 1.0)
        angle = escape_angle + s * mag
        points[i] = epos + cutoff_radius * np.array(
            [np.cos(angle), np.sin(angle)])

    return points


def f_intercept_deviated(pos_i, target_pt, epos, v_max, delta=0.35,
                          close_radius=4.0):

    los_slot = target_pt - pos_i
    dist_slot = np.linalg.norm(los_slot)

    if dist_slot < close_radius:
        aim = epos - pos_i
        d = 0.0
    else:
        aim = los_slot
        d = delta

    dist = np.linalg.norm(aim)
    if dist < 1e-5:
        return np.zeros(2)
    angle = np.arctan2(aim[1], aim[0]) + d
    return v_max * np.array([np.cos(angle), np.sin(angle)])
