#### Deviated_Pursuit.py

import numpy as np
import itertools


def assign_cutoff_bearings(atk_idx, dpos_2d, epos, evel, cutoff_radius=8.0):
    """
    Spread attacker drones across a +/-90 deg arc ahead of the enemy's
    current escape heading, then assign drones to arc points via the
    lowest-cost permutation.
    """
    n = len(atk_idx)
    if n == 0:
        return {}

    speed = np.linalg.norm(evel)
    escape_angle = np.arctan2(evel[1], evel[0]) if speed > 0.5 else 0.0

    offsets = np.linspace(-0.5 * np.pi, 0.5 * np.pi, n)
    points = [
        epos + cutoff_radius * np.array([np.cos(escape_angle + off),
                                          np.sin(escape_angle + off)])
        for off in offsets
    ]

    best_cost, best_perm = float('inf'), list(range(n))
    for perm in itertools.permutations(range(n)):
        cost = sum(np.linalg.norm(dpos_2d[:, atk_idx[i]] - points[perm[i]])
                   for i in range(n))
        if cost < best_cost:
            best_cost, best_perm = cost, perm

    return {atk_idx[i]: points[best_perm[i]] for i in range(n)}


def f_intercept_deviated(pos_i, target_pt, epos, v_max, delta=0.35,
                          close_radius=4.0):
    """
    Two-phase deviated pursuit: aim at the assigned cutoff point with a
    constant heading offset `delta` while far away, switch to direct pure
    pursuit at the enemy's current position inside close_radius.
    """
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