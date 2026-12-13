import numpy as np
import patrol_behaviour
import itertools

# Captured the instant an engagement starts, cleared once back on patrol.
_pre_attack_wp = None
_pre_attack_pos = None


def reset_pre_attack(): 
    global _pre_attack_wp, _pre_attack_pos
    _pre_attack_wp, _pre_attack_pos = None, None


def get_pre_attack_state(): 
    return _pre_attack_wp, _pre_attack_pos


def swarm_form(dpos_2d, current_wp_idx):
    max_dist = 0.0
    if _pre_attack_pos is not None:
        for i in range(dpos_2d.shape[1]):
            dist = np.linalg.norm(dpos_2d[:, i] - _pre_attack_pos[:, i])
            max_dist = max(max_dist, dist)
    else:
        next_wp = (current_wp_idx + 1) % patrol_behaviour.NUM_WPS
        for i in range(dpos_2d.shape[1]):
            _, dist = patrol_behaviour.get_line_projection(
                dpos_2d[:, i],
                patrol_behaviour.SWARM_CHECKPOINTS[:, current_wp_idx],
                patrol_behaviour.SWARM_CHECKPOINTS[:, next_wp]
            )
            max_dist = max(max_dist, dist)

    if max_dist <= 15.0: return 0.0
    if max_dist >= 50.0: return 1.0
    return (max_dist - 15.0) / 35.0

def assign_cutoff_bearings(atk_idx, dpos_2d, epos, evel, cutoff_radius=8.0):
    n = len(atk_idx)
    if n == 0:
        return {}

    speed = np.linalg.norm(evel)
    escape_angle = np.arctan2(evel[1], evel[0]) if speed > 0.5 else 0.0

    offsets = np.linspace(-0.5 * np.pi, 0.5 * np.pi, n) #+ np.pi            # -pi to pi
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
    los_slot = target_pt - pos_i
    dist_slot = np.linalg.norm(los_slot)

    if dist_slot < close_radius:
        aim = epos - pos_i          # final approach: go straight for the enemy
        d = 0.0
    else:
        aim = los_slot
        d = delta

    dist = np.linalg.norm(aim)
    if dist < 1e-5:
        return np.zeros(2)
    angle = np.arctan2(aim[1], aim[0]) + d
    return v_max * np.array([np.cos(angle), np.sin(angle)])

def execute_neutralization(dpos_2d, dvel_2d, epos_2d, evel_2d, risk_trail, p, current_wp_idx):
    vel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int)

    if 0.5 <= risk_trail < 0.85:
        roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3
    else:
        roles[:] = 1

    slots, best_perm = patrol_behaviour.calculate_dynamic_formation(dpos_2d, roles, current_wp_idx, p)

    atk_idx = np.where(roles == 1)[0]
    cutoff_pts = assign_cutoff_bearings(atk_idx, dpos_2d, epos_2d, evel_2d, cutoff_radius=p.rho_det * 0.6)

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
            vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
        elif roles[i] == 1:
            vel_cmds[:, i] = f_intercept_deviated(
                dpos_2d[:, i], cutoff_pts[i], epos_2d, p.v_max)
        elif roles[i] == 2:
            anchor_idx, atk_idx = np.where(roles == 3)[0], np.where(roles == 1)[0]
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                ideal_midpoint = (dpos_2d[:, anchor_idx[0]] + np.mean(dpos_2d[:, atk_idx], axis=1)) / 2.0
                nav_vec = ideal_midpoint - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
            else:
                nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
                
    return vel_cmds
