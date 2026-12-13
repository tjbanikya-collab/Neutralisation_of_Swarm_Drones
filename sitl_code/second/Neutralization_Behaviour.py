### Neutralization_Behaviour.py

import numpy as np
import patrol_behaviour

import Deviated_Pursuit
import PP_FF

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
    if max_dist >= 60.0: return 1.0
    return (max_dist - 15.0) / 45.0


def futility_cal(dpos_2d, epos_2d, evel_2d, w1=0.5, w2=0.4, w3=0.0, dist_scale=60.0):
    """
    futility = w1 * distance_term + w2 * heading_term + w3 * elevation_term

    - distance_term : how far the intruder already is from the swarm
      centroid, normalised against the sensor's practical range
      (dist_scale ~ rho_det_max order of magnitude).
    - heading_term  : how aligned the intruder's velocity is with the
      vector pointing AWAY from the swarm. Already fleeing outward scores
      near 1 (more futile to commit resources chasing it down); already
      closing in on the swarm scores near 0.
    - elevation_term: placeholder for a future 3D extension. w3=0 while the
      model stays 2D -- kept as an explicit term rather than omitted so the
      formula doesn't need restructuring when that changes.

    futility > 0.7 -> prefer disengage/avoid over committing to neutralise.
    """
    swarm_centroid = np.mean(dpos_2d, axis=1)
    dist_vec = epos_2d - swarm_centroid
    dist = np.linalg.norm(dist_vec)
    dist_term = min(dist / dist_scale, 1.0)

    speed = np.linalg.norm(evel_2d)
    if speed > 0.5 and dist > 1e-5:
        cos_theta = np.dot(evel_2d, dist_vec) / (speed * dist)
        heading_term = (cos_theta + 1.0) / 2.0
    else:
        heading_term = 0.5  # unknown / near-stationary -> neutral

    elevation_term = 0.0  # TBD if/when the model goes 3D

    return w1 * dist_term + w2 * heading_term + w3 * elevation_term


def decision_movement(risk_trail):

    return 'DP' if risk_trail >= 0.5 else 'PP'


def interception_dp(pos_i, dpos_2d, atk_idx, drone_slot, epos_2d, evel_2d, p, cutoff_radius):

    cutoff_pts = Deviated_Pursuit.assign_cutoff_bearings(
        atk_idx, dpos_2d, epos_2d, evel_2d, cutoff_radius=cutoff_radius)
    target_pt = cutoff_pts.get(drone_slot, epos_2d)
    return Deviated_Pursuit.f_intercept_deviated(
        pos_i, target_pt, epos_2d, p.v_max, close_radius=p.rho_kill)


def interception_pp(pos_i, vel_i, epos_2d, evel_2d, p, t, local_idx, n_drones, use_feints=True):

    if use_feints:
        return PP_FF.fake_feints(
            pos_i, epos_2d, p.v_max, t, local_idx, n_drones,
            close_radius=p.rho_kill)
    return PP_FF.f_pure_pursuit(pos_i, epos_2d, p.v_max)


def execute_neutralization(dpos_2d, dvel_2d, epos_2d, evel_2d, risk_trail, p,
                            current_wp_idx, t=0.0):
    """
    Decide roles, then dispatch each drone to the right guidance law.

    roles: 0/3 = transit/anchor (hold formation slot), 1 = attacker
    (intercept), 2 = support (hold midpoint between anchor and attackers).
    """
    vel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int)

    if 0.5 <= risk_trail < 0.85:
        roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3
        # TBD: decentralised role auction (CBBA-style) instead of fixed slots
    else:
        roles[:] = 1

    anchor_idx = np.where(roles == 3)[0]
    atk_idx    = list(np.where(roles == 1)[0])

    # Needed for roles 0/3 (and as the role-2 fallback) -- was previously
    # never computed because this call was commented out, leaving `slots`
    # and `best_perm` undefined below.
    slots, best_perm = patrol_behaviour.calculate_dynamic_formation(
        dpos_2d, roles, current_wp_idx, p)

    move_law = decision_movement(risk_trail)
    # Scale the cutoff arc with the sensor's practical detection range
    # rather than the old fixed 8.0 m default (documentation Ch. 3).
    cutoff_radius = float(np.clip(p.rho_det_max * 0.15, 4.0, 12.0))

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
            vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)

        elif roles[i] == 1:
            if move_law == 'DP' and len(atk_idx) > 0:
                vel_cmds[:, i] = interception_dp(
                    dpos_2d[:, i], dpos_2d, atk_idx, i,
                    epos_2d, evel_2d, p, cutoff_radius)
            else:
                local_idx = atk_idx.index(i) if i in atk_idx else 0
                vel_cmds[:, i] = interception_pp(
                    dpos_2d[:, i], dvel_2d[:, i], epos_2d, evel_2d,
                    p, t, local_idx, max(len(atk_idx), 1))

        elif roles[i] == 2:
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                ideal_midpoint = (dpos_2d[:, anchor_idx[0]] + np.mean(dpos_2d[:, atk_idx], axis=1)) / 2.0
                nav_vec = ideal_midpoint - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
            else:
                nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)

    return vel_cmds
