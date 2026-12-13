### Neutralization_Behaviour.py

import numpy as np
from scipy.optimize import linear_sum_assignment
from swarm_config import formation_radius
import patrol_behaviour

import Deviated_Pursuit
import PP_FF
import role_allocation
import cordon_formation

# Captured the instant an engagement starts, cleared once back on patrol.
_pre_attack_wp = None
_pre_attack_pos = None

# Capped closing speed (fraction of v_max) attackers use while the group
# hasn't yet formed up around its cordon slots -- see formation_readiness()
# for the theory behind the margin that gates when this stops applying.
STAGING_SPEED_FRAC = 0.6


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

    # CHANGE 2026-09-24 (user's definition, DECISIONS 2026-09-24): band
    # widened from 15-60 m (/45) to 15-100 m (/85). With the old band the
    # 0.85 abort fired after 53.25 m of travel -- shorter than the typical
    # 70 m engage range, so chases were cut off ~11 m from the enemy
    # (validation_v1: 129 aborts, 86 % with a drone within 20 m). Now 0.85
    # = 87.25 m and the 0.5 PP->DP / 3-attacker switch = 57.5 m. The same
    # band also gates ENTRY via route cross-track (else-branch above).
    if max_dist <= 15.0: return 0.0
    if max_dist >= 100.0: return 1.0
    return (max_dist - 15.0) / 85.0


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


def formation_readiness(dpos_2d, atk_idx, cordon_points, margin=1.05):
    """
    Gate for "is the attacker group formed up enough to commit at full
    speed, or should it still be closing together".

    Mechanism: compare the farthest attacker's distance from its own
    cordon slot against the nearest attacker's distance from its slot.
    A ratio near 1.0 means every attacker is roughly equally far from
    being in position -- nobody has sprinted ahead of the rest. A large
    ratio means one drone (almost always main, since it has no lateral
    offset to cover) is already close while a wing is still far out --
    the exact "wing too far" symptom seen in the swarm log.

    Returns (ready: bool, spread_ratio: float). spread_ratio is
    returned mainly so you can log it during tuning.

    TUNING -- margin:
      This plays the same conceptual role as the "give chase once risk
      is ~1.05x the threshold" idea, just applied one level down, to
      formation coordination rather than the whole engage/disengage
      call. Treat it as a hysteresis band, same family as rho_engage /
      rho_disengage in code_swarm_go2.Params:
        - Too tight (close to 1.0): the group almost never reports
          "ready" -- attackers stay capped at STAGING_SPEED_FRAC
          indefinitely and main never actually gets to close the kill.
        - Too loose (> ~1.3): "ready" fires while a wing is still
          meaningfully behind, and you're back to the haphazard-chase
          symptom this gate exists to fix.
      Reasonable starting sweep: margin in [1.05, 1.20]. Tune it against
      your sim by logging spread_ratio over a few engagements and
      picking the value where "ready" starts firing right as the wings
      visually converge with main, not noticeably before.
    """
    if not cordon_points:
        return True, 0.0

    dists = [np.linalg.norm(dpos_2d[:, i] - cordon_points[i]) for i in cordon_points]
    max_dist = max(dists)
    min_dist = max(min(dists), 1e-3)
    spread_ratio = max_dist / min_dist
    return spread_ratio <= margin, spread_ratio


def interception_dp(pos_i, epos_2d, target_pt, p):

    return Deviated_Pursuit.f_intercept_deviated(
        pos_i, target_pt, epos_2d, p.v_max, close_radius=p.rho_kill)


def interception_pp(pos_i, epos_2d, evel_2d, p, t, drone_idx, sub_role, side_sign,
                     cordon_pt=None, formation_ready=True, use_feints=True):
    """
    Layer 2 -- individual guidance-law selection for the PP movement
    law. main/wing are now routed through a shared cordon point
    (cordon_formation.assign_cordon_points, computed once for the whole
    attacker group in execute_neutralization) instead of each drone
    rotating its own local vector via PP_FF.feint_lioness -- that
    per-drone rotation is what let two wings end up at very different
    absolute separations from each other depending on individual range
    to the enemy. fakers are unchanged: they never hold a cordon slot,
    they keep throwing off the enemy / blocking the less-likely paths
    exactly as before.

    formation_ready (from formation_readiness(), computed once per tick
    in execute_neutralization) additionally gates main/wing between two
    behaviours:
      - not ready : close on the shared cordon slot at a capped speed
        (STAGING_SPEED_FRAC) so the whole group arrives together.
      - ready     : main pursues the enemy directly to close the kill;
        wing holds/tightens its cordon slot at full speed to keep
        blocking its flank.
    """
    if sub_role == 'faker':
        if not use_feints:
            return PP_FF.f_pure_pursuit(pos_i, epos_2d, p.v_max)
        if drone_idx % 2 == 0:
            return PP_FF.feint_wavy(pos_i, epos_2d, p.v_max, t, drone_idx,
                                     n_drones=p.NUM_DRONES, close_radius=p.rho_kill)
        return PP_FF.feint_return(pos_i, epos_2d, p.v_max, t, drone_idx,
                                   n_drones=p.NUM_DRONES, close_radius=p.rho_kill)

    if cordon_pt is None:
        # Fallback -- no shared geometry available (e.g. this function
        # called standalone without going through execute_neutralization).
        return PP_FF.f_pure_pursuit(pos_i, epos_2d, p.v_max)

    if not formation_ready:
        nav_vec = cordon_pt - pos_i
        return patrol_behaviour.saturate(1.5 * nav_vec, p.v_max * STAGING_SPEED_FRAC)

    if sub_role == 'main':
        return PP_FF.f_pure_pursuit(pos_i, epos_2d, p.v_max)

    # wing, formed up -- hold/tighten the cordon slot at full speed.
    nav_vec = cordon_pt - pos_i
    return patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)


def _support_ring(dpos_2d, roles, anchor_idx, atk_idx, p):
    """CHANGE 2026-09-21 (F-17, approved by user): ring slots around the support midpoint.

    Returns {drone_idx: target} for 2+ supports, {} otherwise (callers
    then fall back to the single midpoint, the old behaviour).
    """
    sup = list(np.where(roles == 2)[0])
    spacing = getattr(p, 'formation_min_spacing', 0.0)
    if len(sup) < 2 or spacing <= 0.0 or len(anchor_idx) == 0 or len(atk_idx) == 0:
        return {}
    mid = (dpos_2d[:, anchor_idx[0]] + np.mean(dpos_2d[:, atk_idx], axis=1)) / 2.0
    R = formation_radius(len(sup), 0.0, spacing)
    k = len(sup)
    ring = np.array([[mid[0] + R * np.cos(2 * np.pi * j / k),
                      mid[1] + R * np.sin(2 * np.pi * j / k)] for j in range(k)])
    cost = np.linalg.norm(dpos_2d[:, sup].T[:, None, :] - ring[None, :, :], axis=2)
    r_ind, c_ind = linear_sum_assignment(cost)
    return {sup[r]: ring[c] for r, c in zip(r_ind, c_ind)}


def execute_neutralization(dpos_2d, dvel_2d, epos_2d, evel_2d, risk_trail, p,
                            current_wp_idx, profiles, t=0.0):
    """
    Layer 1 (role_allocation.assign_roles / assign_attacker_subroles)
    decides who does what -- team role, and for attackers, sub-role
    (main/wing/faker) and flank. Layer 2 (the loop below) has each drone
    execute its own guidance law from that decision, with no further
    coordination needed, EXCEPT for one shared piece of state computed
    once per tick for the whole attacker group: PP-mode cordon points
    (cordon_formation.assign_cordon_points) and the formation_readiness
    gate derived from them. That single shared computation is what
    keeps main/wings moving as one formation instead of each running
    its guidance law off purely local information.

    dvel_2d is accepted for interface stability / future guidance laws
    that may need it -- neither layer currently reads it.

    Returns:
        vel_cmds  : (2, NUM_DRONES) velocity command array
        roles     : (NUM_DRONES,) int array  (0=transit, 1=attacker,
                                              2=support, 3=anchor)
        sub_roles : {drone_idx: 'main' | 'wing' | 'faker'}  attackers only
    """
    vel_cmds = np.zeros((2, p.NUM_DRONES))

    roles = role_allocation.assign_roles(dpos_2d, epos_2d, risk_trail, profiles, p)
    anchor_idx = np.where(roles == 3)[0]
    atk_idx    = list(np.where(roles == 1)[0])
    sub_roles, side = role_allocation.assign_attacker_subroles(dpos_2d, atk_idx, epos_2d, p=p)

    # Needed for roles 0/3 (and as the role-2 fallback).
    slots, best_perm = patrol_behaviour.calculate_dynamic_formation(
        dpos_2d, roles, current_wp_idx, p)

    move_law = decision_movement(risk_trail)
    # Scale the cutoff/cordon arc with the sensor's practical detection
    # range rather than a fixed default (documentation Ch. 3). Shared by
    # both DP's cutoff points and PP's cordon points for now -- see
    # cordon_formation.assign_cordon_points for the theory on giving PP
    # its own independently-tuned radius later.
    cutoff_radius = float(np.clip(p.rho_det_max * 0.15, 4.0, 12.0))

    cutoff_pts = {}
    cordon_pts = {}
    formation_ready = True

    if move_law == 'DP' and len(atk_idx) > 0:
        cutoff_pts = Deviated_Pursuit.assign_cutoff_bearings(
            atk_idx, epos_2d, evel_2d, sub_roles, side, cutoff_radius=cutoff_radius)
    elif move_law == 'PP' and len(atk_idx) > 0:
        cordon_pts = cordon_formation.assign_cordon_points(
            atk_idx, epos_2d, evel_2d, sub_roles, side, cordon_radius=cutoff_radius)
        formation_ready, _spread = formation_readiness(dpos_2d, atk_idx, cordon_pts)

    support_slots = _support_ring(dpos_2d, roles, anchor_idx, atk_idx, p)

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
            vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)

        elif roles[i] == 1:
            if move_law == 'DP':
                target_pt = cutoff_pts.get(i, epos_2d)
                vel_cmds[:, i] = interception_dp(dpos_2d[:, i], epos_2d, target_pt, p)
            else:
                vel_cmds[:, i] = interception_pp(
                    dpos_2d[:, i], epos_2d, evel_2d, p, t, i,
                    sub_roles.get(i, 'main'), side.get(i, 1.0),
                    cordon_pt=cordon_pts.get(i), formation_ready=formation_ready)

        elif roles[i] == 2:
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                ideal_midpoint = (dpos_2d[:, anchor_idx[0]] + np.mean(dpos_2d[:, atk_idx], axis=1)) / 2.0
                # CHANGE 2026-09-21 (F-17, approved by user): with 2+ supports (N >= 6 in
                # high-risk mode) every one was sent to this SAME point --
                # measured support/support contacts. Spread them on a ring
                # around it, radius from formation_radius so neighbours stay
                # >= formation_min_spacing apart. One support: unchanged.
                target = support_slots.get(i, ideal_midpoint) if support_slots else ideal_midpoint
                nav_vec = target - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
            else:
                nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)

    return vel_cmds, roles, sub_roles
