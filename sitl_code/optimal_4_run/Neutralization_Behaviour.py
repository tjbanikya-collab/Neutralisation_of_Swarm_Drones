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

# CHANGE 2026-09-24 (approved by user): per-engagement state for the new
# range-based PP/DP dead-band, the wing-blocking phase, and the futility
# progress history. All cleared by reset_pre_attack() (disengage / kill).
from collections import deque
_move_law = None
_block = {'phase': None, 't0': None, 'assign': None, 'reason': None}
_gap_hist = deque()

# Capped closing speed (fraction of v_max) attackers use while the group
# hasn't yet formed up around its cordon slots -- see formation_readiness()
# for the theory behind the margin that gates when this stops applying.
STAGING_SPEED_FRAC = 0.6


def reset_pre_attack():
    global _pre_attack_wp, _pre_attack_pos, _move_law
    _pre_attack_wp, _pre_attack_pos = None, None
    _move_law = None
    _block.update(phase=None, t0=None, assign=None, reason=None)
    _gap_hist.clear()


def get_block_phase():
    """(phase, reason) of the wing-blocking stage, for the node's log."""
    return _block['phase'], _block['reason']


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


def futility_cal(dpos_2d, epos_2d, evel_2d, w1=0.5, w2=0.4, w3=0.0, dist_scale=60.0,
                 t=None, p=None):
    """
    futility = w1 * distance_term + w2 * progress_term + w3 * elevation_term

    - distance_term : how far the intruder is from the swarm centroid,
      normalised by p.futility_dist_scale (default 100 m).
    - progress_term : is the chase getting anywhere? Rate at which the
      NEAREST drone's gap to the enemy shrank over the last
      p.futility_window_s seconds. Closing at p.futility_closing_ref m/s
      -> 0, constant gap -> 0.5, opening at that rate -> 1. 0.5 until a
      full window of history exists.
    - elevation_term: placeholder for a future 3D extension (w3 = 0).

    futility > futility_exit -> disengage; entry needs < futility_enter.

    CHANGE 2026-09-24 (approved by user, DECISIONS 2026-09-24): the second
    term used to be a HEADING term -- how directly the enemy's velocity
    pointed away from the swarm centroid. That encodes one enemy's
    behaviour: the SITL enemy always flees straight away from the centroid,
    so the term sat at ~1 and futility became a hidden ~36 m range trigger
    (validation_v1: 235 aborts at median 35.6 m, a drone within 20 m of the
    enemy in 185 of them). Measured progress makes no assumption about how
    the enemy moves. dist_scale also 60 -> 100 m (was below rho_engage).
    With t/p omitted (standalone callers) the old heading form is kept.
    """
    swarm_centroid = np.mean(dpos_2d, axis=1)
    dist_vec = epos_2d - swarm_centroid
    dist = np.linalg.norm(dist_vec)
    if p is not None:
        dist_scale = getattr(p, 'futility_dist_scale', dist_scale)
    dist_term = min(dist / dist_scale, 1.0)

    if t is None or p is None:
        speed = np.linalg.norm(evel_2d)
        if speed > 0.5 and dist > 1e-5:
            cos_theta = np.dot(evel_2d, dist_vec) / (speed * dist)
            second_term = (cos_theta + 1.0) / 2.0
        else:
            second_term = 0.5
    else:
        window = getattr(p, 'futility_window_s', 2.0)
        c_ref = max(getattr(p, 'futility_closing_ref', 2.0), 1e-3)
        gap = float(np.min(np.linalg.norm(dpos_2d - epos_2d[:, None], axis=0)))
        _gap_hist.append((t, gap))
        while len(_gap_hist) > 1 and _gap_hist[1][0] <= t - window:
            _gap_hist.popleft()
        t_old, gap_old = _gap_hist[0]
        if t - t_old >= 0.8 * window:
            closing = (gap_old - gap) / (t - t_old)
            second_term = float(np.clip(0.5 - closing / (2.0 * c_ref), 0.0, 1.0))
        else:
            second_term = 0.5

    elevation_term = 0.0  # TBD if/when the model goes 3D

    return w1 * dist_term + w2 * second_term + w3 * elevation_term


def decision_movement(gap, p):
    """PP/DP from RANGE with a dead-band.

    CHANGE 2026-09-24 (approved by user): was `'DP' if risk_trail >= 0.5`
    -- distance TRAVELLED, so every long chase changed tactic half-way
    regardless of where the enemy was, and the dp_switch_* config keys were
    never read. Now: gap = nearest attacker to the enemy; DP (cut-off
    points ahead of it) while far, PP (cordon + direct pursuit) once close.
    Latched per engagement; reset_pre_attack() clears it.
    """
    global _move_law
    enter = getattr(p, 'dp_range_enter', 30.0)
    exit_ = getattr(p, 'dp_range_exit', 20.0)
    if _move_law is None:
        _move_law = 'DP' if gap > enter else 'PP'
    elif _move_law == 'PP' and gap > enter:
        _move_law = 'DP'
    elif _move_law == 'DP' and gap < exit_:
        _move_law = 'PP'
    return _move_law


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
        # CHANGE 2026-09-24 (approved by user): p.staging_speed_frac (config)
        # instead of the STAGING_SPEED_FRAC literal; same default 0.6.
        return patrol_behaviour.saturate(
            1.5 * nav_vec, p.v_max * getattr(p, 'staging_speed_frac', STAGING_SPEED_FRAC))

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


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def _unit(a):
    return np.array([np.cos(a), np.sin(a)])


def _block_guidance(dpos_2d, epos_2d, evel_2d, main_i, wings, p, t, fakers=()):
    """CHANGE 2026-09-24 (approved by user): wings block the escape paths.

    Before this, wing slots were +/-30 deg either side of the enemy's
    VELOCITY at <= 12 m (cordon_formation / Deviated_Pursuit): with the
    enemy moving away that puts every slot ahead of it, which a pursuer no
    faster than the enemy cannot reach, and all attackers stayed on one
    side -- validation_v1 never enclosed the enemy (attacker bearing gap
    > 180 deg in every engagement).

    Now main + wings take evenly spaced stations round the enemy's lead
    point at p.block_standoff: main keeps its own bearing, the m-1 wings
    take the others (m = 1 + wings: 1 wing -> opposite side, 2 wings ->
    +/-120 deg), which minimises the largest bearing gap -- every escape
    direction has an attacker near it. Wings ORBIT to their stations (aim
    point stepped block_orbit_step_deg round the ring) instead of cutting
    across the enemy; main holds at standoff. Once all are within
    block_ready_tol -- or after block_max_wait_s, or if the enemy is
    moving faster than block_close_speed -- all close together on an
    intercept course (_intercept_cmd), latched until the engagement ends.

    Deliberately enemy-agnostic (user, 2026-09-24: this enemy is one type
    of many): only observed position and velocity are used, nothing about
    how or when a particular enemy reacts. Standoff and timings are
    search parameters, not values fitted to the SITL enemy.
    """
    from itertools import permutations
    R = p.block_standoff
    centre = cordon_formation.predicted_intercept_point(epos_2d, evel_2d)
    rel_m = dpos_2d[:, main_i] - centre
    beta = np.arctan2(rel_m[1], rel_m[0])
    m = 1 + len(wings)
    station_ang = [beta + 2.0 * np.pi * j / m for j in range(1, m)]

    # Wing -> station: least total angular travel; keep the previous
    # assignment unless the new one saves > 30 deg (no swapping on ties).
    bear = {w: np.arctan2(*(dpos_2d[:, w] - centre)[::-1]) for w in wings}
    def cost(perm):
        return sum(abs(_wrap(station_ang[k] - bear[w])) for w, k in zip(wings, perm))
    best = min(permutations(range(len(wings))), key=cost)
    prev = _block['assign']
    if prev is not None and set(prev) == set(wings):
        prev_perm = tuple(prev[w] for w in wings)
        if cost(prev_perm) <= cost(best) + np.deg2rad(30.0):
            best = prev_perm
    _block['assign'] = {w: k for w, k in zip(wings, best)}
    target_ang = {w: station_ang[k] for w, k in _block['assign'].items()}
    target_ang[main_i] = beta
    stations = {i: centre + R * _unit(a) for i, a in target_ang.items()}

    if _block['phase'] is None:
        _block.update(phase='position', t0=t, reason=None)
    if _block['phase'] == 'position':
        members = [main_i] + list(wings)
        if all(np.linalg.norm(dpos_2d[:, i] - stations[i]) <= p.block_ready_tol
               for i in members):
            _block.update(phase='close', reason='in_place')
        elif t - _block['t0'] >= p.block_max_wait_s:
            _block.update(phase='close', reason='timeout')
        elif np.linalg.norm(evel_2d) > p.block_close_speed:
            _block.update(phase='close', reason='enemy_fast')

    out = {}
    if _block['phase'] == 'close':
        for i in [main_i] + list(wings):
            out[i] = _intercept_cmd(dpos_2d[:, i], epos_2d, evel_2d, p)
        return out

    out[main_i] = patrol_behaviour.saturate(
        1.5 * (stations[main_i] - dpos_2d[:, main_i]), p.v_max)
    # Fakers hold at standoff on their own bearing while the ring forms,
    # then return to their feint laws in the close phase (not returned
    # here then). Without this, at N >= 6 the fakers' feints reached the
    # enemy first and set it running before the wings were in place
    # (kinematic check 2026-09-24: close reason 'enemy_fast' at N=8).
    for f in fakers:
        rel = dpos_2d[:, f] - centre
        hold = centre + R * rel / max(np.linalg.norm(rel), 1e-6)
        out[f] = patrol_behaviour.saturate(1.5 * (hold - dpos_2d[:, f]), p.v_max)
    # Shortest route to a station that stays outside the standoff circle:
    # tangent line, then arc. The aim point is on the circle, stepped round
    # from the wing's own bearing by the tangent angle acos(R/r) (~90 deg
    # when far, 0 on the circle), at least block_orbit_step_deg, and never
    # past the station itself.
    step = np.deg2rad(p.block_orbit_step_deg)
    for w in wings:
        rel = dpos_2d[:, w] - centre
        r = max(np.linalg.norm(rel), 1e-6)
        phi = np.arctan2(rel[1], rel[0])
        dphi = _wrap(target_ang[w] - phi)
        lead = max(np.arccos(min(R / r, 1.0)), step)
        aim = (centre + R * _unit(phi + np.sign(dphi) * lead)
               if abs(dphi) > lead else stations[w])
        out[w] = patrol_behaviour.saturate(1.5 * (aim - dpos_2d[:, w]), p.v_max)

    # Nobody may overshoot INTO the standoff circle while positioning.
    # Measured (rework_check, n8_b000_block, ground truth): drones arriving
    # at v_max overshot the 20 m standoff to 13-15 m -- the station gain
    # only brakes within ~7 m and PX4 lags the command by ~0.6 s -- which
    # set the enemy running before the ring had formed (close reason
    # 'enemy_fast' in every engagement). Cap the INWARD radial speed to
    # what can still stop at the circle: v*lag + v^2/(2a) <= r - R.
    a, lag = p.block_brake_accel, 0.6   # lag: PX4 response fitted in Phase 3
    for i, v in out.items():
        rel = dpos_2d[:, i] - centre
        r = max(np.linalg.norm(rel), 1e-6)
        rhat = rel / r
        v_in = -float(v @ rhat)
        room = max(r - R, 0.0)
        v_allow = a * (-lag + np.sqrt(lag * lag + 2.0 * room / a))
        if v_in > v_allow:
            out[i] = v + (v_in - v_allow) * rhat
    return out


def _intercept_cmd(pos, epos, evel, p, finish_radius=5.0):
    """CHANGE 2026-09-24 (approved by user): closing law for the blocking
    group. Aims at the earliest point where a pursuer at v_max meets the
    enemy if the enemy holds its OBSERVED velocity -- solves
    |epos + evel*tau - pos| = v_max*tau for the smallest tau > 0. Pure
    pursuit falls behind any enemy as fast as the drone unless the enemy
    runs into it; an intercept aim lets a wing that is ahead or to the side
    cut the enemy off. No solution (the pursuer cannot catch it on its
    current course), or already inside finish_radius -> pure pursuit.
    """
    r = epos - pos
    if np.linalg.norm(r) < finish_radius:
        return PP_FF.f_pure_pursuit(pos, epos, p.v_max)
    a = float(evel @ evel - p.v_max ** 2)
    b = float(2.0 * (r @ evel))
    c = float(r @ r)
    tau = None
    if abs(a) < 1e-6:
        if b < 0.0:
            tau = -c / b
    else:
        disc = b * b - 4.0 * a * c
        if disc >= 0.0:
            roots = [(-b - np.sqrt(disc)) / (2.0 * a), (-b + np.sqrt(disc)) / (2.0 * a)]
            pos_roots = [x for x in roots if x > 0.0]
            tau = min(pos_roots) if pos_roots else None
    if tau is None:
        return PP_FF.f_pure_pursuit(pos, epos, p.v_max)
    aim = epos + evel * tau - pos
    return p.v_max * aim / max(np.linalg.norm(aim), 1e-6)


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

    # CHANGE 2026-09-24 (approved by user): range-based, was risk_trail >= 0.5.
    gap = (min(np.linalg.norm(dpos_2d[:, i] - epos_2d) for i in atk_idx)
           if atk_idx else np.inf)
    move_law = decision_movement(gap, p)

    # CHANGE 2026-09-24 (approved by user): wing blocking -- see
    # _block_guidance. Takes over main + wings; fakers keep their laws.
    wings = [i for i in atk_idx if sub_roles.get(i) == 'wing']
    mains = [i for i in atk_idx if sub_roles.get(i) == 'main']
    block_vel = {}
    if getattr(p, 'wing_mode', 'cordon') == 'block' and wings and mains:
        fakers = [i for i in atk_idx if sub_roles.get(i) == 'faker']
        block_vel = _block_guidance(dpos_2d, epos_2d, evel_2d, mains[0], wings, p, t,
                                    fakers=fakers)
    # Scale the cutoff/cordon arc with the sensor's practical detection
    # range rather than a fixed default (documentation Ch. 3). Shared by
    # both DP's cutoff points and PP's cordon points for now -- see
    # cordon_formation.assign_cordon_points for the theory on giving PP
    # its own independently-tuned radius later.
    # CHANGE 2026-09-24 (approved by user): scale/min/max from config
    # (cutoff_radius_scale/min/max) -- the keys existed, unread. Same defaults.
    cutoff_radius = float(np.clip(p.rho_det_max * getattr(p, 'cutoff_radius_scale', 0.15),
                                  getattr(p, 'cutoff_radius_min', 4.0),
                                  getattr(p, 'cutoff_radius_max', 12.0)))

    cutoff_pts = {}
    cordon_pts = {}
    formation_ready = True

    if move_law == 'DP' and len(atk_idx) > 0:
        cutoff_pts = Deviated_Pursuit.assign_cutoff_bearings(
            atk_idx, epos_2d, evel_2d, sub_roles, side, cutoff_radius=cutoff_radius)
    elif move_law == 'PP' and len(atk_idx) > 0:
        cordon_pts = cordon_formation.assign_cordon_points(
            atk_idx, epos_2d, evel_2d, sub_roles, side, cordon_radius=cutoff_radius)
        # CHANGE 2026-09-24 (approved by user): margin from config
        # (formation_margin, default 1.05), was the function default.
        formation_ready, _spread = formation_readiness(
            dpos_2d, atk_idx, cordon_pts, margin=getattr(p, 'formation_margin', 1.05))

    support_slots = _support_ring(dpos_2d, roles, anchor_idx, atk_idx, p)

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
            vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)

        elif roles[i] == 1 and i in block_vel:
            vel_cmds[:, i] = block_vel[i]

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
