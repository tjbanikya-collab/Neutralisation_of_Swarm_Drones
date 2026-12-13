### role_allocation.py
"""
Layer 1 -- cooperative role allocation.

Everything in this file decides *what role a drone has* (team role, and
for attackers, sub-role + which flank) from state shared across the
whole engagement. It never executes motion. The individual guidance
laws in PP_FF.py and Deviated_Pursuit.py (and cordon_formation.py for
the shared PP-mode cordon geometry) are Layer 2: given a role already
decided here, each drone runs its own guidance law with no further need
to coordinate, and critically, without re-deriving rank or side from
raw positions the way the old PP_FF._feint_lioness used to -- that
inference happens exactly once, here, so DP-mode cutoff placement,
PP-mode cordon placement, and PP-mode deviated pursuit all agree about
who's "central" and which flank is which, instead of each computing it
independently with heuristics that could disagree.
"""

import numpy as np
from scipy.optimize import linear_sum_assignment

#   main  : no offset. Central agent, shortest distance to the target,
#           gets priority in movement -- a direct chase.
#   wing  : moderate offset. Blocks one lateral escape corridor each --
#           exactly two wing slots exist so the pair can cover both
#           flanks (left/right of the enemy), hunting-style.
#   faker : largest offset. Works only to corner / throw off the enemy
#           on the less-likely paths -- not expected to close the kill
#           itself.
# CHANGE 2026-09-24 (approved by user): read from swarm_config
# (alpha_wing_deg / alpha_faker_deg) instead of literals. The config keys
# existed but nothing read them, so a trial that set them changed nothing.
# Same defaults (30 / 65 deg). Deviated_Pursuit and cordon_formation import
# these names, so they pick the configured values up too.
import swarm_config as _swarm_config
_C = _swarm_config.load()
ALPHA_MAIN  = 0.0
ALPHA_WING  = _C.alpha_wing
ALPHA_FAKER = _C.alpha_faker

_ROLE_CODE = {'anchor': 3, 'attacker': 1, 'support': 2, 'transit': 0}


def _team_composition(risk_trail, n, lo=0.5, hi=0.85):
    """
    Compute team roles for n drones.

      Normal mode   (risk_trail < 0.5)   : every non-anchor drone attacks.
                                            n=5 -> 4 attackers, 1 anchor.
      High-risk mode (0.5 <= risk_trail < 0.85):
                                            attack with just enough to
                                            flank -- 1 main + up to 2
                                            wings -- and hold the rest
                                            in reserve as support.
                                            n=5 -> 3 attackers, 1
                                            support, 1 anchor (matches
                                            "1 main, 2 wings, 1 support,
                                            1 anchor").
      Very high risk / futile (risk_trail >= 0.85) never reaches this
      function -- code_swarm_go2's mode switch drops back to patrol
      before execute_neutralization is even called.

    TUNING -- the 0.5 / 0.85 thresholds:
      These come from swarm_form()'s risk_trail, which is itself a
      fraction of how far the swarm has drifted from its patrol line
      relative to a fixed distance band (15 m / 100 m there, since
      2026-09-24; was 15 / 60). Keep these
      two numbers consistent with each other rather than tuning this
      threshold in isolation: if you widen or narrow the 15/60 band in
      swarm_form, revisit 0.5/0.85 here and 0.85 in code_swarm_go2's
      mode-switch condition together, since all three are reading the
      same underlying quantity.
    """
    # CHANGE 2026-09-24 (approved by user): thresholds passed in from config
    # (reduced_team_risk, risk_trail_exit) instead of hardcoded 0.5 / 0.85.
    # Defaults unchanged. risk_trail's band is now 15-100 m (patch 0007).
    n_anc = 1
    if lo <= risk_trail < hi:
        n_atk = min(3, max(0, n - n_anc))
    else:
        n_atk = max(0, n - n_anc)

    n_sup = n - n_atk - n_anc
    return ['attacker'] * n_atk + ['support'] * n_sup + ['anchor'] * n_anc


def _role_cost(role, drone_idx, dpos_2d, epos_2d, profiles):
    """
    Lower is better. The geometric term does essentially all the work
    today: closest-to-target for 'attacker', most-central-in-formation
    for 'anchor'/'support'. The preference term is a placeholder for a
    future heterogeneous swarm -- every DroneProfile currently returns
    1.0 for every role, so pref_cost is 0 for every drone and doesn't
    perturb today's (homogeneous) assignment.
    """
    pos = dpos_2d[:, drone_idx]

    if role == 'attacker':
        geo_cost = np.linalg.norm(pos - epos_2d)
    else:  # anchor / support: prefer a well-placed, central drone
        centroid = np.mean(dpos_2d, axis=1)
        geo_cost = np.linalg.norm(pos - centroid)

    pref = profiles[drone_idx].role_preference.get(role, 1.0)
    pref_cost = (1.0 - pref) * 10.0
    return geo_cost + pref_cost


def assign_roles(dpos_2d, epos_2d, risk_trail, profiles, p):
    """
    Fitness-based replacement for the old hardcoded
    `roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3` slot
    assignment. Minimizes total (role-slot -> drone) cost across the team.

    Solved with the Hungarian algorithm rather than the brute-force
    permutation search this replaces. This is an exact optimum for a
    square cost-matrix assignment problem, not an approximation, but it
    is polynomial instead of factorial -- at N=8 brute force is 40,320
    permutations evaluated twice per tick inside a 100 ms budget, which
    overruns the control-loop deadline and cascades into PX4 offboard
    heartbeat loss. See optimizer/SPEC.md §1.1(b), and
    test_assignment_matches_bruteforce.py for the equivalence check.

    Note on ties: anchor and support have identical geometric cost (both
    score by distance to the swarm centroid) and role_preference is
    uniform, so many assignments are exactly optimal. Hungarian may pick
    a different tie-break than the old permutation-order-first-wins
    search. Total cost is identical; which specific drone is labelled
    anchor vs support among equally-central drones is arbitrary in both.

    Returns roles: (NUM_DRONES,) int array, same coding as before
    (0=transit, 1=attacker, 2=support, 3=anchor).
    """
    n = p.NUM_DRONES
    team = _team_composition(risk_trail, n,
                             getattr(p, 'reduced_team_risk', 0.5),
                             getattr(p, 'risk_trail_exit', 0.85))
    assert len(team) == n, "team composition must cover every drone"

    cost = np.empty((n, n))
    for slot in range(n):
        for drone_idx in range(n):
            cost[slot, drone_idx] = _role_cost(
                team[slot], drone_idx, dpos_2d, epos_2d, profiles)

    slot_ind, drone_ind = linear_sum_assignment(cost)

    roles = np.zeros(n, dtype=int)
    for slot, drone_idx in zip(slot_ind, drone_ind):
        roles[drone_idx] = _ROLE_CODE[team[slot]]

    # CHANGE 2026-09-21 (F-17, approved by user): role hysteresis. Keep the previous roles
    # while they are still within role_hysteresis of optimal and the team
    # composition (how many of each role) is unchanged. Roles of the same
    # type are interchangeable slots, so a previous assignment's cost is
    # just the sum of each drone's cost for the role it held.
    h = getattr(p, 'role_hysteresis', 0.0)
    if h > 0.0:
        prev = _STICKY['roles']
        if (_STICKY['n'] == n and prev is not None
                and sorted(prev.tolist()) == sorted(roles.tolist())):
            code_to_role = {v: k for k, v in _ROLE_CODE.items()}
            opt = cost[slot_ind, drone_ind].sum()
            kept = sum(_role_cost(code_to_role[prev[d]], d, dpos_2d, epos_2d, profiles)
                       for d in range(n))
            if kept <= (1.0 + h) * opt + 1e-9:
                roles = prev.copy()
        _STICKY['n'], _STICKY['roles'] = n, roles.copy()
    return roles


# CHANGE 2026-09-21 (F-17, approved by user): previous engagement assignments, for the
# stickiness in assign_roles / assign_attacker_subroles. Module state: one
# swarm per process; reset when the drone count changes.
_STICKY = {'n': None, 'roles': None, 'sub': None, 'side': None}


def assign_attacker_subroles(dpos_2d, atk_idx, epos_2d, p=None):
    """
    Splits the current attacker set into main/wing/faker and decides
    each attacker's flank (side), from state shared across the whole
    attacker group (every attacker's position + the target's position)
    rather than each drone inferring it from local info alone.

    Recomputed fresh every call -- there's no fixed drone-to-subrole
    identity, so a wing that becomes the closest attacker is promoted to
    main automatically on the next call (and a main that falls behind is
    demoted), matching the chase-behaviour paper's "roles recomputed
    from relative position only, no fixed hierarchy" design.

    Sub-role counts: exactly 1 main (closest attacker), up to 2 wing
    (one per flank), remainder faker. n_atk=5 -> 1 main/2 wing/2 faker;
    n_atk=3 (high-risk composition) -> 1 main/2 wing/0 faker.

    Wing side assignment is FORCED onto opposite flanks rather than
    left to each wing's own cross-product sign. Two independently
    computed signs can agree by coincidence (e.g. both wings happen to
    start on the same side of the pursuit line), which leaves one whole
    lateral escape corridor unblocked -- exactly the gap a hunting
    formation is meant to close. Pinning them apart guarantees both
    corridors are always covered.

    Returns:
      sub_roles: {drone_idx: 'main' | 'wing' | 'faker'}
      side:      {drone_idx: +1.0 | -1.0}  -- which flank of the LOS
                 from the attacker-group centroid to the target.
    """
    sub_roles, side = {}, {}
    n = len(atk_idx)
    if n == 0:
        return sub_roles, side

    dists = {i: np.linalg.norm(dpos_2d[:, i] - epos_2d) for i in atk_idx}
    # CHANGE 2026-09-21 (F-17, approved by user): sub-role hysteresis. A drone that held
    # 'main' (or 'wing') last tick ranks as if subrole_hysteresis closer,
    # so near-equal ranges no longer swap main/wing every tick. 0 = old.
    h = getattr(p, 'subrole_hysteresis', 0.0) if p is not None else 0.0
    prev_sub = _STICKY['sub'] or {}
    def sticky_key(i):
        bonus = 1.0 - h if prev_sub.get(i) == 'main' else 1.0
        return dists[i] * bonus
    ranked = sorted(atk_idx, key=sticky_key)
    if h > 0.0 and len(ranked) > 1:
        rest0 = ranked[1:]
        rest0.sort(key=lambda i: dists[i] * ((1.0 - h) if prev_sub.get(i) == 'wing' else 1.0))
        ranked = ranked[:1] + rest0

    sub_roles[ranked[0]] = 'main'
    rest = ranked[1:]
    n_wing = min(2, len(rest))          # at most one wing per flank
    for i in rest[:n_wing]:
        sub_roles[i] = 'wing'
    for i in rest[n_wing:]:
        sub_roles[i] = 'faker'

    if n > 1:
        centroid = np.mean(dpos_2d[:, atk_idx], axis=1)
        los = epos_2d - centroid

        def lateral_scalar(i):
            lat = dpos_2d[:, i] - centroid
            return los[0] * lat[1] - los[1] * lat[0]

        wing_ids = [i for i in atk_idx if sub_roles.get(i) == 'wing']
        if len(wing_ids) == 2:
            # Pin the two wings to opposite flanks outright instead of
            # trusting each one's independent cross-product sign.
            wing_ids.sort(key=lateral_scalar)
            side[wing_ids[0]], side[wing_ids[1]] = -1.0, 1.0
            # CHANGE 2026-09-21 (F-17, approved by user): flank stickiness. The sort above
            # swaps the wings' flanks the instant their lateral order
            # crosses, sending them THROUGH each other to the opposite
            # cordon points (measured wing/wing contacts). Keep the previous
            # flanks unless the order is reversed by more than
            # flank_swap_margin_m metres. 0 = old behaviour.
            m = getattr(p, 'flank_swap_margin_m', 0.0) if p is not None else 0.0
            prev_side = _STICKY['side'] or {}
            a, b = wing_ids
            if m > 0.0 and a in prev_side and b in prev_side and prev_side[a] != prev_side[b]:
                los_n = max(np.linalg.norm(los), 1e-6)
                # lateral offsets in metres (cross product / |los|)
                la, lb = lateral_scalar(a) / los_n, lateral_scalar(b) / los_n
                neg, pos = (a, b) if prev_side[a] < 0 else (b, a)
                l_neg, l_pos = (la, lb) if neg == a else (lb, la)
                if l_neg - l_pos < m:     # not clearly reversed: keep flanks
                    side[neg], side[pos] = -1.0, 1.0
        else:
            for i in wing_ids:
                s = lateral_scalar(i)
                side[i] = np.sign(s) if s != 0.0 else (1.0 if i % 2 == 0 else -1.0)

        # main + fakers: natural sign is fine, they don't need to be
        # forced apart from each other the way the two blocking wings do.
        for i in atk_idx:
            if i in side:
                continue
            s = lateral_scalar(i)
            side[i] = np.sign(s) if s != 0.0 else (1.0 if i % 2 == 0 else -1.0)
    else:
        side[ranked[0]] = 1.0

    if p is not None:
        _STICKY['sub'], _STICKY['side'] = dict(sub_roles), dict(side)
    return sub_roles, side
