### cordon_formation.py
"""
Shared-geometry cordon points for PP-mode attackers.

Mirrors Deviated_Pursuit.assign_cutoff_bearings so both guidance modes
agree on where "left flank" / "right flank" sit in world space, instead
of each drone deriving its offset from its own instantaneous position
(the old feint_lioness route). That per-drone computation is what let
two wings end up at very different absolute separations from each
other depending on their individual range to the enemy -- the same
rotation angle applied to two different-length vectors produces two
different absolute offsets, which is exactly the "wing too far"
symptom seen in the swarm log.

fakers are NOT given a cordon slot here -- they don't need to hold a
blocking position, they keep running their existing feint laws in
Neutralization_Behaviour.interception_pp untouched.
"""

import numpy as np
from role_allocation import ALPHA_MAIN, ALPHA_WING

_OFFSET_BY_SUBROLE = {'main': ALPHA_MAIN, 'wing': ALPHA_WING}


def predicted_intercept_point(epos, evel, lead_time_cap=1.5):
    """
    Linear lead point: where the enemy will be if it holds its current
    velocity for `lead_time` seconds. This anchors the whole cordon on
    one shared point instead of each drone's own position -- that
    sharing is the actual fix for the haphazard-attack symptom, the
    lead itself is a secondary refinement.

    TUNING -- lead_time_cap:
      This is a simplified stand-in for a proper pursuit-evasion lead
      solve. The theory to reach for eventually is the same one behind
      Deviated Pursuit / proportional navigation: for a pursuer at
      speed v_p chasing an evader at speed v_e, the true intercept time
      solves the Apollonius-circle condition

          |target_pt - pos_pursuer| / v_p == |target_pt - epos| / v_e

      A fixed lead_time_cap ignores both current range and pursuer
      speed, so it over-leads at short range and under-leads at long
      range. A cheap upgrade that's still not a full solve:

          lead_time = clip(dist_to_enemy / max(v_max - speed, 1e-3), 0.3, 2.5)

      i.e. lead harder when closing speed is small (pursuer barely
      faster than evader) and lead less when closing fast. Reasonable
      constant while this stays a fixed cap: 0.5 - 2.0 s, for an enemy
      speed in the 5-15 m/s band and rho_kill ~ 2.5 m. Go much higher
      and the lead point can drift past where the cordon geometry still
      makes sense relative to the enemy's actual position.
    """
    speed = np.linalg.norm(evel)
    if speed < 0.5:
        return epos.copy()
    lead_time = min(lead_time_cap, 1.5)
    return epos + evel * lead_time


def assign_cordon_points(atk_idx, epos, evel, sub_roles, side,
                          cordon_radius=8.0):
    """
    One shared point per non-faker attacker, arranged around a single
    predicted intercept point using a single shared escape_angle -- same
    pattern as Deviated_Pursuit.assign_cutoff_bearings. main sits on
    the direct line (ALPHA_MAIN = 0), wings sit at +/-ALPHA_WING either
    side of it so they physically block the two lateral escape
    corridors instead of each independently "chasing with an offset".

    TUNING -- cordon_radius (deferred for later optimization per your
    note, but the theory to use when you get there):
      This should scale with the enemy's kinematics, not be a flat
      constant. Two useful anchors from pursuit-evasion / capture-radius
      theory:
        1. Apollonius-circle radius for the speed ratio v_max / v_enemy
           -- the geometric locus from which a pursuer is guaranteed to
           be able to intercept regardless of the evader's heading. A
           bigger speed advantage lets you shrink cordon_radius (you
           don't need to pre-block as wide an arc); a smaller advantage
           needs a wider one.
        2. The enemy's minimum turn radius, if you ever model one --
           the cordon needs to be wide enough that the enemy can't just
           out-turn a wing inside cordon_radius before main closes.
      As a placeholder while this stays a flat constant, something in
      [1.5, 3.0] * rho_kill is a sane starting band: wide enough that
      wings aren't crowding main's direct approach line, narrow enough
      that "cordon" doesn't mean "so far apart the enemy slips through
      the middle".
    """
    if len(atk_idx) == 0:
        return {}

    target_pt = predicted_intercept_point(epos, evel)
    speed = np.linalg.norm(evel)
    escape_angle = np.arctan2(evel[1], evel[0]) if speed > 0.5 else 0.0

    points = {}
    for i in atk_idx:
        role = sub_roles.get(i, 'wing')
        if role not in _OFFSET_BY_SUBROLE:
            continue  # faker -- handled by its own feint law, no cordon slot
        mag = _OFFSET_BY_SUBROLE[role]
        s = side.get(i, 1.0)
        angle = escape_angle + s * mag
        points[i] = target_pt + cordon_radius * np.array(
            [np.cos(angle), np.sin(angle)])

    return points
