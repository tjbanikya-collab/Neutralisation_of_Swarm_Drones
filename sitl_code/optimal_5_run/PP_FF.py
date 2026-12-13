### PP_FF.py
"""
Layer 2 -- individual guidance laws.

Every function below executes ONE drone's motion from parameters
already decided by the cooperative layer (role_allocation.py). None of
them infer rank, side, or team state from raw positions -- that
inference happens exactly once in role_allocation.assign_attacker_subroles,
so PP-mode (this file) and DP-mode (Deviated_Pursuit.py) guidance agree about 
who's "central" instead of each computing it independently.
"""

import numpy as np
import patrol_behaviour


def f_pure_pursuit(pos_i, epos, v_max, k_pp=2.0):

    nav_vec = epos - pos_i
    return patrol_behaviour.saturate(k_pp * nav_vec, v_max)


def _rotate(vec, angle):
    """Rotate a 2D vector by `angle` radians (CCW positive, ENU convention)."""
    c, s = np.cos(angle), np.sin(angle)
    return np.array([c * vec[0] - s * vec[1], s * vec[0] + c * vec[1]])


def feint_wavy(pos_i, epos, v_max, t, drone_idx, n_drones,             #fake_wavy
               amplitude=None, base_freq=0.5, freq_step=0.15,
               close_radius=4.0, k_pp=2.0):
    """
    Bee-like sinusoidal wave about the line-of-sight to the target.

    amplitude: if None, drawn once per-drone from a fixed seed
    (drone_idx) uniformly in [0, 5] m. Deterministic rather than
    re-rolled every tick -- re-rolling every call would make the lateral
    offset jump discontinuously frame to frame, since amplitude scales
    it directly. Roll a fresh value once per engagement (e.g. when a
    drone is (re)assigned 'faker' by role_allocation) and pass it in
    explicitly if you want it to vary engagement-to-engagement instead
    of being fixed for the drone's lifetime.
    """
    if amplitude is None:
        rng = np.random.RandomState(drone_idx + 1)
        amplitude = rng.uniform(0.0, 5.0)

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


def feint_lioness(pos_i, epos, v_max, alpha, close_radius=4.0, k_pp=2.0):    #feint_lioness
    """
    DPP-style deviated pursuit at a fixed, pre-assigned offset `alpha`
    (signed: sign picks the flank), after de Souza, Castillo & Vidolov,
    "Local interaction and navigation guidance for hunters drones: a
    chase behaviour approach with real-time tests" (Robotica, 2022).

    `alpha` comes from role_allocation.assign_attacker_subroles' side
    combined with ALPHA_WING / ALPHA_FAKER -- this function only
    executes the offset, it does not decide rank or side itself (that
    used to happen inside this function; it now lives in the
    cooperative layer so DP-mode cutoff placement can agree with it).

    Falls back to direct pursuit inside close_radius, same as the
    paper's DPP -> direct-pursuit switch (a fixed offset alone doesn't
    guarantee capture at close range).
    """
    dist_vec = epos - pos_i
    dist = np.linalg.norm(dist_vec)
    if dist < close_radius or dist < 1e-5:
        return f_pure_pursuit(pos_i, epos, v_max, k_pp)

    aim = _rotate(dist_vec, alpha)
    return patrol_behaviour.saturate(k_pp * aim, v_max)


def feint_return(pos_i, epos, v_max, t, drone_idx, n_drones,            #feint_return
                  close_radius=4.0, k_pp=2.0,
                  cycle_period=6.0, retreat_frac=0.35, retreat_speed_frac=0.5):
    """
    Fake-withdrawal feint: the drone periodically peels off as if the
    engagement failed / it's returning to formation, then snaps back
    into the chase. Retreat windows are staggered per-drone (phase
    offset from drone_idx / n_drones) so only ever a subset of attackers
    is "faking failure" at once.

    Never triggers inside close_radius: a drone actually in kill range
    finishes the intercept instead of feinting a withdrawal.
    """
    dist_vec = epos - pos_i
    dist = np.linalg.norm(dist_vec)
    if dist < close_radius or dist < 1e-5:
        return f_pure_pursuit(pos_i, epos, v_max, k_pp)

    phase_offset = (drone_idx / max(n_drones, 1)) * cycle_period
    phase = (t + phase_offset) % cycle_period
    if phase < retreat_frac * cycle_period:
        retreat_dir = -dist_vec / dist
        return patrol_behaviour.saturate(
            retreat_speed_frac * v_max * retreat_dir, v_max)

    return f_pure_pursuit(pos_i, epos, v_max, k_pp)


def fake_feints(pos_i, epos, v_max, t, drone_idx, n_drones, mode='fake_wavy',
                 alpha=0.0, close_radius=4.0, k_pp=2.0, **kwargs):
    """
    Thin backward-compatible dispatcher over the three guidance laws
    above, for standalone testing or anyone calling PP_FF directly
    without going through role_allocation.
    Neutralization_Behaviour.interception_pp does NOT route through
    this any more -- it calls feint_wavy / feint_lioness / feint_return
    directly once role_allocation has decided sub_role / side, since
    that decision is made once in the cooperative layer rather than
    re-derived per call.
    """
    if mode == 'feint_lioness':
        return feint_lioness(pos_i, epos, v_max, alpha,
                              close_radius=close_radius, k_pp=k_pp)
    if mode == 'feint_return':
        return feint_return(pos_i, epos, v_max, t, drone_idx, n_drones,
                             close_radius=close_radius, k_pp=k_pp)
    return feint_wavy(pos_i, epos, v_max, t, drone_idx, n_drones,
                       close_radius=close_radius, k_pp=k_pp)
