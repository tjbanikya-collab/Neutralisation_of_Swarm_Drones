"""
Known-answer tests for metrics.py (Phase 3). Added 2026-09-22.

Two layers:
  1. the geometry helpers on hand-computable cases (a tail chase must read
     ~360 deg, an even ring of m drones 360/m, a perfect ring 0 m error...)
  2. one SYNTHETIC trial end to end -- tracks + log + setpoints built so
     every headline number is known in advance: patrol on the route in a
     perfect ring, a perfect 4-drone encirclement, an abort logged with its
     cause, a scattered 3 s, then re-formed 32 m behind where an
     undisturbed patrol would be (=> 16 s lost at 2 m/s).

    python3 optimizer/test_metrics.py
"""

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
import metrics as M                                             # noqa: E402
import swarm_config                                             # noqa: E402

FAILS = []


def check(name, got, want, tol=1e-6):
    ok = (got is None and want is None) or \
         (got is not None and want is not None and abs(got - want) <= tol)
    print(f'  {"ok  " if ok else "FAIL"} {name}: got {got}, want {want} (±{tol})')
    if not ok:
        FAILS.append(name)


def test_helpers():
    print('helpers')
    d = math.radians
    check('gap: even 4 bearings', M.max_gap_deg([0, d(90), d(180), d(270)]), 90.0)
    check('gap: even 3 bearings (enclosed)', M.max_gap_deg([0, d(120), d(240)]), 120.0)
    check('gap: single bearing', M.max_gap_deg([d(37)]), 360.0)
    check('gap: tail chase, 20 deg fan', M.max_gap_deg([0, d(5), d(12), d(20)]), 340.0)
    check('gap: wraparound', M.max_gap_deg([d(350), d(10)]), 340.0)

    e = np.array([0.0, 0.0])
    ring = np.array([[10, 0], [0, 10], [-10, 0], [0, -10]], float)
    check('centroid_offset: encircled', M.centroid_offset(e, ring), 0.0)
    one_side = np.array([[20, 0], [20, 0.001], [20, -0.001]], float)
    check('centroid_offset: all on one side', M.centroid_offset(e, one_side), 1.0, 1e-4)
    check('escape: centroid on enemy', M.escape_frac(e, ring, 10.0), 0.0)
    check('escape: centroid 2 m off', M.escape_frac(e, ring + [2, 0], 10.0), 0.3)
    check('escape: saturates', M.escape_frac(e, one_side, 10.0), 1.0)

    R = 6.0
    perfect = np.array([30.0, -4.0]) + M.ring_offsets(4, R)
    check('formation: perfect ring', M.formation_error(perfect, R), 0.0, 1e-9)
    check('formation: permuted ring', M.formation_error(perfect[[2, 0, 3, 1]], R), 0.0, 1e-9)
    rot = np.array([30.0, -4.0]) + M.ring_offsets(4, R, phase=0.3)
    check('formation: rotated ring, rotation-free fit',
          M.formation_error(rot, R, fixed_orientation=False, phase_steps=240), 0.0, 0.05)
    bumped = perfect.copy()
    bumped[0] += [0.0, 0.8]
    # the centroid (and so every slot) moves 0.2 m with it: the bumped drone
    # ends 0.6 m from its slot, the other three 0.2 m -> mean 1.2 / 4 = 0.3
    check('formation: one drone bumped 0.8 m (n=4)', M.formation_error(bumped, R), 0.3, 1e-6)

    r = M.Route()
    wp1 = r.p[1]
    check('route: on waypoint 1, leg 1', r.progress(wp1, 1)[1], 0.0, 1e-9)
    s, c = r.progress(r.p[0] + 0.5 * (r.p[1] - r.p[0]), 0)
    check('route: midpoint of leg 0 progress', s, 0.5 * r.len[0], 1e-9)
    # corner cutting: just after the leg switch, 6 m short of WP1 along
    # leg 0 -- on the route (leg 0), even though leg 1's projection clamps
    near = wp1 - 6.0 * (r.p[1] - r.p[0]) / r.len[0]
    check('route: corner-cut point reads on-route', r.progress(near, 1)[1], 0.0, 1e-9)
    check('route: a full lap', r.progress(r.p[0], 7)[0], r.L, 1e-9)


def synthetic_trial():
    n, B = 4, 1.0e9
    R = swarm_config.formation_radius(n, 5.0, 6.0)
    route = M.Route()
    a, u = route.p[0], (route.p[1] - route.p[0]) / route.len[0]
    enemy_xy = np.array([0.0, 0.0])
    tt = np.round(np.arange(0.0, 45.0, 0.1), 1)    # ends at s = 54 m, inside leg 0 (60.4 m)
    tracks = {f'px4_{i}': [] for i in range(n + 1)}
    for t in tt:
        if t < 20.0:                                 # patrol along leg 0 at 2 m/s
            c = a + u * 2.0 * max(t - 2.0, 0.0)
            xy = c + M.ring_offsets(n, R)
        elif t < 30.0:                               # perfect encirclement, r = 10
            xy = enemy_xy + M.ring_offsets(n, 10.0, phase=0.25)
        elif t < 33.0:                               # scattered after the abort
            xy = np.array([[5, 5], [15, -3], [-7, 12], [9, 20]], float)
        else:                                        # re-formed at s = 30 m, moving on
            c = a + u * (30.0 + 2.0 * (t - 33.0))
            xy = c + M.ring_offsets(n, R)
        for i in range(n):
            tracks[f'px4_{i}'].append((B + t, xy[i, 0], xy[i, 1], 8.0 if (i == 0 and 24.0 <= t < 25.0) else 10.0))
        tracks[f'px4_{n}'].append((B + t, enemy_xy[0], enemy_xy[1], 10.0))
    tracks = {k: np.array(v) for k, v in tracks.items()}

    L = lambda t, msg: f'[INFO] [{B + t:.6f}] [swarm_node]: {msg}'
    roles = ' | '.join(f'px4_{i}=ATTACKER [{"main" if i == 0 else "wing"}]' for i in range(n))
    log = [L(0.0, 'Swarm node up | N=4'), L(0.5, 'GPS-IMU init | starting at WP 0')]
    log += [L(2.0, f'px4_{i} airborne at 9.9 m — mission control released') for i in range(n)]
    log += [L(20.0, 'Engaging enemy at ENU (0.0, 0.0) | risk_trail=0.100 futility=0.300 in_range=4/4')]
    log += [L(20.05 + k, '[ROLES] ' + roles) for k in range(10)]
    log += [L(30.0, 'Disengaged — back on patrol | cause=risk_trail risk_trail=0.900 futility=0.400 out_of_range=0/4')]

    omax = math.radians(30.0)
    sp = {f'px4_{i}': [] for i in range(n)}
    for t in tt:
        for i in range(n):
            ys = omax if (i == 0 and 22.0 <= t < 25.0) else 0.0
            sp[f'px4_{i}'].append((B + t, 0.0, 0.0, ys))
    sp = {k: np.array(v) for k, v in sp.items()}
    params = dict(swarm_config.DEFAULTS)
    params.update({f'FROZEN_{k}': v for k, v in swarm_config.FROZEN.items()})
    params.update({'num_drones': n, 'formation_d': 5.0, 'formation_min_spacing': 6.0,
                   'patrol_mode': 'virtual_structure', 'omega_max_deg': 30.0,
                   'takeoff_alt': 10.0, 'takeoff_alt_tol': 0.5})
    return M.compute(tracks, '\n'.join(log), params, n, t_up=B, setpoints=sp)


def test_synthetic():
    print('synthetic trial')
    m = synthetic_trial()
    assert 'error' not in m, m
    md = m['modes']
    check('modes: engagements', md['engagements'], 1)
    check('modes: logged cause is risk_trail', float(md['list'][0]['cause'] == ['risk_trail']), 1.0)
    check('modes: cause not inferred', float(md['list'][0]['cause_inferred']), 0.0)
    check('modes: exit risk_trail value', md['list'][0]['exit']['risk_trail'], 0.9)
    check('modes: dwell', md['list'][0]['dur_s'], 10.0, 1e-6)
    en = m['encirclement']
    check('enc: attacker gap = 90', en['gap_att_deg']['mean'], 90.0, 1e-6)
    check('enc: enclosed every tick', en['enclosed_frac'], 1.0)
    check('enc: centroid offset 0', en['centroid_offset']['mean'], 0.0, 1e-6)
    check('enc: escape 0', en['escape']['max'], 0.0, 1e-6)
    check('enc: crossing at engagement start', en['crossing']['t_s'], 20.0, 0.11)
    fm = m['formation']
    check('formation: ring error 0', fm['form_err_m']['max'], 0.0, 1e-6)
    # 0.01 not 1e-6: at epoch-scale timestamps one grid tick lands a hair
    # before the synthetic TELEPORT back onto the route and interpolates
    # ~0.002 m of the scattered positions in. Real tracks are continuous.
    check('formation: on route', fm['route_cross_m']['max'], 0.0, 0.01)
    rc = m['recovery']
    check('recovery: v_ref measured 2 m/s', rc['v_ref'], 2.0, 0.01)
    r0 = rc['list'][0]
    check('recovery: not censored', float(r0['censored']), 0.0)
    check('recovery: time to recover 3 s', r0['time_to_recover_s'], 3.0, 0.11)
    check('recovery: progress lost 32 m', r0['progress_lost_m'], 32.0, 0.3)
    check('recovery: time lost 16 s', r0['time_lost_s'], 16.0, 0.15)
    rs = m['resource']
    check('resource: engaged 10 s', rs['engaged_s'], 10.0, 0.11)
    check('resource: 4 attackers', rs['attackers_mean'], 4.0)
    y = m['yaw']
    check('yaw: saturated whenever cued', y['sat_frac'], 1.0)
    check('yaw: cue share (30 of 4 x 430 airborne ticks)', y['cue_frac'], 30 / (4 * 430), 0.0005)
    check('yaw: cued below hold altitude 1 s', y['climb_cues'], 10)
    check('yaw: no derailment (commands met)', y['derail_excess'], 0.0, 1e-6)


def test_cost():
    """cost.py invariants on the synthetic trial and variants of it."""
    import copy
    import cost as C
    print('cost')
    W = C.load_weights()
    m = synthetic_trial()
    base = {'status': 'OK', 'n': 4, 'events': {'kill': None},
            'avoidance': {'time_frac': 0.05, 'effort_mean': 0.005}, 'metrics': m}
    s_enc = C.score(base, W)

    # the same trial but a pure tail chase: centroid offset ~1, never enclosed
    chase = copy.deepcopy(base)
    e = chase['metrics']['encirclement']
    e['centroid_offset'] = {'mean': 0.99, 'p95': 1.0, 'max': 1.0}
    e['enclosed_frac'] = 0.0
    e['crossing']['centroid_offset'] = 0.98
    s_chase = C.score(chase, W)
    check('encircling beats tail-chasing', float(s_enc['cost'] < s_chase['cost']), 1.0)

    # never engaged although the enemy came into sensor range
    idle = copy.deepcopy(base)
    idle['metrics']['encirclement'].update({'ticks': 0, 'centroid_offset': None,
                                            'enclosed_frac': None, 'crossing': None,
                                            'opportunity': True})
    s_idle = C.score(idle, W)
    check('doing nothing costs more than a failed engagement',
          float(s_idle['cost'] > s_chase['cost']), 1.0)
    check('doing nothing: worst resource score', s_idle['groups']['resource'], 1.0)

    # never in range at all: capability not scored, not punished
    idle['metrics']['encirclement']['opportunity'] = False
    check('no opportunity: capability unscored', C.score(idle, W)['groups']['capability'], None)

    fail = dict(base, status='FLIGHT_FAIL')
    check('hard fail outranks any soft cost', float(C.score(fail, W)['cost'] > 1.0), 1.0)
    check('invalid sim is not scored', C.score(dict(base, status='INVALID_SIM'), W)['cost'], None)
    killed = copy.deepcopy(base)
    killed['events'] = {'kill': 30.0, 'engage_to_kill_s': 12.0}
    check('a kill lowers the cost', float(C.score(killed, W)['cost'] < s_enc['cost']), 1.0)


if __name__ == '__main__':
    test_helpers()
    test_synthetic()
    test_cost()
    print('\nALL OK' if not FAILS else f'\n{len(FAILS)} FAILED: {FAILS}')
    sys.exit(1 if FAILS else 0)
