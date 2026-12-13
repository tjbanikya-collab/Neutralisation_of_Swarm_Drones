"""
One trial directory -> one machine-readable result (trial_result.json).

Added 2026-09-21 with the campaign runner. Reads only what run_trial.sh
already writes (PX4 logs, node logs, telemetry.csv, gz_stats.txt,
spawn_check.txt, the resolved config) -- nothing new is asked of the
flight code. Phase 3 metrics (metrics.py) are attached under "metrics"; it answers:

  * was this a VALID simulation?   (sensor starvation, RTF, spawn geometry)
  * did the SWARM fly healthily?   (attitude failures, failsafes, overruns,
                                    crashes, vehicles that never flew)
  * what HAPPENED?                 (airborne / first engagement / kill times,
                                    engagement geometry, and whether the kill
                                    is real by ground-truth-aligned distance)

Status, which decides what the campaign runner does next:

  OK           valid simulation, healthy flight                 -> use it
  FLIGHT_FAIL  valid simulation, but the swarm failed           -> a REAL
               result (hard-fail penalty), never retried
  INVALID_SIM  the simulator itself misbehaved (IMU starvation,
               RTF sag, spawn mismatch)                          -> retry
  INCOMPLETE   the trial never reached flight                    -> retry

    python3 optimizer/trial_summary.py runs/<trial>      # prints + writes JSON
"""

import csv
import json
import math
import os
import re
import sys

TS = re.compile(r'\[(\d{9,}\.\d+)\]')
RTF_MIN_VALID = 0.95   # below this the physics fell behind wall time
# x500 collision body: a 0.354 m square box (model.sdf base_link_collision_0),
# so two airframes are in contact between ~0.35 m (face to face) and 0.5 m
# (corner to corner) centre-to-centre. Ground truth under this = collision.
# Measured case (runs/gt_test): px4_1/px4_4 closed at ~7 m/s to 0.30 m,
# rebounded apart at 12 m/s, both lost altitude -- and PX4 reported
# nothing, because neither exceeded the 60 deg attitude-failure limit.
# Flight-health checks alone cannot see most mid-air collisions.
CONTACT_M = 0.5
# Drone-enemy contact at a kill (2026-09-28). Looser than CONTACT_M: ground
# truth is sampled at 10 Hz and closing speeds reach ~10 m/s, so the sampled
# minimum overstates the true one by up to ~0.5 m (rework_check n5_b135:
# sampled 0.505 m, enemy fell 10 m -> ground within 2 s). Only used to excuse
# an attitude failure / failsafe that DID happen, never to declare contact.
INTERCEPT_M = 1.0
# rclpy's ways to die when teardown's SIGTERM lands mid-spin -- all the
# same clean shutdown, discovered one at a time (the last two by the first
# calibration campaign). These are ONLY excused when the node was alive
# until teardown: a node that died mid-trial is caught structurally by
# run_trial.sh's NODE_DIED_EARLY marker, whatever its traceback says.
SHUTDOWN_RACE = re.compile(r'ExternalShutdownException|context is not valid|'
                           r'rcl_shutdown already called|context is invalid')


def swarm_config_frozen_vmax():
    import swarm_config
    return float(swarm_config.FROZEN['v_max'])


def _read(path):
    try:
        with open(path, errors='replace') as fh:
            return fh.read()
    except OSError:
        return ''


def _ts_of(text, pattern, last=False):
    hits = [float(TS.search(l).group(1)) for l in text.splitlines()
            if re.search(pattern, l) and TS.search(l)]
    if not hits:
        return None
    return hits[-1] if last else hits[0]


def _load_config(run):
    """spawn table + N + enemy spawn, from the same generator the nodes used."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    import swarm_config
    cfg_path = os.path.join(run, 'swarm_config.yaml')
    cfg = swarm_config.load(cfg_path if os.path.exists(cfg_path) else None)
    return cfg


def summarize(run):
    run = os.path.abspath(run)
    res = {'run_dir': run, 'status': None, 'reasons': [], 'warnings': []}
    swarm_log = _read(os.path.join(run, 'swarm_node.log'))
    enemy_log = _read(os.path.join(run, 'enemy_node.log'))
    rec_log = _read(os.path.join(run, 'recorder.log'))

    try:
        cfg = _load_config(run)
    except Exception as exc:
        res['status'] = 'INCOMPLETE'
        res['reasons'].append(f'config unreadable: {exc}')
        return res
    n = cfg.num_drones
    enemy = f'px4_{n}'
    res['n'] = n
    res['enemy_spawn'] = list(cfg.enemy_spawn)
    seed = re.search(r'enemy_seed:\s*(\S+)', _read(os.path.join(run, 'config_resolved.txt')))
    res['seed'] = int(seed.group(1)) if seed else None
    res['diagnostic_only'] = os.path.exists(os.path.join(run, 'DIAGNOSTIC_ONLY'))

    t_up = _ts_of(swarm_log, r'Swarm node up')
    if t_up is None or not os.path.exists(os.path.join(run, 'telemetry.csv')):
        res['status'] = 'INCOMPLETE'
        res['reasons'].append('swarm node never came up or no telemetry recorded')
        return res

    # ── vehicle health, from PX4's own logs ────────────────────────────────
    veh = {}
    for i in range(n + 1):
        t = _read(os.path.join(run, f'px4_{i}.log'))
        veh[f'px4_{i}'] = {
            'armed': 'Armed by' in t,
            'takeoff': 'Takeoff detected' in t,
            'attitude_failures': t.count('Attitude failure'),
            'failsafes': len(re.findall(r'(?i)failsafe activated', t)),
            'accel_timeouts': t.count('Accel #0 fail'),
        }
    res['vehicles'] = veh
    swarm_ids = [f'px4_{i}' for i in range(n)]

    # ── simulator validity ─────────────────────────────────────────────────
    rtfs = [float(x) for x in re.findall(r'real_time_factor: ([\d.]+)',
                                         _read(os.path.join(run, 'gz_stats.txt')))]
    res['rtf_min'] = min(rtfs) if rtfs else None
    spawn_txt = _read(os.path.join(run, 'spawn_check.txt'))
    res['spawn_check_ok'] = 'spawn check ok' in spawn_txt
    accel = sum(v['accel_timeouts'] for v in veh.values())
    invalid = []
    if accel:
        invalid.append(f'{accel} accel timeouts (PX4 starved of IMU data)')
    if res['rtf_min'] is not None and res['rtf_min'] < RTF_MIN_VALID:
        invalid.append(f'gz RTF fell to {res["rtf_min"]:.3f}')
    if not res['spawn_check_ok'] and not res['diagnostic_only']:
        invalid.append('spawn check did not pass')

    # ── swarm-node timing & errors ─────────────────────────────────────────
    timing = [l for l in swarm_log.splitlines() if '[TIMING]' in l]
    if timing:
        m = re.search(r'mean=([\d.]+) p95=([\d.]+) max=([\d.]+)', timing[-1])
        if m:
            res['loop_ms'] = {'mean': float(m.group(1)), 'p95': float(m.group(2)),
                              'max': float(m.group(3))}
    # Closing-speed guard activity (only present in builds that have the
    # proposed F-17 guard): pair-ticks in which it removed a closing
    # component. Part of the avoidance burden.
    gh = re.findall(r'guard_hits=(\d+)', swarm_log)
    if gh:
        res['guard_hits'] = int(gh[-1])
    overrun_ts = [float(TS.search(l).group(1)) for l in swarm_log.splitlines()
                  if 'CONTROL LOOP OVERRUN' in l and TS.search(l)]
    # Each traceback is judged by its FINAL exception line, not counted
    # and offset. rclpy has (at least) three ways to die when teardown's
    # SIGTERM lands, depending on where in spin() it arrives -- all the
    # same clean shutdown, none a node failure. The third was found by the
    # first calibration campaign (ring60_b270, 2026-09-21), where a blind
    # count had marked a genuine kill FLIGHT_FAIL.
    errs = []
    for text in (swarm_log, enemy_log):
        lines = text.splitlines()
        for i, l in enumerate(lines):
            if not l.startswith('Traceback'):
                continue
            final = next((x for x in lines[i + 1:] if x and not x[0].isspace()), '')
            if not SHUTDOWN_RACE.search(final):
                errs.append(final.strip()[:200])
    died = _read(os.path.join(run, 'NODE_DIED_EARLY')).strip()
    if died:
        errs.insert(0, f'node died mid-trial: {died}')
    res['node_errors'] = len(errs)
    res['node_error_lines'] = errs

    # ── events (seconds after the swarm node came up) ──────────────────────
    def rel(t):
        return None if t is None else round(t - t_up, 2)
    airborne = [float(TS.search(l).group(1)) for l in swarm_log.splitlines()
                if 'airborne at' in l and TS.search(l)]
    t_air = max(airborne) if len(airborne) >= n else None
    t_eng = _ts_of(swarm_log, r'Engaging enemy')
    t_kill = _ts_of(swarm_log, r'ENEMY NEUTRALIZED')
    t_enemy_air = _ts_of(enemy_log, r'airborne at')
    res['events'] = {
        'swarm_airborne': rel(t_air),
        'enemy_airborne': rel(t_enemy_air),
        'first_engage': rel(t_eng),
        'kill': rel(t_kill),
        'engage_to_kill_s': None if (t_eng is None or t_kill is None) else round(t_kill - t_eng, 2),
        'engagements': swarm_log.count('Engaging enemy'),
        'disengagements': swarm_log.count('Disengaged'),
        'wp_advances': swarm_log.count('WP advanced'),
    }
    if t_eng is not None and t_air is not None and t_eng < t_air:
        res['warnings'].append(
            'engagement began BEFORE the swarm was airborne -- detection/confirm/'
            'cueing were not exercised in flight (enemy spawned inside rho_engage?)')
    res['overruns'] = {
        'total': len(overrun_ts),
        'after_airborne': sum(1 for t in overrun_ts if t_air is not None and t >= t_air),
    }

    # ── world-frame samples, keyed by WALL time ────────────────────────────
    # Gazebo GROUND TRUTH when the trial recorded it (groundtruth.csv), else
    # the estimators' positions shifted by the spawn table. Measured on
    # runs/gt_test: estimate-derived pairwise separations are usually good
    # (median error 5 cm) but can be off by up to 1.8 m (p95 0.55 m) in
    # fast manoeuvres -- the estimate lags truth ~0.15 s at 10 m/s. That
    # is fine for engagement range/bearing, useless for "was 0.7 m a near
    # miss?" -- so decimetre-scale verdicts are only asserted on truth.
    t_rec = _ts_of(rec_log, r'recording')
    spawn = cfg.spawn_enu
    samples = {}
    gt_path = os.path.join(run, 'groundtruth.csv')
    if os.path.exists(gt_path) and os.path.getsize(gt_path) > 200:
        res['world_source'] = 'groundtruth'
        prev = {}
        with open(gt_path) as fh:
            for r in csv.DictReader(fh):
                v = 'px4_' + r['model'].split('_')[1]
                if v not in spawn:
                    continue
                tw = float(r['wall'])
                E, N, U = float(r['x_east']), float(r['y_north']), float(r['z_up'])
                vE = vN = 0.0
                if v in prev and tw > prev[v][0]:
                    dt = tw - prev[v][0]
                    vE, vN = (E - prev[v][1]) / dt, (N - prev[v][2]) / dt
                prev[v] = (tw, E, N)
                samples.setdefault(round(tw, 1), {})[v] = (E, N, U, vE, vN)
    elif t_rec is not None:
        res['world_source'] = 'estimate'
        with open(os.path.join(run, 'telemetry.csv')) as fh:
            for r in csv.DictReader(fh):
                if r['xy_valid'] != '1':
                    continue
                try:
                    x, y, z = float(r['x']), float(r['y']), float(r['z'])
                    vx, vy = float(r['vx']), float(r['vy'])
                except ValueError:
                    continue
                se, sn = spawn[r['vehicle']]
                # local NED (x=N, y=E) + spawn (E, N) -> world ENU
                samples.setdefault(round(t_rec + float(r['t']), 1), {})[r['vehicle']] = \
                    (se + y, sn + x, -z, vy, vx)
    truth = res.get('world_source') == 'groundtruth'
    # Ground truth must cover the whole trial (added 2026-09-22). In one of
    # 94 validation_v1 attempts (n6_b090_s2/a2) Gazebo data stopped reaching
    # BOTH harness samplers (ground truth, gz stats) 2.5 s after a collision,
    # while PX4 flew on for another 60 s: the kill at 74.6 s could not be
    # checked, and a collision after the gap would have been invisible.
    # So: truth ending > 5 s before the swarm node's last log line is a
    # recording failure -- INVALID_SIM if the trial would otherwise pass
    # (unverifiable), kept as FLIGHT_FAIL if a real failure was seen first.
    gt_truncated = False
    if truth and samples:
        last_node = _ts_of(swarm_log, r'\[swarm_node\]', last=True)
        gt_end = max(samples)
        if last_node is not None and gt_end < last_node - 5.0:
            gt_truncated = True
            res['groundtruth_end_s'] = round(gt_end - t_up, 1)
            res['warnings'].append(
                f'ground truth stopped at t={gt_end - t_up:.1f} s, swarm node ran to '
                f't={last_node - t_up:.1f} s -- metrics after that are missing')

    def world_at(t_wall, window=1.0):
        """Samples near a wall-clock event time, as {t_wall: {veh: state}}."""
        if t_wall is None:
            return {}
        return {t: d for t, d in samples.items() if abs(t - t_wall) <= window}

    def compass(de, dn):
        return round(math.degrees(math.atan2(de, dn)) % 360.0, 1)

    # Engagement geometry: where the enemy was, relative to the swarm, and
    # which way it was heading (aspect 0 = straight at the swarm, 180 = away).
    near = world_at(t_eng)
    snap = next((d for _, d in sorted(near.items()) if enemy in d
                 and all(s in d for s in swarm_ids)), None)
    if snap:
        cE = sum(snap[s][0] for s in swarm_ids) / n
        cN = sum(snap[s][1] for s in swarm_ids) / n
        eE, eN, _, evE, evN = snap[enemy]
        to_swarm = compass(cE - eE, cN - eN)
        heading = compass(evE, evN) if math.hypot(evE, evN) > 0.3 else None
        res['engage_geometry'] = {
            'range_m': round(math.hypot(eE - cE, eN - cN), 1),
            'bearing_from_swarm_deg': compass(eE - cE, eN - cN),
            'enemy_speed': round(math.hypot(evE, evN), 2),
            'enemy_heading_deg': heading,
            'aspect_deg': None if heading is None else
                round(abs((heading - to_swarm + 180.0) % 360.0 - 180.0), 1),
        }

    # Minimum swarm-drone separation in flight (added 2026-09-21 after the
    # first calibration round caught a real mid-air collision: px4_1 and
    # px4_4 closed to 0.43 m at 10 m/s as the swarm entered engagement,
    # and px4_1 flipped). Pairwise 3D, swarm drones only, after airborne.
    # x500 rotor-tip radius is ~0.5 m -> under ~1 m centre-to-centre is
    # contact. rho_safe (the avoidance radius) is the soft limit.
    sep = None
    if t_air is not None:
        for t, d in samples.items():
            if t < t_air:
                continue
            present = [s for s in swarm_ids if s in d]
            for i in range(len(present)):
                for j in range(i + 1, len(present)):
                    a, b = d[present[i]], d[present[j]]
                    dd = math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)
                    if sep is None or dd < sep[0]:
                        sep = (dd, t, present[i], present[j])
    # Role snapshots ([ROLES] lines, once a second while engaged) and role
    # churn: how often a drone's role or sub-role changes between
    # consecutive snapshots. Churn sends drones to different targets each
    # time -- the same crossing-paths mechanism as slot flip-flop (F-1, F-17).
    role_lines = []
    for l in swarm_log.splitlines():
        if '[ROLES]' in l and TS.search(l):
            snap = dict(re.findall(r'(px4_\d+)=([A-Z]+(?: \[\w+\])?)', l))
            role_lines.append((float(TS.search(l).group(1)), snap))
    if len(role_lines) >= 2:
        changes = sum(1 for (_, a), (_, b) in zip(role_lines, role_lines[1:])
                      for k in a if b.get(k) != a[k])
        span = role_lines[-1][0] - role_lines[0][0]
        res['role_churn'] = {'changes': changes, 'snapshots': len(role_lines),
                             'per_drone_per_min': round(changes / n / max(span, 1.0) * 60.0, 2)}

    # Every contact EPISODE, not just the closest pass (added for F-17
    # attribution): consecutive sub-CONTACT_M samples of one pair within
    # 2 s merge into one episode, tagged with the mission phase so patrol
    # collisions and engagement collisions can be told apart.
    if truth and t_air is not None:
        eps = {}
        for t in sorted(samples):
            if t < t_air:
                continue
            d = samples[t]
            present = [s for s in swarm_ids if s in d]
            for i in range(len(present)):
                for j in range(i + 1, len(present)):
                    a, b = d[present[i]], d[present[j]]
                    dd = math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)
                    if dd >= CONTACT_M:
                        continue
                    key = (present[i], present[j])
                    lst = eps.setdefault(key, [])
                    if lst and t - lst[-1]['t_last'] <= 2.0:
                        lst[-1]['t_last'] = t
                        lst[-1]['m'] = min(lst[-1]['m'], dd)
                    else:
                        lst.append({'t_first': t, 't_last': t, 'm': dd})
        contacts = []
        for (a, b), lst in eps.items():
            for e in lst:
                phase = 'engaged' if (t_eng is not None and e['t_first'] >= t_eng) else 'patrol'
                c = {'pair': [a, b], 't_s': round(e['t_first'] - t_up, 1),
                     'min_m': round(e['m'], 2), 'phase': phase}
                # roles at the moment of contact, from the latest [ROLES]
                # line (logged once a second while engaged)
                prior = [r for r in role_lines if r[0] <= e['t_first'] + 0.5]
                if phase == 'engaged' and prior and e['t_first'] - prior[-1][0] <= 2.0:
                    c['roles'] = [prior[-1][1].get(a, '?'), prior[-1][1].get(b, '?')]
                contacts.append(c)
        res['contacts'] = sorted(contacts, key=lambda c: c['t_s'])
    # Avoidance burden (added 2026-09-21 at the user's direction): how much
    # of the swarm's effort goes into avoiding ITSELF. As N grows this can
    # tip the swarm from neutralising to self-avoiding, so it is an axis
    # of the best-N trade-off, not just a safety check. Replays the swarm
    # node's own repulsion law on the recorded positions:
    #   v_rep_i = sum_j (rho_safe - d_ij) * rep_gain_drone * unit(p_i - p_j)
    #   over neighbours with d_ij < rho_safe (2D, as the node computes it)
    # reported per drone-sample after takeoff:
    #   time_frac   -- share of drone-time with >= 1 neighbour inside rho_safe
    #   effort_mean -- mean |v_rep| / v_max (0 = none, 1 = a full v_max of push)
    #   effort_p95  -- the same, 95th percentile
    if t_air is not None:
        vmax = swarm_config_frozen_vmax()
        inside = total = 0
        eff = []
        for t, d in samples.items():
            if t < t_air:
                continue
            present = [s for s in swarm_ids if s in d]
            for a in present:
                vx = vy = 0.0
                hit = False
                for b in present:
                    if a == b:
                        continue
                    dx, dy = d[a][0] - d[b][0], d[a][1] - d[b][1]
                    dm = math.hypot(dx, dy)
                    if 0.0 < dm < cfg.rho_safe:
                        hit = True
                        k = (cfg.rho_safe - dm) * cfg.rep_gain_drone / dm
                        vx += dx * k
                        vy += dy * k
                total += 1
                inside += hit
                eff.append(min(math.hypot(vx, vy), vmax) / vmax)
        if total:
            eff.sort()
            res['avoidance'] = {'time_frac': round(inside / total, 4),
                                'effort_mean': round(sum(eff) / len(eff), 4),
                                'effort_p95': round(eff[int(0.95 * (len(eff) - 1))], 4),
                                'source': res['world_source']}
    if sep:
        res['min_separation'] = {'m': round(sep[0], 2), 'pair': [sep[2], sep[3]],
                                 't_s': round(sep[1] - t_up, 1),
                                 'rho_safe': cfg.rho_safe, 'source': res['world_source']}
        if sep[0] < 1.0 and not truth:
            res['warnings'].append(
                f'estimate says {sep[2]}-{sep[3]} {sep[0]:.2f} m apart -- NOT verifiable '
                f'without ground truth (estimate error reaches ~1.8 m)')
        elif sep[0] < CONTACT_M:
            res['collision'] = True   # classified FLIGHT_FAIL below
        elif sep[0] < 1.0:
            res['warnings'].append(
                f'near miss (ground truth): {sep[2]}-{sep[3]} {sep[0]:.2f} m apart at '
                f't={res["min_separation"]["t_s"]} s')
        elif sep[0] < cfg.rho_safe:
            res['warnings'].append(
                f'inside rho_safe: {sep[2]}-{sep[3]} {sep[0]:.2f} m (rho_safe {cfg.rho_safe} m)')

    # Kill check: is the closest real drone actually inside rho_kill?
    if t_kill is not None:
        best = None
        for _, d in world_at(t_kill).items():
            if enemy not in d:
                continue
            e = d[enemy]
            for s in swarm_ids:
                if s not in d:
                    continue
                p = d[s]
                d2 = math.hypot(p[0] - e[0], p[1] - e[1])
                d3 = math.sqrt(d2 * d2 + (p[2] - e[2]) ** 2)
                if best is None or d2 < best[1]:
                    best = (s, d2, d3)
        rho_kill = 2.5   # SPEC §2 frozen
        if best:
            # World positions come from the spawn table, which only equals
            # reality when the spawn gate passed. Without that (a pre-F-14
            # run, or --skip-spawn-check) the distance is what the swarm
            # BELIEVED, not what happened -- exactly how F-14's phantom
            # kills looked genuine. So genuineness is only asserted on
            # verified geometry.
            verified = res['spawn_check_ok']
            res_src = res['world_source']
            res['kill_check'] = {'closest': best[0], 'dist_2d': round(best[1], 2),
                                 'dist_3d': round(best[2], 2),
                                 'geometry_verified': verified, 'source': res_src,
                                 'genuine': (best[1] <= rho_kill + 1.0) if verified else None}
            if not verified:
                res['warnings'].append('kill distance is as BELIEVED -- spawn geometry unverified')
            elif not res['kill_check']['genuine']:
                res['warnings'].append(
                    f'kill declared with closest real drone {best[1]:.1f} m away')

    # CHANGE 2026-09-28 (approved by user, option a): contact with the enemy
    # AT a verified kill is an intercept, not a flight failure. Seen in the
    # first N=5 search batch (b090: px4_1 killed at 0.32 m, struck the
    # enemy, tilted > 70 deg and fell; PX4 then reports "Attitude failure")
    # and in rework_check (enemy attitude failure after a 0.44 m kill).
    # Scored as FLIGHT_FAIL (1.5) these were worse than no kill at all, so
    # the search would learn to avoid close kills. Now: a swarm drone within
    # INTERCEPT_M (3-D, ground truth) of the enemy between 2 s before and 3 s
    # after a genuine kill is recorded in res['intercept_contact']; its own
    # attitude failure / failsafe and the enemy's attitude failure are then
    # not flight failures. cost.py charges the lost drone as a resource term
    # instead. Needs ground truth; swarm-swarm contacts are unaffected.
    hit = {}
    kc = res.get('kill_check') or {}
    if truth and t_kill is not None and kc.get('genuine'):
        for t, d in samples.items():
            if not (t_kill - 2.0 <= t <= t_kill + 3.0) or enemy not in d:
                continue
            e = d[enemy]
            for s in swarm_ids:
                if s in d:
                    dd = math.dist(d[s][:3], e[:3])
                    if dd < INTERCEPT_M and dd < hit.get(s, (9e9,))[0]:
                        hit[s] = (dd, t)
    if hit:
        res['intercept_contact'] = {s: {'m': round(v[0], 2), 't_s': round(v[1] - t_up, 1)}
                                    for s, v in sorted(hit.items())}

    # ── classification ─────────────────────────────────────────────────────
    fails = []
    for s in swarm_ids:
        v = veh[s]
        if not (v['armed'] and v['takeoff']):
            fails.append(f'{s} never flew')
        if s in hit and (v['attitude_failures'] or v['failsafes']):
            res['warnings'].append(f'{s} lost at intercept (enemy contact '
                                   f'{hit[s][0]:.2f} m): attitude failure / failsafe excused')
            res.setdefault('intercept_lost', []).append(s)
            continue
        if v['attitude_failures']:
            fails.append(f'{s} attitude failure x{v["attitude_failures"]}')
        if v['failsafes']:
            fails.append(f'{s} failsafe x{v["failsafes"]}')
    grounded = []
    if t_air is None:
        fails.append('swarm never fully airborne')
        # Name the vehicle(s) that never lifted, by ground truth if present.
        # Seen once (collisions_vs_n/n4_b270): armed, "Takeoff detected",
        # yet model and estimate both stayed at ~0 m for 90 s. Cause open
        # (F-18) -- simulator dropping motor commands vs an arm/mode race.
        if truth:
            for s in swarm_ids:
                zmax = max((d[s][2] for d in samples.values() if s in d), default=None)
                if zmax is not None and zmax < 1.0:
                    grounded.append(s)
                    fails.append(f'{s} never left the ground (ground truth max {zmax:.2f} m, '
                                 f'armed={veh[s]["armed"]})')
    if res['overruns']['after_airborne']:
        fails.append(f'{res["overruns"]["after_airborne"]} control-loop overruns in flight')
    if res['overruns']['total'] > res['overruns']['after_airborne']:
        res['warnings'].append(
            f'{res["overruns"]["total"] - res["overruns"]["after_airborne"]} overrun(s) before airborne')
    if res['node_errors']:
        fails.append(f'{res["node_errors"]} node exception(s)')
    if res.get('collision'):
        ms = res['min_separation']
        fails.append(f'mid-air collision (ground truth): {ms["pair"][0]}-{ms["pair"][1]} '
                     f'{ms["m"]:.2f} m at t={ms["t_s"]} s')
    ev = veh[enemy]
    if ev['attitude_failures'] and hit:
        res['warnings'].append('enemy attitude failure after intercept contact: excused')
    elif ev['attitude_failures']:
        fails.append(f'enemy attitude failure x{ev["attitude_failures"]}')

    # CHANGE 2026-09-28 (approved by user): F-18 is a start-up fault, not a
    # result. A drone that armed but never left the ground (ground truth
    # < 1 m all trial) fails before any searched parameter acts -- takeoff
    # is not tuned -- yet cost a candidate the 1.5 hard-fail penalty (first
    # N=5 search batch, b135). If that is the ONLY failure, the trial is
    # INVALID_SIM and the campaign retries it. Any other failure (collision,
    # exception, ...) keeps it FLIGHT_FAIL.
    if grounded and all(veh[s]['armed'] for s in grounded):
        startup = {'swarm never fully airborne'} | {f'{s} never flew' for s in grounded}
        other = [f for f in fails if f not in startup and 'never left the ground' not in f]
        if not other:
            res['f18_grounded'] = grounded
            invalid.append(f'F-18: {", ".join(grounded)} armed but never left the ground '
                           f'(start-up fault, not parameter-dependent)')
    # The enemy's failsafe is DESIGNED behaviour after a kill (it stops
    # streaming setpoints -> offboard loss -> RTL). Only one without a
    # kill counts against the trial.
    if ev['failsafes'] and t_kill is None:
        fails.append('enemy failsafe without a kill')

    # Phase 3 metrics (added 2026-09-22, metrics.py). Isolated: a metrics
    # bug must never change a trial's verdict, so it is caught and recorded
    # instead of propagating.
    try:
        import metrics
        res['metrics'] = metrics.compute_run(run, n, t_up)
    except Exception as exc:          # noqa: BLE001
        import traceback
        res['metrics'] = None
        res['metrics_error'] = ''.join(traceback.format_exception_only(type(exc), exc)).strip()
        res['warnings'].append(f'metrics failed: {res["metrics_error"][:160]}')

    if res['diagnostic_only']:
        res['warnings'].append('diagnostic run (--skip-spawn-check): world-frame results unverified')
    if gt_truncated and not fails:
        invalid.append('ground truth truncated (unverifiable -- see groundtruth_end_s)')
    if invalid:
        res['status'] = 'INVALID_SIM'
        res['reasons'] = invalid + fails
    elif fails:
        res['status'] = 'FLIGHT_FAIL'
        res['reasons'] = fails
    else:
        res['status'] = 'OK'
    return res


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    res = summarize(sys.argv[1])
    out = os.path.join(res['run_dir'], 'trial_result.json')
    if os.path.isdir(res['run_dir']):
        with open(out, 'w') as fh:
            json.dump(res, fh, indent=2)
    ev = res.get('events', {})
    print(f"{res['status']:12s} kill={ev.get('kill')}s engage={ev.get('first_engage')}s "
          f"geom={res.get('engage_geometry')} kill_check={res.get('kill_check')}")
    for r in res['reasons']:
        print(f'  - {r}')
    for w in res['warnings']:
        print(f'  ~ {w}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
