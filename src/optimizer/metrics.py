"""
Phase 3 metrics (SPEC §5): dense, geometry-based measures of one finished
trial, computed OFFLINE from what the trial recorded -- so re-weighting or
redefining a metric never costs a re-simulation.

Added 2026-09-22. Called by trial_summary.py (result under "metrics" in
trial_result.json); cost.py turns these into the optimizer's scalar cost
and the Pareto objective vector.

Sources, per trial directory:
  groundtruth.csv   Gazebo true poses (preferred; else telemetry.csv, the
                    PX4 estimates shifted by the spawn table)
  swarm_node.log    mode switches (+ cause, since the 2026-09-22 log-line
                    change), [ROLES] snapshots (1 Hz while engaged),
                    waypoint advances, airborne times, kill
  setpoints.csv     what the swarm node actually sent each PX4 (velocity +
                    yawspeed), recorded passively by record_trial.py since
                    2026-09-22 -- needed for the yaw metrics only
  config_full.json  every parameter the trial ran with (since 2026-09-22;
                    older trials fall back to today's defaults, flagged)

Everything is resampled onto one uniform 10 Hz grid (the control rate).
Metric families -- each block's docstring says exactly what it measures:

  modes          mode-switch count, dwell, flaps, and CAUSE of each exit
  encirclement   attacker bearing gaps around the enemy, enclosure, and the
                 enemy's own escape speed -- incl. at the 15 m line
  formation      patrol ring shape error, route cross-track error
  transition     smoothness + avoidance activation entering an engagement
  recovery       time and patrol progress lost after each engagement
  resource       engaged time, attackers committed, distance flown engaged
  spacing        per-tick minimum separation distribution
  yaw            cue saturation, climb/motion gates, derailment while yawing

    python3 optimizer/metrics.py runs/<trial>      # print metrics only
"""

import csv
import json
import math
import os
import re
import sys

import numpy as np
from scipy.optimize import linear_sum_assignment

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import swarm_config                                             # noqa: E402
from patrol_behaviour import SWARM_CHECKPOINTS                  # noqa: E402

DT = 0.1                 # grid step = the frozen control period
GAP_MAX_S = 0.5          # a grid tick farther than this from any real sample is NaN
# The enemy's flee law (code_enemy_go2.py, FLEE mode):
#   v = saturate(1.5 * (p_enemy - swarm_centroid) + boundary, v_max)
# over ALL swarm drones. Frozen behaviour -- mirrored here, never changed.
ENEMY_FLEE_GAIN = 1.5
FLAP_S = 5.0             # an engagement shorter than this that ends in an abort is a flap
REENGAGE_S = 5.0         # ...as is a re-engagement this soon after an abort
TRANSITION_S = 10.0      # window after "Engaging" judged as the transition (SPEC §3.5)
REC_HOLD_S = 2.0         # recovered = back in formation AND on route, held this long
REC_ROUTE_TOL_M = 3.0    # centroid cross-track tolerance for "on route"
REC_FORM_TOL_M = 1.0     # formation tolerance floor (m) ...
REC_FORM_TOL_FRAC = 0.2  # ... or this fraction of the ring radius, whichever is larger
ON_TARGET_DEG = 15.0     # camera 'on target' when within this of the enemy bearing (no FOV
                         # parameter exists in the code; 15 = half a narrow 30 deg FOV)

TS = re.compile(r'\[(\d{9,}\.\d+)\]')
ROLE_RE = re.compile(r'(px4_\d+)=([A-Z]+(?: \[\w+\])?)')
KV_RE = re.compile(r'(risk_trail|futility)=([-\d.]+)')


# ═══════════════════════════════════════════════════════════════════════════
# Inputs
# ═══════════════════════════════════════════════════════════════════════════

def load_params(run):
    """Every parameter the trial ran with, and where that came from."""
    full = os.path.join(run, 'config_full.json')
    if os.path.exists(full):
        with open(full) as fh:
            return json.load(fh), 'config_full.json'
    ypath = os.path.join(run, 'swarm_config.yaml')
    cfg = swarm_config.load(ypath if os.path.exists(ypath) else None)
    # Trials before 2026-09-22 stored only their overrides; the rest is
    # filled from TODAY's defaults, which may not be what that code ran.
    return cfg.as_dict(), 'defaults-at-summary-time'


def load_tracks(run, spawn=None, t_rec=None):
    """{vehicle: array (k, 4) of [wall, E, N, U]} and its source."""
    gt = os.path.join(run, 'groundtruth.csv')
    raw = {}
    if os.path.exists(gt) and os.path.getsize(gt) > 200:
        with open(gt) as fh:
            for r in csv.DictReader(fh):
                v = 'px4_' + r['model'].split('_')[1]
                raw.setdefault(v, []).append((float(r['wall']), float(r['x_east']),
                                              float(r['y_north']), float(r['z_up'])))
        src = 'groundtruth'
    elif spawn is not None and t_rec is not None and \
            os.path.exists(os.path.join(run, 'telemetry.csv')):
        with open(os.path.join(run, 'telemetry.csv')) as fh:
            for r in csv.DictReader(fh):
                if r['xy_valid'] != '1' or r['vehicle'] not in spawn:
                    continue
                try:
                    x, y, z = float(r['x']), float(r['y']), float(r['z'])
                except ValueError:
                    continue
                se, sn = spawn[r['vehicle']][:2]
                raw.setdefault(r['vehicle'], []).append((t_rec + float(r['t']), se + y, sn + x, -z))
        src = 'estimate'
    else:
        return {}, None
    return {v: np.array(sorted(rows)) for v, rows in raw.items()}, src


def load_setpoints(run):
    """{vehicle: array (k, 4) of [wall, vE, vN, yawspeed]} or None."""
    path = os.path.join(run, 'setpoints.csv')
    if not os.path.exists(path) or os.path.getsize(path) < 100:
        return None
    raw = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            try:
                # recorded in PX4 NED: vx = North, vy = East
                raw.setdefault(r['vehicle'], []).append(
                    (float(r['wall']), float(r['vy']), float(r['vx']), float(r['yawspeed'])))
            except (ValueError, KeyError):
                continue
    return {v: np.array(sorted(rows)) for v, rows in raw.items()}


def load_headings(run, t_rec):
    """{vehicle: array (k, 2) of [wall, unwrapped yaw_enu]} from telemetry.csv
    (valid headings only), or None."""
    path = os.path.join(run, 'telemetry.csv')
    if t_rec is None or not os.path.exists(path):
        return None
    raw = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            if r.get('heading_ok') != '1':
                continue
            try:
                raw.setdefault(r['vehicle'], []).append((t_rec + float(r['t']), float(r['yaw_enu'])))
            except ValueError:
                continue
    out = {}
    for v, rows in raw.items():
        a = np.array(sorted(rows))
        a[:, 1] = np.unwrap(a[:, 1])
        out[v] = a
    return out


def parse_log(text):
    """Timestamped events from the swarm node log."""
    ev = {'engage': [], 'disengage': [], 'kill': None, 'wp': [], 'wp0': None,
          'roles': [], 'airborne': {}}
    for line in text.splitlines():
        m = TS.search(line)
        if not m:
            continue
        t = float(m.group(1))
        if 'Engaging enemy' in line:
            ev['engage'].append((t, {k: float(v) for k, v in KV_RE.findall(line)}))
        elif 'Disengaged' in line:
            cm = re.search(r'cause=([\w,]*)', line)
            causes = [c for c in cm.group(1).split(',') if c] if cm else None
            ev['disengage'].append((t, causes, {k: float(v) for k, v in KV_RE.findall(line)}))
        elif 'ENEMY NEUTRALIZED' in line and ev['kill'] is None:
            ev['kill'] = t
        elif 'WP advanced to' in line:
            ev['wp'].append((t, int(re.search(r'WP advanced to (\d+)', line).group(1))))
        elif 'starting at WP' in line:
            ev['wp0'] = (t, int(re.search(r'starting at WP (\d+)', line).group(1)))
        elif '[ROLES]' in line:
            ev['roles'].append((t, dict(ROLE_RE.findall(line))))
        elif 'airborne at' in line:
            d = re.search(r'(px4_\d+) airborne', line)
            if d:
                ev['airborne'].setdefault(d.group(1), t)
    return ev


def engagement_intervals(ev, t_end):
    """[(t_start, t_stop, end_kind, entry_fields, causes, exit_fields)] in time order."""
    marks = [(t, 'engage', f, None) for t, f in ev['engage']]
    marks += [(t, 'disengage', f, c) for t, c, f in ev['disengage']]
    if ev['kill'] is not None:
        marks.append((ev['kill'], 'kill', {}, None))
    marks.sort(key=lambda m: m[0])
    out, cur = [], None
    for t, kind, fields, causes in marks:
        if kind == 'engage' and cur is None:
            cur = (t, fields)
        elif kind in ('disengage', 'kill') and cur is not None:
            out.append((cur[0], t, kind, cur[1], causes, fields))
            cur = None
    if cur is not None:
        out.append((cur[0], t_end, 'trial_end', cur[1], None, {}))
    return out


# ═══════════════════════════════════════════════════════════════════════════
# Resampling
# ═══════════════════════════════════════════════════════════════════════════

def _interp(track, T):
    """Linear interpolation onto T; NaN where no real sample is within GAP_MAX_S."""
    t = track[:, 0]
    out = np.full((len(T), track.shape[1] - 1), np.nan)
    if len(t) < 2:
        return out
    for c in range(1, track.shape[1]):
        out[:, c - 1] = np.interp(T, t, track[:, c], left=np.nan, right=np.nan)
    idx = np.clip(np.searchsorted(t, T), 1, len(t) - 1)
    near = np.minimum(np.abs(T - t[idx - 1]), np.abs(t[idx] - T))
    out[near > GAP_MAX_S] = np.nan
    return out


def _hold(track, T, max_age=0.35):
    """Zero-order hold (latest sample at or before each T), NaN if stale."""
    t = track[:, 0]
    idx = np.searchsorted(t, T, side='right') - 1
    out = np.full((len(T), track.shape[1] - 1), np.nan)
    ok = (idx >= 0)
    ok[ok] &= (T[ok] - t[idx[ok]]) <= max_age
    out[ok] = track[idx[ok], 1:]
    return out


# ═══════════════════════════════════════════════════════════════════════════
# Geometry helpers (unit-tested in test_metrics.py)
# ═══════════════════════════════════════════════════════════════════════════

def max_gap_deg(angles):
    """Largest angular gap (deg) between bearings. <2 bearings -> 360.
    Under 180 means the centre is strictly inside the points' convex hull:
    no straight-line escape that does not pass between two of them."""
    a = np.sort(np.mod(np.asarray(angles, dtype=float), 2.0 * np.pi))
    if len(a) < 2:
        return 360.0
    gaps = np.diff(np.concatenate([a, [a[0] + 2.0 * np.pi]]))
    return float(np.degrees(gaps.max()))


def escape_frac(p_enemy, swarm_xy, enemy_vmax):
    """The enemy's own flee speed, as a fraction of its v_max, if it were
    fleeing now: min(1.5 * |p_e - centroid(all swarm)|, v_max) / v_max.
    Speeds are equal and frozen, so this is THE cornering quantity: only a
    swarm whose centroid sits on the enemy takes its escape speed away."""
    c = np.nanmean(swarm_xy, axis=0)
    return float(min(ENEMY_FLEE_GAIN * np.linalg.norm(p_enemy - c), enemy_vmax) / enemy_vmax)


def centroid_offset(p_enemy, swarm_xy):
    """|p_e - centroid| / mean_i |p_e - p_i|, in [0, 1] (triangle
    inequality). The direction of the enemy's flee vector is set by the
    centroid; this says how decisively. Scale-free, so unlike escape_frac
    it still ranks geometries while the swarm is far away."""
    d = np.linalg.norm(swarm_xy - p_enemy, axis=1)
    if not np.all(np.isfinite(d)) or d.mean() < 1e-6:
        return float('nan')
    return float(np.linalg.norm(swarm_xy.mean(axis=0) - p_enemy) / d.mean())


def ring_offsets(n, R, phase=0.0):
    ang = phase + 2.0 * np.pi * np.arange(n) / n
    return np.stack([R * np.cos(ang), R * np.sin(ang)], axis=1)        # (n, 2)


def formation_error(xy, R, fixed_orientation=True, phase_steps=24):
    """Mean distance (m) of each drone from its best-matched slot on a
    regular ring of radius R centred on the drones' own centroid. World-
    fixed orientation for the virtual-structure patrol (its offsets are
    world-fixed); otherwise the best-fitting rotation."""
    n = xy.shape[0]
    c = xy.mean(axis=0)
    phases = [0.0] if fixed_orientation else \
        np.linspace(0.0, 2.0 * np.pi / n, phase_steps, endpoint=False)
    best = None
    for ph in phases:
        slots = c + ring_offsets(n, R, ph)
        cost = np.linalg.norm(xy[:, None, :] - slots[None, :, :], axis=2)
        r, s = linear_sum_assignment(cost)
        e = cost[r, s].mean()
        best = e if best is None else min(best, e)
    return float(best)


class Route:
    """The frozen patrol loop, with arc-length progress for recoverability."""

    def __init__(self, pts=SWARM_CHECKPOINTS):
        self.p = np.asarray(pts, dtype=float).T                      # (W, 2)
        self.W = len(self.p)
        seg = np.roll(self.p, -1, axis=0) - self.p
        self.len = np.linalg.norm(seg, axis=1)
        self.cum = np.concatenate([[0.0], np.cumsum(self.len)[:-1]])
        self.L = float(self.len.sum())

    def project(self, xy, k):
        """(cross-track distance, distance along segment k) for point xy."""
        a, b = self.p[k % self.W], self.p[(k + 1) % self.W]
        ab = b - a
        u = float(np.clip(np.dot(xy - a, ab) / max(np.dot(ab, ab), 1e-9), 0.0, 1.0))
        return float(np.linalg.norm(xy - (a + u * ab))), u * self.len[k % self.W]

    def progress(self, xy, advances):
        """Arc length travelled along the loop, given the total count of
        waypoint indices passed since WP 0 (initial index + advances), and
        the cross-track distance to the route. The swarm switches legs
        waypoint_advance_dist (10 m) BEFORE each waypoint and cuts the
        corner, so right after a switch its projection on the new leg
        clamps at the waypoint and reads ~9 m off-route while it is in fact
        on the corner. Cross-track is therefore to the nearer of the
        current and previous legs -- the polyline around the corner."""
        k = advances % self.W
        lap = advances // self.W
        cross, along = self.project(xy, k)
        cross = min(cross, self.project(xy, k - 1)[0])
        return lap * self.L + self.cum[k] + along, cross


def _stats(x):
    x = np.asarray([v for v in x if v is not None and np.isfinite(v)], dtype=float)
    if not len(x):
        return None
    return {'mean': round(float(x.mean()), 3), 'p95': round(float(np.percentile(x, 95)), 3),
            'max': round(float(x.max()), 3)}


def _r(x, nd=3):
    return None if x is None or not np.isfinite(x) else round(float(x), nd)


# ═══════════════════════════════════════════════════════════════════════════
# The metrics
# ═══════════════════════════════════════════════════════════════════════════

def compute(tracks, swarm_log, params, n, t_up=None, setpoints=None, headings=None):
    """All Phase 3 metrics for one trial. `tracks` as from load_tracks."""
    swarm = [f'px4_{i}' for i in range(n)]
    enemy = f'px4_{n}'
    if any(s not in tracks for s in swarm):
        return {'error': 'missing swarm tracks'}
    ev = parse_log(swarm_log)
    if len(ev['airborne']) < n:
        return {'error': 'swarm never fully airborne'}
    t_air = max(ev['airborne'].values())

    t0 = max(tracks[s][0, 0] for s in swarm)
    t1 = min(tracks[s][-1, 0] for s in swarm)
    T = np.arange(t0, t1, DT)
    if len(T) < 20:
        return {'error': 'too few samples'}
    S = np.stack([_interp(tracks[s], T) for s in swarm], axis=1)       # (t, n, 3)
    P, Z = S[:, :, :2], S[:, :, 2]
    E = _interp(tracks[enemy], T)[:, :2] if enemy in tracks else np.full((len(T), 2), np.nan)
    V = np.gradient(P, DT, axis=0)
    A = np.gradient(V, DT, axis=0)
    rel = (lambda t: None if t is None else round(t - t_up, 2)) if t_up else \
          (lambda t: None if t is None else round(t - T[0], 2))

    g = lambda k, d=None: params.get(k, d)
    vmax = float(g('FROZEN_v_max', 10.0))
    enemy_vmax = float(g('FROZEN_enemy_v_max', 10.0))
    rho_det_e = float(g('FROZEN_enemy_rho_det', 15.0))
    rho_safe = float(g('rho_safe', 3.0))
    R = swarm_config.formation_radius(n, float(g('formation_d', 5.0)),
                                      float(g('formation_min_spacing', 0.0)))
    fixed_orient = g('patrol_mode', 'slots') == 'virtual_structure'

    flight = T >= t_air
    iv = engagement_intervals(ev, T[-1] + DT)   # + DT: an open engagement owns the last tick too
    engaged = np.zeros(len(T), dtype=bool)
    eng_id = np.full(len(T), -1)
    for k, (a, b, *_rest) in enumerate(iv):
        m = (T >= a) & (T < b)
        engaged |= m
        eng_id[m] = k
    patrol = flight & ~engaged

    # per-tick attacker set, from the latest [ROLES] snapshot of the SAME
    # engagement (snapshots are 1 Hz; before the first one it is unknown)
    role_t = np.array([r[0] for r in ev['roles']]) if ev['roles'] else np.array([])
    attackers = [None] * len(T)
    role_counts = []
    for i in np.where(engaged)[0]:
        if not len(role_t):
            break
        j = np.searchsorted(role_t, T[i], side='right') - 1
        if j < 0 or role_t[j] < iv[eng_id[i]][0] - 0.2:
            continue
        snap = ev['roles'][j][1]
        attackers[i] = [int(k.split('_')[1]) for k, v in snap.items() if v.startswith('ATTACKER')]
        role_counts.append((len(attackers[i]),
                            sum(v == 'SUPPORT' for v in snap.values()),
                            sum(v == 'ANCHOR' for v in snap.values())))

    # pairwise separations every tick (3D) -- reused below
    D = np.linalg.norm(S[:, :, None, :] - S[:, None, :, :], axis=3)
    iu = np.triu_indices(n, 1)
    min_sep = np.nanmin(D[:, iu[0], iu[1]], axis=1) if n > 1 else np.full(len(T), np.nan)
    D2 = np.linalg.norm(P[:, :, None, :] - P[:, None, :, :], axis=3)
    np.einsum('tii->ti', D2)[:] = np.inf
    near_any = np.nanmin(D2, axis=2) < rho_safe                        # (t, n)

    # route progress & cross-track, every tick
    route = Route()
    wp0 = ev['wp0'][1] if ev['wp0'] else 0
    wp_t = np.array([t for t, _ in ev['wp']]) if ev['wp'] else np.array([])
    C = np.nanmean(P, axis=1)
    prog = np.full(len(T), np.nan)
    cross = np.full(len(T), np.nan)
    for i in range(len(T)):
        if not np.all(np.isfinite(C[i])):
            continue
        adv = wp0 + (int(np.searchsorted(wp_t, T[i], side='right')) if len(wp_t) else 0)
        prog[i], cross[i] = route.progress(C[i], adv)

    ferr = np.full(len(T), np.nan)
    for i in np.where(flight)[0]:
        if np.all(np.isfinite(P[i])):
            ferr[i] = formation_error(P[i], R, fixed_orient)

    out = {'grid': {'t0_s': rel(T[0]), 't1_s': rel(T[-1]), 'ticks': int(len(T)),
                    'flight_s': round(float(flight.sum() * DT), 1),
                    'engaged_s': round(float(engaged.sum() * DT), 1)}}

    # ── modes ──────────────────────────────────────────────────────────────
    # Each exit's cause comes from the log (since 2026-09-22). Older logs
    # carry none, so it is INFERRED from ground truth: every drone beyond
    # rho_disengage (minus 3 m of estimator slack) -> out_of_range, else one
    # of the swarm's internal tests (risk_trail / futility -- not separable
    # without the log). Kills are their own exit.
    rho_dis = float(g('rho_disengage', 100.0))
    engs, causes = [], {}
    for k, (a, b, kind, f_in, cz, f_out) in enumerate(iv):
        inferred = False
        if kind == 'kill':
            cz = ['kill']
        elif kind == 'disengage' and cz is None:
            inferred = True
            i = min(int(np.searchsorted(T, b)), len(T) - 1)
            dmin = np.nanmin(np.linalg.norm(P[i] - E[i], axis=1)) if np.all(np.isfinite(E[i])) else np.nan
            cz = ['out_of_range'] if np.isfinite(dmin) and dmin >= rho_dis - 3.0 else ['internal']
        for c in (cz or []):
            key = c + (' (inferred)' if inferred else '')
            causes[key] = causes.get(key, 0) + 1
        engs.append({'start_s': rel(a), 'end_s': rel(b), 'dur_s': round(b - a, 2), 'end': kind,
                     'cause': cz, 'cause_inferred': inferred,
                     'entry': f_in or None, 'exit': f_out or None})
    flaps = sum(1 for e in engs if e['end'] == 'disengage' and e['dur_s'] < FLAP_S)
    reeng = sum(1 for e0, e1 in zip(engs, engs[1:])
                if e0['end'] == 'disengage' and e1['start_s'] - e0['end_s'] < REENGAGE_S)
    fl_min = max(flight.sum() * DT / 60.0, 1e-9)
    n_sw = len(ev['engage']) + len(ev['disengage'])
    out['modes'] = {'engagements': len(iv), 'switches': n_sw,
                    'switches_per_min': round(n_sw / fl_min, 2),
                    'flaps': flaps, 'fast_reengagements': reeng, 'exit_causes': causes,
                    'dwell_s': _stats([e['dur_s'] for e in engs]), 'list': engs}

    # ── encirclement ───────────────────────────────────────────────────────
    # Per engaged tick with a known attacker set:
    #   gap_att  largest angular gap (deg) between ATTACKER bearings seen
    #            from the enemy. 360 = one attacker / a pure tail chase;
    #            <180 = enclosed (enemy inside the attackers' hull).
    #   gap_all  the same over ALL swarm drones (support/anchor included).
    #   escape   the enemy's own flee speed / its v_max (see escape_frac).
    #   centroid_offset  |p_e - centroid| / mean|p_e - p_i| in [0, 1]: the
    #            same flee vector, scale-free. escape saturates at 1
    #            whenever the centroid is > 6.7 m off (almost always), so
    #            it cannot rank near-misses; this can. 0 = enemy at the
    #            centroid (no escape direction), 1 = every drone on one
    #            side (tail chase).
    # And the headline: the geometry at the 15 m LINE -- the first tick any
    # drone comes within enemy_rho_det, i.e. the moment the enemy starts
    # fleeing (README: "reward geometry established before crossing the
    # 15 m line"). Never reaching it is itself the result (crossing: None).
    gap_att, gap_all, esc, enc_ok, rng_att, coff = [], [], [], [], [], []
    for i in np.where(engaged)[0]:
        if not np.all(np.isfinite(E[i])) or not np.all(np.isfinite(P[i])):
            continue
        rel_xy = P[i] - E[i]
        bear = np.arctan2(rel_xy[:, 1], rel_xy[:, 0])
        gap_all.append(max_gap_deg(bear))
        esc.append(escape_frac(E[i], P[i], enemy_vmax))
        coff.append(centroid_offset(E[i], P[i]))
        if attackers[i] is not None:
            ga = max_gap_deg(bear[attackers[i]]) if attackers[i] else 360.0
            gap_att.append(ga)
            enc_ok.append(ga < 180.0)
            if attackers[i]:
                rng_att.append(float(np.linalg.norm(rel_xy[attackers[i]], axis=1).mean()))
    dmin_e = np.array([np.nanmin(np.linalg.norm(P[i] - E[i], axis=1))
                       if np.all(np.isfinite(E[i])) else np.nan for i in range(len(T))])
    crossing = None
    idx = np.where(flight & (dmin_e < rho_det_e))[0]
    if len(idx):
        i = idx[0]
        rel_xy = P[i] - E[i]
        bear = np.arctan2(rel_xy[:, 1], rel_xy[:, 0])
        att = attackers[i]
        ev_e = np.gradient(E, DT, axis=0)[i]
        crossing = {'t_s': rel(T[i]), 'engaged': bool(engaged[i]),
                    'since_engage_s': _r(T[i] - iv[eng_id[i]][0], 2) if engaged[i] else None,
                    'escape': _r(escape_frac(E[i], P[i], enemy_vmax)),
                    'centroid_offset': _r(centroid_offset(E[i], P[i])),
                    'gap_all_deg': _r(max_gap_deg(bear), 1),
                    'gap_att_deg': _r(max_gap_deg(bear[att]) if att else 360.0, 1) if att is not None else None,
                    'attackers': None if att is None else len(att),
                    'enemy_speed': _r(float(np.linalg.norm(ev_e)), 2)}
    out['encirclement'] = {
        'ticks': len(gap_all), 'gap_att_deg': _stats(gap_att), 'gap_all_deg': _stats(gap_all),
        'enclosed_frac': _r(np.mean(enc_ok)) if enc_ok else None,
        'escape': _stats(esc), 'centroid_offset': _stats(coff),
        'attacker_range_m': _stats(rng_att),
        'min_enemy_dist_m': _r(np.nanmin(dmin_e[flight])) if np.any(np.isfinite(dmin_e[flight])) else None,
        'crossing': crossing,
        # was there anything to engage? enemy within sensor range of any
        # airborne drone at some point (cost.py: never engaging despite an
        # opportunity must not score as cheap 'no resources used')
        'opportunity': bool(np.any(dmin_e[flight] <= float(g('rho_det_max', 100.0)))),
        'rho_det_max': float(g('rho_det_max', 100.0))}

    # ── transition (first TRANSITION_S of each engagement) ─────────────────
    # SPEC §3.5: the move from patrol into attack must be smooth, not
    # overshoot/oscillate, and not trip collision avoidance. Measured per
    # drone-tick in the window: acceleration RMS, heading-rate RMS (only
    # while moving > 1 m/s), path tortuosity (length / net displacement),
    # share of drone-time with a neighbour inside rho_safe, min separation.
    trans = []
    for k, (a, b, *_rest) in enumerate(iv):
        m = (T >= a) & (T < min(a + TRANSITION_S, b))
        if m.sum() < 5:
            continue
        acc = np.linalg.norm(A[m], axis=2)
        spd = np.linalg.norm(V[m], axis=2)
        hdg = np.unwrap(np.arctan2(V[m][:, :, 1], V[m][:, :, 0]), axis=0)
        hr = np.abs(np.gradient(hdg, DT, axis=0))[spd > 1.0]
        seg = np.linalg.norm(np.diff(P[m], axis=0), axis=2).sum(axis=0)
        net = np.linalg.norm(P[m][-1] - P[m][0], axis=1)
        trans.append({'accel_rms': float(np.sqrt(np.nanmean(acc ** 2))),
                      'heading_rate_rms_dps': float(np.degrees(np.sqrt(np.nanmean(hr ** 2)))) if len(hr) else 0.0,
                      'tortuosity': float(np.nanmean(seg / np.maximum(net, 1.0))),
                      'avoid_frac': float(near_any[m].mean()),
                      'min_sep_m': float(np.nanmin(min_sep[m]))})
    out['transition'] = None if not trans else {
        k: _r(np.mean([t[k] for t in trans]) if k != 'min_sep_m' else min(t[k] for t in trans))
        for k in trans[0]}
    if out['transition']:
        out['transition']['windows'] = len(trans)

    # ── recovery ───────────────────────────────────────────────────────────
    # After each engagement ends (abort or kill): the first moment the
    # swarm is back in formation (form_err <= max(1 m, 0.2 R)) AND on the
    # route (cross-track <= 3 m), held 2 s. Patrol progress lost = where an
    # undisturbed patrol would be (progress at engagement start + v_ref *
    # elapsed) minus where the swarm actually is at that moment; time lost
    # = that / v_ref. v_ref = the swarm's own progress rate over its patrol
    # before the first engagement (else the nominal formation speed).
    # Censored (never recovered before the trial ended, or re-engaged
    # first) is reported as such, with the values at the cut-off.
    tol_f = max(REC_FORM_TOL_M, REC_FORM_TOL_FRAC * R)
    ok_tick = (ferr <= tol_f) & (cross <= REC_ROUTE_TOL_M) & ~engaged & flight
    hold = int(round(REC_HOLD_S / DT))
    # v_ref: the undisturbed patrol speed -- median centroid speed over
    # patrol before the first engagement, skipping the 3 s after release
    # (a progress-rate fit there under-read it at 4.6 vs a steady 8 m/s:
    # the swarm first flies ACROSS to the leg). Else the patrol law's own
    # lead-speed cap.
    v_ref, v_src = None, None
    csp = np.linalg.norm(np.gradient(C, DT, axis=0), axis=1)
    m = patrol & (T >= t_air + 3.0) & (T < (iv[0][0] if iv else T[-1]))
    if m.sum() * DT >= 2.0:
        v_ref, v_src = float(np.nanmedian(csp[m])), 'measured'
    if not v_ref or v_ref <= 0.5:
        v_ref, v_src = float(g('formation_speed_frac', 0.8)) * vmax, 'nominal'
    recs = []
    in_rec = np.zeros(len(T), dtype=bool)
    for k, (a, b, kind, *_rest) in enumerate(iv):
        if kind == 'trial_end':
            continue
        i0 = int(np.searchsorted(T, b))
        nxt = iv[k + 1][0] if k + 1 < len(iv) else T[-1] + DT
        i_rec, run_len = None, 0
        for i in range(i0, len(T)):
            if T[i] >= nxt:
                break
            run_len = run_len + 1 if ok_tick[i] else 0
            if run_len >= hold:
                i_rec = i - hold + 1
                break
        censored = i_rec is None
        i_c = i_rec if i_rec is not None else min(int(np.searchsorted(T, nxt)) - 1, len(T) - 1)
        # progress reference = the last patrol tick BEFORE the engagement
        # (at the engagement tick itself the swarm may already be turning)
        ia = max(int(np.searchsorted(T, a)) - 1, 0)
        lost = (prog[ia] + v_ref * (T[i_c] - T[ia])) - prog[i_c] if i_c > ia else None
        seg = (T >= a) & (T <= T[i_c])
        # censored windows run up to the next engagement / trial end
        in_rec |= (T >= b) & ((T < T[i_rec]) if not censored else (T < nxt))
        recs.append({'after': kind, 'censored': censored,
                     'reason': None if not censored else ('reengaged' if nxt <= T[-1] else 'trial_end'),
                     'time_to_recover_s': _r(T[i_c] - b, 2),
                     'progress_lost_m': _r(lost, 1),
                     'time_lost_s': _r(lost / v_ref, 2) if lost is not None else None,
                     'max_route_dev_m': _r(np.nanmax(cross[seg]), 1) if seg.any() else None})
    aborts = [r for r in recs if r['after'] == 'disengage']
    out['recovery'] = {'v_ref': _r(v_ref, 2), 'v_ref_source': v_src, 'tol_form_m': round(tol_f, 2),
                       'aborts': len(aborts),
                       'abort_time_lost_s': _stats([r['time_lost_s'] for r in aborts]),
                       'abort_recover_s': _stats([r['time_to_recover_s'] for r in aborts if not r['censored']]),
                       'aborts_censored': sum(r['censored'] for r in aborts),
                       'list': recs}

    # ── formation (steady patrol) ──────────────────────────────────────────
    # form_err: mean distance of each drone from its matched slot on the
    #           N-scaled ring (formation_radius), centred on the swarm's
    #           own centroid. Shape only -- where the ring is goes in route.
    # route:    centroid cross-track distance from the current patrol leg.
    # Both exclude engagements AND recovery windows (re-forming after an
    # engagement is scored by recovery, not here -- mixing them made a
    # flapping trial's patrol formation look 3R wide). form_err covers all
    # other patrol flight; route covers it only once the swarm has joined
    # the route (below).
    # ...and only once the swarm has first JOINED the route (cross-track
    # <= REC_ROUTE_TOL_M held REC_HOLD_S): it spawns ~25 m off the first
    # leg, and that approach is mission geometry, not formation keeping.
    on = (cross <= REC_ROUTE_TOL_M) & patrol
    runs = np.convolve(on.astype(int), np.ones(hold, dtype=int), 'full')[:len(T)]
    j = np.where(runs >= hold)[0]
    t_join = T[j[0] - hold + 1] if len(j) else None
    shape = patrol & ~in_rec          # ring shape is kept on the approach too
    steady = shape & ((T >= t_join) if t_join is not None else False)
    out['formation'] = {'R_m': round(R, 2), 'fixed_orientation': fixed_orient,
                        'join_route_s': None if t_join is None else round(t_join - t_air, 1),
                        'steady_s': round(float(steady.sum() * DT), 1),
                        'shape_s': round(float(shape.sum() * DT), 1),
                        'form_err_m': _stats(ferr[shape]),
                        'form_err_frac_R': _r(np.nanmean(ferr[shape]) / R) if shape.any() else None,
                        'route_cross_m': _stats(cross[steady])}

    # ── resource ───────────────────────────────────────────────────────────
    # engaged time, and what it tied up: attackers committed (from [ROLES],
    # time-weighted over engaged ticks whose roles are known), attacker-
    # seconds, and distance flown by the whole swarm while engaged.
    spd = np.linalg.norm(V, axis=2)
    known = [c for c in role_counts]
    out['resource'] = {
        'engaged_s': round(float(engaged.sum() * DT), 1),
        'engaged_frac': _r(engaged[flight].mean()) if flight.any() else None,
        'attackers_mean': _r(np.mean([c[0] for c in known])) if known else None,
        'attackers_max': max(c[0] for c in known) if known else None,
        'support_mean': _r(np.mean([c[1] for c in known])) if known else None,
        'anchor_mean': _r(np.mean([c[2] for c in known])) if known else None,
        'attacker_s': round(sum(c[0] for c in known) * DT, 1) if known else 0.0,
        'dist_engaged_m': round(float(np.nansum(spd[engaged]) * DT), 1)}

    # ── spacing (dense) ────────────────────────────────────────────────────
    ms = min_sep[flight]
    ms = ms[np.isfinite(ms)]
    out['spacing'] = None if not len(ms) else {
        'min_m': _r(ms.min(), 2), 'p05_m': _r(np.percentile(ms, 5), 2),
        'median_m': _r(np.median(ms), 2),
        'below_rho_safe_frac': _r((ms < rho_safe).mean()),
        'rho_safe': rho_safe}

    # ── yaw (needs setpoints.csv) ──────────────────────────────────────────
    # From what the swarm node actually SENT (TrajectorySetpoint):
    #   cue_frac      share of airborne drone-ticks with a yawspeed command
    #   sat_frac      share of cued drone-ticks at >= 98% of omega_max
    #   climb_cues    cued drone-ticks while NOT at hold altitude
    #                 (|z - takeoff_alt| > takeoff_alt_tol) -- the SPEC §3.1
    #                 gate, checked against TRUE altitude
    #   slow_cue_frac cued drone-ticks with the drone moving < 1 m/s
    #                 (the "yawing while in motion" question, §3.1)
    #   derail        velocity-tracking error |v_true - v_cmd(t - lag)| of
    #                 cued vs uncued drones AT THE SAME TICKS (same
    #                 manoeuvre, same moment); excess = cued - uncued.
    #                 lag = PX4's fitted response delay (cmd_lag_s)
    if setpoints and all(s in setpoints for s in swarm):
        H = np.stack([_hold(setpoints[s], T) for s in swarm], axis=1)   # (t, n, 3)
        vc, ys = H[:, :, :2], H[:, :, 2]
        omax = math.radians(float(g('omega_max_deg', 30.0)))
        air = np.stack([T >= ev['airborne'][s] for s in swarm], axis=1)
        valid = air & np.isfinite(ys)
        cued = valid & (np.abs(ys) > 1e-3)
        # PX4's velocity response trails the command by ~0.6 s (first check
        # trial: patrol tracking error 1.5 m/s at zero lag, 0.56 at 0.6 s).
        # Uncompensated, "tracking error" is mostly that normal delay, so
        # the lag is fitted per trial (median error over airborne drone-
        # ticks, 0-1.2 s) and errors are taken against the lagged command.
        best = None
        for lag in np.arange(0.0, 1.21, 0.1):
            vl = np.stack([_hold(setpoints[s], T - lag)[:, :2] for s in swarm], axis=1)
            e = np.linalg.norm(V - vl, axis=2)[air]
            med = np.nanmedian(e) if np.isfinite(e).any() else np.inf
            if best is None or med < best[0]:
                best = (med, lag, vl)
        cmd_lag, vc = best[1], best[2]
        err = np.linalg.norm(V - vc, axis=2)
        both = cued.any(axis=1) & (valid & ~cued).any(axis=1)
        e_c = err[both[:, None] & cued]
        e_u = err[both[:, None] & valid & ~cued]
        alt, tol = float(g('takeoff_alt', 10.0)), float(g('takeoff_alt_tol', 0.5))
        out['yaw'] = {
            'cue_frac': _r(cued.sum() / max(valid.sum(), 1)),
            'sat_frac': _r((np.abs(ys[cued]) >= 0.98 * omax).mean()) if cued.any() else None,
            'climb_cues': int((cued & (np.abs(Z - alt) > tol)).sum()),
            'slow_cue_frac': _r((spd[cued] < 1.0).mean()) if cued.any() else None,
            'track_err_cued': _r(np.nanmean(e_c)) if len(e_c) else None,
            'track_err_uncued': _r(np.nanmean(e_u)) if len(e_u) else None,
            'derail_excess': _r(np.nanmean(e_c) - np.nanmean(e_u)) if len(e_c) and len(e_u) else None,
            'cmd_lag_s': round(float(cmd_lag), 1),
            'track_err_all': _stats(err[air]),
            'omega_max_dps': round(math.degrees(omax), 1)}
        # Camera pointing while cued (added 2026-09-22 after F-19): angle
        # between where the cued drone's camera points (true heading +
        # its boresight offset, 2*pi*i/n as hard-coded in the swarm node)
        # and the true bearing to the enemy. The direct test that cueing
        # WORKS. The first check trial read a median of 175 deg: the yaw
        # rate is sent with the wrong sign, so cueing drives each camera
        # to face directly away (F-19).
        if headings and all(s in headings for s in swarm):
            Y = np.stack([_interp(headings[s], T)[:, 0] for s in swarm], axis=1)      # (t, n)
            bore = 2.0 * np.pi * np.arange(n) / n
            rel_e = E[:, None, :] - P                                               # (t, n, 2)
            want = np.arctan2(rel_e[:, :, 1], rel_e[:, :, 0]) - bore[None, :]
            perr = np.abs(np.degrees(np.angle(np.exp(1j * (want - Y)))))
            pe = perr[cued & np.isfinite(perr)]
            out['yaw']['cue_point_err_deg'] = _stats(pe)
            out['yaw']['cue_on_target_frac'] = _r((pe <= ON_TARGET_DEG).mean()) if len(pe) else None
            out['yaw']['cue_facing_away_frac'] = _r((pe >= 150.0).mean()) if len(pe) else None
    else:
        out['yaw'] = None
    return out


def compute_run(run, n=None, t_up=None):
    params, psrc = load_params(run)
    n = n if n is not None else int(params['num_drones'])
    spawn = swarm_config.generate_spawn_positions(
        n, max(params.get('spawn_spacing', 6.0), params.get('formation_min_spacing', 0.0)),
        tuple(params.get('enemy_spawn', (100.0, 100.0))), params.get('formation_d', 5.0))
    rec = ''
    try:
        with open(os.path.join(run, 'recorder.log'), errors='replace') as fh:
            rec = fh.read()
    except OSError:
        pass
    m = [TS.search(l) for l in rec.splitlines() if 'recording' in l]
    t_rec = float(m[0].group(1)) if m and m[0] else None
    tracks, src = load_tracks(run, spawn, t_rec)
    with open(os.path.join(run, 'swarm_node.log'), errors='replace') as fh:
        log = fh.read()
    res = compute(tracks, log, params, n, t_up, load_setpoints(run), load_headings(run, t_rec))
    res['source'] = src
    res['config_source'] = psrc
    return res


if __name__ == '__main__':
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    print(json.dumps(compute_run(sys.argv[1]), indent=2))
