"""
Campaign -> per-N report (Phase 6 validation; reusable for Phase 7).

Added 2026-09-22 for validation_v1. Reads the campaign manifest (every
attempt, for retry accounting) and each trial's latest trial_result.json.
Prints, per N:

  gate        SPEC §6.3: node exceptions, in-flight overruns, swarm
              failsafes / attitude failures, drones that never flew
  outcome     OK / FLIGHT_FAIL, retries spent on INVALID_SIM, kills
  safety      trials with a contact (phase), min separation, avoidance
  behaviour   SPEC §3: engagements, flaps, fast re-engagements, abort
              causes, dwell
  geometry    encirclement (centroid offset, enclosure, at the 15 m
              line), formation, recovery, resource, yaw pointing
  cost        cost.py per-configuration mean ± SE and Pareto objectives

and, with --calibration, the raw distribution (p50 / p90 / p95 / max) of
every quantity a cost_weights.yaml scale divides, over valid trials --
the evidence for setting those scales.

    python3 optimizer/campaign_report.py runs/campaigns/<name> [--calibration] [--json OUT]
"""

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cost as C                                               # noqa: E402


def _g(d, *path):
    for p in path:
        if not isinstance(d, dict):
            return None
        d = d.get(p)
    return d


def load(cdir):
    attempts, latest = {}, {}
    with open(os.path.join(cdir, 'manifest.jsonl')) as fh:
        for line in fh:
            rec = json.loads(line)
            # resummarize appends same-attempt records; count attempts once each
            attempts.setdefault(rec['id'], set()).add(rec['attempt'])
            latest[rec['id']] = rec
    out = []
    for tid, rec in latest.items():
        p = os.path.join(rec['dir'], 'trial_result.json')
        res = json.load(open(p)) if os.path.exists(p) else {'status': rec['status']}
        out.append({'id': tid, 'n': rec['trial']['n'], 'attempts': len(attempts[tid]),
                    'rec': rec, 'res': res})
    return out


def pct(vals, q):
    v = [x for x in vals if x is not None]
    return None if not v else float(np.percentile(v, q))


def mean(vals):
    v = [x for x in vals if x is not None]
    return None if not v else float(np.mean(v))


def f(v, fmt='.2f'):
    return format(v, fmt) if isinstance(v, (int, float)) else '-'


def per_n(trials, W):
    rows = {}
    for n in sorted({t['n'] for t in trials}):
        T = [t for t in trials if t['n'] == n]
        V = [t for t in T if t['res'].get('status') in ('OK', 'FLIGHT_FAIL')]
        R = [t['res'] for t in V]
        M = [r.get('metrics') or {} for r in R]
        swarm = lambda r: [v for k, v in (r.get('vehicles') or {}).items()
                           if int(k.split('_')[1]) < r.get('n', 0)]
        causes = {}
        for m in M:
            for k, c in (_g(m, 'modes', 'exit_causes') or {}).items():
                causes[k] = causes.get(k, 0) + c
        contacts = [r.get('contacts') or [] for r in R]
        row = {
            'trials': len(T), 'valid': len(V),
            'ok': sum(r['status'] == 'OK' for r in R),
            'flight_fail': sum(r['status'] == 'FLIGHT_FAIL' for r in R),
            'unresolved': len(T) - len(V),
            'retries': sum(t['attempts'] - 1 for t in T),
            'fail_reasons': sorted({x for r in R if r['status'] == 'FLIGHT_FAIL' for x in r.get('reasons', [])}),
            # §6.3 gate
            'node_exceptions': sum(r.get('node_errors', 0) for r in R),
            'overruns_in_flight': sum(_g(r, 'overruns', 'after_airborne') or 0 for r in R),
            'swarm_failsafes': sum(v.get('failsafes', 0) for r in R for v in swarm(r)),
            'attitude_failures': sum(v.get('attitude_failures', 0) for r in R for v in swarm(r)),
            'never_flew': sum(1 for r in R for x in r.get('reasons', []) if 'never' in x),
            # outcome / safety
            'kills': sum(_g(r, 'events', 'kill') is not None for r in R),
            'kills_genuine': sum(bool(_g(r, 'kill_check', 'genuine')) for r in R),
            'trials_with_contact': sum(bool(c) for c in contacts),
            'contacts_patrol': sum(1 for c in contacts for e in c if e['phase'] == 'patrol'),
            'contacts_engaged': sum(1 for c in contacts for e in c if e['phase'] == 'engaged'),
            'min_sep_p05': pct([_g(r, 'min_separation', 'm') for r in R], 5),
            'min_sep_median': pct([_g(r, 'min_separation', 'm') for r in R], 50),
            'avoid_time': mean([_g(r, 'avoidance', 'time_frac') for r in R]),
            'avoid_effort': mean([_g(r, 'avoidance', 'effort_mean') for r in R]),
            # SPEC §3 behaviour
            'engagements': mean([_g(m, 'modes', 'engagements') for m in M]),
            'flaps': mean([_g(m, 'modes', 'flaps') for m in M]),
            'fast_reeng': mean([_g(m, 'modes', 'fast_reengagements') for m in M]),
            'dwell_s': mean([_g(m, 'modes', 'dwell_s', 'mean') for m in M]),
            'causes': causes,
            # geometry
            'centroid_offset': mean([_g(m, 'encirclement', 'centroid_offset', 'mean') for m in M]),
            'enclosed_frac': mean([_g(m, 'encirclement', 'enclosed_frac') for m in M]),
            'gap_att_deg': mean([_g(m, 'encirclement', 'gap_att_deg', 'mean') for m in M]),
            'crossing_offset': mean([_g(m, 'encirclement', 'crossing', 'centroid_offset') for m in M]),
            'crossed_15m': sum(_g(m, 'encirclement', 'crossing') is not None for m in M),
            'form_err_m': mean([_g(m, 'formation', 'form_err_m', 'mean') for m in M]),
            'route_p95_m': mean([_g(m, 'formation', 'route_cross_m', 'p95') for m in M]),
            'time_lost_s': mean([_g(m, 'recovery', 'abort_time_lost_s', 'mean') for m in M]),
            'recovered_frac': (lambda a, c: None if not a else 1 - c / a)(
                sum(_g(m, 'recovery', 'aborts') or 0 for m in M),
                sum(_g(m, 'recovery', 'aborts_censored') or 0 for m in M)),
            'engaged_frac': mean([_g(m, 'resource', 'engaged_frac') for m in M]),
            'attackers': mean([_g(m, 'resource', 'attackers_mean') for m in M]),
            'on_target': mean([_g(m, 'yaw', 'cue_on_target_frac') for m in M]),
            'facing_away': mean([_g(m, 'yaw', 'cue_facing_away_frac') for m in M]),
            'climb_cues': sum(_g(m, 'yaw', 'climb_cues') or 0 for m in M),
            'derail': mean([_g(m, 'yaw', 'derail_excess') for m in M]),
            'loop_p95_ms': pct([_g(r, 'loop_ms', 'p95') for r in R], 95),
        }
        row['gate_pass'] = (row['node_exceptions'] == 0 and row['overruns_in_flight'] == 0
                            and row['swarm_failsafes'] == 0)
        rows[n] = row
    return rows


def calibration(trials, W):
    """Raw values behind every scaled cost term, over valid OK trials."""
    R = [t['res'] for t in trials if t['res'].get('status') == 'OK' and t['res'].get('metrics')]
    M = [r['metrics'] for r in R]
    fl = lambda m: _g(m, 'grid', 'flight_s') or 1.0
    raw = {
        'time_to_kill (s)': [_g(r, 'events', 'engage_to_kill_s') for r in R],
        'flapping (flaps+reeng)': [(_g(m, 'modes', 'flaps') or 0) + (_g(m, 'modes', 'fast_reengagements') or 0) for m in M],
        'formation (err/R)': [_g(m, 'formation', 'form_err_frac_R') for m in M],
        'transition_accel (m/s2)': [_g(m, 'transition', 'accel_rms') for m in M],
        'transition_turn (deg/s)': [_g(m, 'transition', 'heading_rate_rms_dps') for m in M],
        'transition_tortuosity-1': [(lambda x: None if x is None else x - 1)(_g(m, 'transition', 'tortuosity')) for m in M],
        'yaw_derailment (m/s)': [_g(m, 'yaw', 'derail_excess') for m in M],
        'avoidance_time (frac)': [_g(r, 'avoidance', 'time_frac') for r in R],
        'avoidance_effort (frac)': [_g(r, 'avoidance', 'effort_mean') for r in R],
        'guard_rate (/drone/s)': [(r.get('guard_hits') / (r['n'] * fl(m))) if r.get('guard_hits') is not None else None
                                  for r, m in zip(R, M)],
        'recovery_time_lost (s)': [_g(m, 'recovery', 'abort_time_lost_s', 'mean') for m in M],
        'centroid_offset (0-1)': [_g(m, 'encirclement', 'centroid_offset', 'mean') for m in M],
        'yaw_pointing err (deg)': [_g(m, 'yaw', 'cue_point_err_deg', 'mean') for m in M],
    }
    out = {}
    for k, v in raw.items():
        v = [x for x in v if x is not None]
        out[k] = None if not v else {'n': len(v), 'p50': float(np.percentile(v, 50)),
                                     'p90': float(np.percentile(v, 90)),
                                     'p95': float(np.percentile(v, 95)), 'max': float(max(v))}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--calibration', action='store_true')
    ap.add_argument('--weights', default=C.DEFAULT_WEIGHTS)
    ap.add_argument('--json')
    a = ap.parse_args()
    W = C.load_weights(a.weights)
    trials = load(a.dir)
    rows = per_n(trials, W)
    Ns = list(rows)

    def table(title, keys):
        print(f'\n{title}')
        print(f'  {"":24s}' + ''.join(f'{"N=" + str(n):>10s}' for n in Ns))
        for k, fmt in keys:
            vals = []
            for n in Ns:
                v = rows[n][k]
                vals.append(f'{v:>10{fmt}}' if isinstance(v, (int, float)) and not isinstance(v, bool)
                            else f'{str(v):>10s}')
            print(f'  {k:24s}' + ''.join(vals))

    table('OUTCOME', [('trials', 'd'), ('valid', 'd'), ('ok', 'd'), ('flight_fail', 'd'),
                      ('unresolved', 'd'), ('retries', 'd'), ('kills', 'd'), ('kills_genuine', 'd')])
    table('SPEC §6.3 GATE', [('node_exceptions', 'd'), ('overruns_in_flight', 'd'),
                             ('swarm_failsafes', 'd'), ('attitude_failures', 'd'), ('never_flew', 'd'),
                             ('loop_p95_ms', '.1f'), ('gate_pass', '')])
    table('SAFETY / AVOIDANCE BURDEN', [('trials_with_contact', 'd'), ('contacts_patrol', 'd'),
                                        ('contacts_engaged', 'd'), ('min_sep_p05', '.2f'),
                                        ('min_sep_median', '.2f'), ('avoid_time', '.3f'),
                                        ('avoid_effort', '.4f')])
    table('SPEC §3 BEHAVIOUR (per trial)', [('engagements', '.1f'), ('flaps', '.2f'),
                                            ('fast_reeng', '.1f'), ('dwell_s', '.1f')])
    table('GEOMETRY / RECOVERY / RESOURCE / YAW', [
        ('centroid_offset', '.3f'), ('enclosed_frac', '.3f'), ('gap_att_deg', '.0f'),
        ('crossed_15m', 'd'), ('crossing_offset', '.3f'), ('form_err_m', '.2f'),
        ('route_p95_m', '.2f'), ('time_lost_s', '.1f'), ('recovered_frac', '.2f'),
        ('engaged_frac', '.2f'), ('attackers', '.1f'), ('on_target', '.2f'),
        ('facing_away', '.3f'), ('climb_cues', 'd'), ('derail', '.2f')])
    print('\nABORT CAUSES')
    for n in Ns:
        print(f'  N={n}: {rows[n]["causes"]}')
    print('\nFLIGHT_FAIL REASONS')
    for n in Ns:
        for x in rows[n]['fail_reasons']:
            print(f'  N={n}: {x}')

    scored = [(t['rec'].get('trial', {}), C.score(t['res'], W), C.config_key(t['rec'].get('trial', {}), t['res']))
              for t in trials]
    agg = C.aggregate(scored)
    print('\nCOST (cost.py, weights: ' + os.path.basename(a.weights) + ')')
    print(f'  {"N":>3s} {"scored":>6s} {"fail":>5s} {"kill":>5s} {"cost":>6s} {"±se":>6s}  '
          + ' '.join(f'{o[:8]:>8s}' for o in C.OBJECTIVES))
    for r in agg:
        print(f'  {r["n"]:>3} {r["scored"]:>6d} {f(r["fail_rate"]):>5s} {f(r["kill_rate"]):>5s} '
              f'{f(r["cost"], ".3f"):>6s} {f(r["cost_se"], ".3f"):>6s}  '
              + ' '.join(f'{f(r["objectives"][o], ".3f"):>8s}' for o in C.OBJECTIVES))

    cal = calibration(trials, W) if a.calibration else None
    if cal:
        print('\nCALIBRATION (raw values behind scaled cost terms, OK trials)')
        print(f'  {"quantity":28s} {"n":>4s} {"p50":>8s} {"p90":>8s} {"p95":>8s} {"max":>8s}')
        for k, v in cal.items():
            if v:
                print(f'  {k:28s} {v["n"]:>4d} {v["p50"]:>8.3f} {v["p90"]:>8.3f} {v["p95"]:>8.3f} {v["max"]:>8.3f}')
    if a.json:
        with open(a.json, 'w') as fh:
            json.dump({'per_n': rows, 'cost': agg, 'calibration': cal}, fh, indent=2)
    return 0


if __name__ == '__main__':
    sys.exit(main())
