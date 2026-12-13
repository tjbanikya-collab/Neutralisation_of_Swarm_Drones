"""
Scalar cost + Pareto objectives from finished trials (Phase 3, SPEC §5).

Added 2026-09-22. Reads trial_result.json files (trial_summary.py, with
the metrics.py block) and cost_weights.yaml -- nothing else. Re-weighting
or re-scaling is therefore free: edit the YAML, rerun this.

Per trial:
  terms      each a BADNESS in [0, 1] (value / scale, clipped); None when
             not measurable for that trial (e.g. no setpoints recorded)
  groups     capability / quality / avoidance / recoverability / resource
             = weighted mean of the group's available terms
  cost       OK trial: weighted mean of the groups, in [0, 1]
             FLIGHT_FAIL: `hard_fail` (above any soft cost)
             INVALID_SIM / INCOMPLETE / TIMEOUT: not scored (retried)
  objectives the Pareto vector (capability, resource, recoverability,
             avoidance) -- all lower-is-better, kept separate for the
             Pareto front (SPEC §3.1, §7)

Per configuration (same N + same parameter overrides, across scenarios
and seeds): mean cost (hard fails counted at their penalty), its standard
error, fail rate, kill rate, mean objective vector over non-failed trials.
This per-configuration mean is what the optimizer (Phase 4) minimises.

    python3 optimizer/cost.py runs/campaigns/<name> [more...]   # per-config table
    python3 optimizer/cost.py runs/campaigns/<name>/<id>/a1     # one trial, term by term
      --weights FILE    (default optimizer/cost_weights.yaml)
      --json OUT        write everything as JSON
"""

import argparse
import glob
import json
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WEIGHTS = os.path.join(HERE, 'cost_weights.yaml')
SCORED = ('OK', 'FLIGHT_FAIL')
OBJECTIVES = ('capability', 'resource', 'recoverability', 'avoidance')


def load_weights(path=DEFAULT_WEIGHTS):
    with open(path) as fh:
        return yaml.safe_load(fh)


def _c(x):
    return None if x is None else max(0.0, min(1.0, float(x)))


def _g(d, *path):
    for p in path:
        if not isinstance(d, dict):
            return None
        d = d.get(p)
    return d


def terms(res, W):
    """{term: badness in [0, 1] or None} for one trial result."""
    T = W['terms']
    sc = lambda k: float(T[k].get('scale', 1.0))
    m = res.get('metrics') or {}
    ev = res.get('events') or {}
    n = res.get('n') or 1
    enc = m.get('encirclement') or {}
    engaged = bool(enc.get('ticks'))
    kill = ev.get('kill') is not None
    out = {}
    # Never engaging must not be the cheap strategy. Without this rule a
    # swarm that ignores the enemy scores resource = recoverability = 0 and
    # beat every swarm that tried (0.5 vs ~0.7 on the F-17 campaign) -- the
    # optimizer would learn to do nothing. So: enemy within sensor range
    # at some point + no engagement = worst on capability, resource AND
    # recoverability. No opportunity at all (enemy never in range) says
    # nothing about capability: those terms are then not scored.
    opportunity = enc.get('opportunity', True)
    if not engaged:
        if opportunity:
            for k in ('encirclement', 'enclosure', 'crossing_geometry', 'no_kill', 'time_to_kill',
                      'recovery_time_lost', 'recovery_censored', 'engaged_share', 'commitment'):
                out[k] = 1.0
        else:
            for k in ('encirclement', 'enclosure', 'crossing_geometry', 'no_kill', 'time_to_kill',
                      'recovery_time_lost', 'recovery_censored', 'engaged_share', 'commitment'):
                out[k] = None
        return _rest(out, res, m, W, n)

    # capability
    co = _g(enc, 'centroid_offset', 'mean')
    out['encirclement'] = _c(co) if co is not None else (None if engaged else 1.0)
    ef = enc.get('enclosed_frac')
    out['enclosure'] = _c(1.0 - ef) if ef is not None else (None if engaged else 1.0)
    cr = enc.get('crossing')
    out['crossing_geometry'] = _c(cr.get('centroid_offset')) if cr else 1.0
    out['no_kill'] = 0.0 if kill else 1.0
    etk = ev.get('engage_to_kill_s')
    out['time_to_kill'] = _c(etk / sc('time_to_kill')) if (kill and etk is not None) else 1.0

    return _rest(out, res, m, W, n, engaged=True)


def _rest(out, res, m, W, n, engaged=False):
    """Terms that are measured whether or not the swarm engaged."""
    T = W['terms']
    sc = lambda k: float(T[k].get('scale', 1.0))
    # quality
    md = m.get('modes') or {}
    if md:
        out['flapping'] = _c((md.get('flaps', 0) + md.get('fast_reengagements', 0)) / sc('flapping'))
    fr = _g(m, 'formation', 'form_err_frac_R')
    out['formation'] = _c(fr / sc('formation')) if fr is not None else None
    tr = m.get('transition')
    if tr:
        out['transition'] = (_c(tr['accel_rms'] / sc('transition_accel')) +
                             _c(tr['heading_rate_rms_dps'] / sc('transition_turn')) +
                             _c((tr['tortuosity'] - 1.0) / sc('transition_tortuosity'))) / 3.0
    y = m.get('yaw')
    if y:
        pe = _g(y, 'cue_point_err_deg', 'mean')
        out['yaw_pointing'] = _c(pe / 180.0) if pe is not None else None
        out['yaw_saturation'] = _c(y['sat_frac']) if y.get('sat_frac') is not None else None
        de = y.get('derail_excess')
        out['yaw_derailment'] = _c(max(de, 0.0) / sc('yaw_derailment')) if de is not None else None
        out['yaw_climb_gate'] = 1.0 if y.get('climb_cues') else 0.0

    # avoidance burden + margin
    av = res.get('avoidance') or {}
    if av:
        out['avoidance_time'] = _c(av['time_frac'] / sc('avoidance_time'))
        out['avoidance_effort'] = _c(av['effort_mean'] / sc('avoidance_effort'))
    sp = m.get('spacing')
    if sp:
        out['spacing_margin'] = _c((sp['rho_safe'] - sp['p05_m']) / sp['rho_safe'])
    fl = _g(m, 'grid', 'flight_s')
    if res.get('guard_hits') is not None and fl:
        out['guard_rate'] = _c(res['guard_hits'] / (n * fl) / sc('guard_rate'))

    # recoverability -- no abort means nothing was lost
    rc = m.get('recovery') or {}
    if rc and engaged:
        ab = rc.get('aborts', 0)
        tl = _g(rc, 'abort_time_lost_s', 'mean')
        out['recovery_time_lost'] = _c(max(tl, 0.0) / sc('recovery_time_lost')) if (ab and tl is not None) else 0.0
        out['recovery_censored'] = _c(rc.get('aborts_censored', 0) / ab) if ab else 0.0

    # resource
    rs = m.get('resource') or {}
    if rs and engaged:
        out['engaged_share'] = _c(rs.get('engaged_frac'))
        am = rs.get('attackers_mean')
        out['commitment'] = _c(am / n) if am is not None else 0.0
    # CHANGE 2026-09-28 (approved by user): a drone lost at the intercept
    # (hit the enemy at a verified kill -- trial_summary 'intercept_lost')
    # is no longer a FLIGHT_FAIL; it is charged here, as resource used up.
    if 'drone_lost_at_intercept' in T:
        # Only meaningful when there was a kill; None (drops out) otherwise,
        # so "never engage" keeps the worst resource score.
        out['drone_lost_at_intercept'] = (_c(len(res.get('intercept_lost') or []))
                                          if (res.get('events') or {}).get('kill') is not None else None)
    return out


def score(res, W):
    """One trial -> {'status', 'cost', 'groups', 'terms', 'objectives'}."""
    st = res.get('status')
    tm = terms(res, W) if res.get('metrics') else {}
    groups = {}
    for g in W['groups']:
        num = den = 0.0
        for k, spec in W['terms'].items():
            if spec.get('group') != g or tm.get(k) is None:
                continue
            num += spec['weight'] * tm[k]
            den += spec['weight']
        groups[g] = num / den if den else None
    avail = {g: v for g, v in groups.items() if v is not None}
    soft = (sum(W['groups'][g] * v for g, v in avail.items()) /
            sum(W['groups'][g] for g in avail)) if avail else None
    if st == 'FLIGHT_FAIL':
        cost = float(W['hard_fail'])
    elif st == 'OK':
        cost = soft
    else:
        cost = None
    return {'status': st, 'cost': cost, 'soft_cost': soft, 'groups': groups, 'terms': tm,
            'objectives': {o: groups.get(o) for o in OBJECTIVES},
            'kill': (res.get('events') or {}).get('kill') is not None,
            'metrics_missing': not res.get('metrics')}


# ── loading ────────────────────────────────────────────────────────────────

def load_trials(path):
    """[(trial_meta, result)] -- latest attempt per trial in a campaign dir,
    or the single trial if `path` is a trial directory."""
    if os.path.exists(os.path.join(path, 'trial_result.json')):
        spec = os.path.join(path, 'trial_spec.json')
        meta = json.load(open(spec)) if os.path.exists(spec) else {'id': os.path.basename(path)}
        return [(meta, json.load(open(os.path.join(path, 'trial_result.json'))))]
    man = os.path.join(path, 'manifest.jsonl')
    latest = {}
    if os.path.exists(man):
        with open(man) as fh:
            for line in fh:
                rec = json.loads(line)
                latest[rec['id']] = rec
        items = [(rec.get('trial', {'id': tid}), rec['dir']) for tid, rec in latest.items()]
    else:
        by_id = {}
        for d in sorted(glob.glob(os.path.join(path, '*', 'a*'))):
            by_id[os.path.basename(os.path.dirname(d))] = d
        items = [({'id': tid}, d) for tid, d in by_id.items()]
    out = []
    for meta, d in items:
        p = os.path.join(d, 'trial_result.json')
        if os.path.exists(p):
            with open(p) as fh:
                out.append(({**meta, 'id': meta.get('id')}, json.load(fh)))
    return out


def config_key(meta, res):
    params = meta.get('params') or {}
    return (res.get('n') or meta.get('n'), json.dumps(params, sort_keys=True))


def aggregate(scored):
    """Per-configuration summary of [(meta, score)]."""
    groups = {}
    for meta, s, key in scored:
        groups.setdefault(key, []).append((meta, s))
    out = []
    for (n, params), rows in sorted(groups.items(), key=lambda kv: (kv[0][0] or 0, kv[0][1])):
        valid = [s for _, s in rows if s['cost'] is not None]
        costs = [s['cost'] for s in valid]
        ok = [s for s in valid if s['status'] == 'OK']
        mean = sum(costs) / len(costs) if costs else None
        se = (math.sqrt(sum((c - mean) ** 2 for c in costs) / (len(costs) - 1) / len(costs))
              if len(costs) > 1 else None)
        obj = {}
        for o in OBJECTIVES:
            v = [s['objectives'][o] for s in ok if s['objectives'][o] is not None]
            obj[o] = sum(v) / len(v) if v else None
        out.append({'n': n, 'params': json.loads(params), 'trials': len(rows), 'scored': len(valid),
                    'unscored': len(rows) - len(valid),
                    'fail_rate': (sum(s['status'] == 'FLIGHT_FAIL' for s in valid) / len(valid)) if valid else None,
                    'kill_rate': (sum(s['kill'] for s in valid) / len(valid)) if valid else None,
                    'cost': mean, 'cost_se': se, 'objectives': obj,
                    'metrics_missing': sum(s['metrics_missing'] for _, s in rows)})
    return out


def _f(v, fmt='.3f'):
    return format(v, fmt) if isinstance(v, (int, float)) else '-'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('paths', nargs='+')
    ap.add_argument('--weights', default=DEFAULT_WEIGHTS)
    ap.add_argument('--json')
    a = ap.parse_args()
    W = load_weights(a.weights)

    scored = []
    for p in a.paths:
        for meta, res in load_trials(p):
            scored.append((meta, score(res, W), config_key(meta, res)))
    if not scored:
        print('no trial_result.json found')
        return 1

    if len(scored) == 1:
        meta, s, _ = scored[0]
        print(f'{meta.get("id")}: {s["status"]}  cost={_f(s["cost"])}  (soft {_f(s["soft_cost"])})')
        for g in W['groups']:
            print(f'  {g:15s} {_f(s["groups"][g])}')
            for k, spec in W['terms'].items():
                if spec.get('group') == g:
                    print(f'      {k:22s} {_f(s["terms"].get(k))}   w={spec["weight"]}')
    else:
        print(f'{"trial":34s} {"status":11s} {"cost":>6s} ' +
              ' '.join(f'{g[:6]:>6s}' for g in W['groups']))
        for meta, s, _ in scored:
            print(f'{str(meta.get("id"))[:34]:34s} {str(s["status"])[:11]:11s} {_f(s["cost"]):>6s} ' +
                  ' '.join(f'{_f(s["groups"][g]):>6s}' for g in W['groups']))
        print()
        agg = aggregate(scored)
        print(f'{"N":>2s} {"params":24s} {"scored":>6s} {"fail":>5s} {"kill":>5s} {"cost":>6s} {"±se":>6s}  '
              + ' '.join(f'{o[:6]:>6s}' for o in OBJECTIVES))
        for r in agg:
            ps = json.dumps(r['params']) if r['params'] else 'base'
            print(f'{r["n"]:>2} {ps[:24]:24s} {r["scored"]:>6d} {_f(r["fail_rate"], ".2f"):>5s} '
                  f'{_f(r["kill_rate"], ".2f"):>5s} {_f(r["cost"]):>6s} {_f(r["cost_se"]):>6s}  '
                  + ' '.join(f'{_f(r["objectives"][o]):>6s}' for o in OBJECTIVES)
                  + (f'   ({r["metrics_missing"]} without metrics)' if r['metrics_missing'] else ''))
    if a.json:
        with open(a.json, 'w') as fh:
            json.dump({'weights': a.weights,
                       'trials': [{'meta': m, **s} for m, s, _ in scored],
                       'configs': aggregate(scored) if len(scored) > 1 else None}, fh, indent=2)
    return 0


if __name__ == '__main__':
    sys.exit(main())
