#!/usr/bin/env python3
"""
Phase 4 driver: block-coordinate TPE search per swarm size N (SPEC §4).

    python3 optimizer/optimize.py run --n 5 [--cycles 2] [--per-block 8]
                                      [--mode joint|isolated] [--batch 2]
    python3 optimizer/optimize.py show --n 5 [--mode joint]

How it works
  * search_space.yaml groups the tunables into blocks (SPEC §3 groups).
  * mode 'joint' (the SPEC §4 structure): for cycle 1..C, for each block in
    order: an Optuna TPE study over that block's keys, every other key held
    at the incumbent. The incumbent itself is enqueued as the study's
    first candidate, so each block is judged against the incumbent
    measured on the same scenarios; the block's best replaces it only
    if it scores lower.
  * mode 'isolated' (the SPEC §4 comparison): each block tuned once from
    the DEFAULTS with nothing carried between blocks; then the per-block
    winners are combined and evaluated. Joint vs isolated is a deliverable.
  * A candidate = one parameter set, evaluated on the fixed scenario set
    in optimize.yaml (bearings x seeds x enemy types) through campaign.py.
    Score = mean trial cost (cost.py; FLIGHT_FAIL = hard_fail), trials
    that stayed unresolved after retries are left out and counted.
  * `batch` candidates share one campaign so all stacks stay busy
    (TPE with constant_liar so a batch does not collapse onto one point).

Crash safety
  * Optuna state is in runs/optuna/n{N}_{mode}.db (SQLite).
  * Each batch's campaign directory is named from the study + the hashes
    of its candidates (N, full parameter set, scenario set). A crash
    mid-batch: the stale candidates are re-enqueued; if they are asked
    together again the campaign resumes (final trials skipped), otherwise
    that batch is flown again -- worst case one batch (~10 min) lost.
  * Progress (incumbent, cycle, block) is in runs/optuna/n{N}_{mode}_state.json,
    written after every block; `run` continues from it.
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

import optuna                                   # noqa: E402
import swarm_config                             # noqa: E402
import cost as costmod                          # noqa: E402
from campaign import run_campaign, expand_spec, CAMPAIGN_ROOT  # noqa: E402

OPT_ROOT = os.path.join(HERE, 'runs', 'optuna')


def load_yaml(name):
    with open(os.path.join(HERE, name)) as fh:
        return yaml.safe_load(fh)


# ── search space ────────────────────────────────────────────────────────

def suggest_block(trial, block_spec):
    """Sample one block's keys on an Optuna trial -> {key: value}."""
    out = {}
    plain = {k: s for k, s in block_spec.items() if 'delta_of' not in s}
    delta = {k: s for k, s in block_spec.items() if 'delta_of' in s}
    for k, s in plain.items():
        if 'choices' in s:
            out[k] = trial.suggest_categorical(k, s['choices'])
        else:
            out[k] = trial.suggest_float(k, s['low'], s['high'], log=bool(s.get('log')))
    for k, s in delta.items():
        d = trial.suggest_float(f'{k}__delta', s['low'], s['high'])
        base = out[s['delta_of']] if s['delta_of'] in out else None
        if base is None:
            raise ValueError(f'{k}: delta_of {s["delta_of"]} is not in the same block')
        out[k] = min(base + d, s.get('cap', math.inf))
    return out


def block_as_distribution_values(block_spec, params):
    """Incumbent values -> the raw Optuna param names (for enqueue_trial)."""
    raw = {}
    for k, s in block_spec.items():
        if 'delta_of' in s:
            d = params[k] - params[s['delta_of']]
            raw[f'{k}__delta'] = min(max(d, s['low']), s['high'])
        else:
            v = params[k]
            if 'choices' not in s:
                v = min(max(v, s['low']), s['high'])
            raw[k] = v
    return raw


def defaults_for(space):
    keys = {k for b in space['blocks'].values() for k in b}
    return {k: swarm_config.DEFAULTS[k] for k in keys}


# ── evaluation ──────────────────────────────────────────────────────────

def _hash(obj):
    return hashlib.sha1(json.dumps(obj, sort_keys=True, default=float).encode()).hexdigest()[:10]


def scenario_trials(opt_cfg, n, params):
    """The fixed scenario set for one candidate, as campaign trial dicts."""
    spec = {'defaults': {'n': n, 'duration': opt_cfg.get('duration', 90),
                         'stop_on_kill': opt_cfg.get('stop_on_kill', 5)},
            'trials': []}
    for s in opt_cfg['scenarios']:
        tid = f"n{n}_{s['scenario']}_s{s['seed']}_e{s['enemy']}"
        spec['trials'].append({'id': tid, 'scenario': s['scenario'], 'seed': s['seed'],
                               'enemy': s['enemy'], 'params': dict(params)})
    return expand_spec(spec)


def evaluate_batch(opt_cfg, n, cands, label):
    """cands: [(key, params)] -> {key: result dict}. One campaign per batch;
    each candidate's trials get the candidate hash as id prefix."""
    trials, owner = [], {}
    scen_hash = _hash(opt_cfg['scenarios'])
    for key, params in cands:
        h = _hash({'n': n, 'params': params, 'scen': scen_hash})
        for t in scenario_trials(opt_cfg, n, params):
            t['id'] = f'{h}_{t["id"]}'
            owner[t['id']] = key
            trials.append(t)
    name = f'opt/n{n}/{label}_{_hash(sorted(owner))}'
    os.makedirs(os.path.join(CAMPAIGN_ROOT, os.path.dirname(name)), exist_ok=True)
    run_campaign(trials, name=name, stacks=opt_cfg.get('stacks', 4),
                 stagger_s=opt_cfg.get('stagger_s', 20), retries=opt_cfg.get('retries', 3))
    # Interrupted (Ctrl-C / SIGTERM reached the campaign): stop the whole
    # driver. Found 2026-09-24: without this the campaign returned
    # normally, the batch was scored as FAIL and the NEXT batch started a
    # stack, which was then orphaned when the driver was killed. Leaving
    # the Optuna trials RUNNING lets the next `run` re-enqueue them.
    latest = {}
    with open(os.path.join(CAMPAIGN_ROOT, name, 'manifest.jsonl')) as fh:
        for line in fh:
            rec = json.loads(line)
            latest[rec['id']] = rec
    if any(r.get('status') == 'INTERRUPTED' for r in latest.values()) or \
            len(latest) < len(trials):
        raise KeyboardInterrupt(f'campaign {name} interrupted')
    W = costmod.load_weights()
    per = {key: [] for key, _ in cands}
    for meta, res in costmod.load_trials(os.path.join(CAMPAIGN_ROOT, name)):
        key = owner.get(meta.get('id'))
        if key is not None:
            per[key].append(costmod.score(res, W))
    out = {}
    for key, _ in cands:
        rows = per[key]
        valid = [s for s in rows if s['cost'] is not None]
        costs = [s['cost'] for s in valid]
        mean = sum(costs) / len(costs) if costs else None
        se = (math.sqrt(sum((c - mean) ** 2 for c in costs) / (len(costs) - 1) / len(costs))
              if len(costs) > 1 else None)
        obj = {}
        for o in costmod.OBJECTIVES:
            v = [s['objectives'][o] for s in valid if s['status'] == 'OK' and s['objectives'][o] is not None]
            obj[o] = sum(v) / len(v) if v else None
        out[key] = {'cost': mean, 'cost_se': se, 'n_trials': len(rows), 'n_scored': len(valid),
                    'kill_rate': (sum(s['kill'] for s in valid) / len(valid)) if valid else None,
                    'fail_rate': (sum(s['status'] == 'FLIGHT_FAIL' for s in valid) / len(valid)) if valid else None,
                    'objectives': obj, 'campaign': name}
    return out


# ── block-coordinate loop ───────────────────────────────────────────────

def state_path(n, mode):
    # mode may carry a tag suffix (e.g. 'joint_smoke') -- separate state.
    return os.path.join(OPT_ROOT, f'n{n}_{mode}_state.json')


def load_state(n, mode, space):
    p = state_path(n, mode)
    if os.path.exists(p):
        with open(p) as fh:
            return json.load(fh)
    return {'n': n, 'mode': mode, 'incumbent': defaults_for(space), 'incumbent_cost': None,
            'step': 0, 'history': [], 'block_winners': {}}


def save_state(st):
    os.makedirs(OPT_ROOT, exist_ok=True)
    tmp = state_path(st['n'], st['mode']) + '.tmp'
    with open(tmp, 'w') as fh:
        json.dump(st, fh, indent=1, default=float)
    os.replace(tmp, state_path(st['n'], st['mode']))


def run_block(st, space, opt_cfg, block, study_name, storage, per_block, batch, base_params, seed):
    spec = space['blocks'][block]
    sampler = optuna.samplers.TPESampler(seed=seed, constant_liar=True,
                                         n_startup_trials=min(4, per_block))
    study = optuna.create_study(study_name=study_name, storage=storage, sampler=sampler,
                                direction='minimize', load_if_exists=True)
    # Crashed mid-batch: RUNNING trials are stale. Re-enqueue their params
    # (their campaign dirs are keyed by the params, so trials resume) and
    # mark them failed.
    for t in study.get_trials(deepcopy=False, states=(optuna.trial.TrialState.RUNNING,)):
        study.enqueue_trial(t.params, skip_if_exists=False,
                            user_attrs={k: v for k, v in t.user_attrs.items() if k == 'role'})
        study.tell(t.number, state=optuna.trial.TrialState.FAIL)
    if not study.trials:
        study.enqueue_trial(block_as_distribution_values(spec, base_params),
                            user_attrs={'role': 'incumbent'})

    def done():
        return sum(t.state == optuna.trial.TrialState.COMPLETE for t in study.trials)

    while done() < per_block:
        k = min(batch, per_block - done())
        asked = [study.ask() for _ in range(k)]
        cands = []
        for tr in asked:
            params = dict(base_params)
            params.update(suggest_block(tr, spec))
            tr.set_user_attr('params', params)
            cands.append((tr.number, params))
        res = evaluate_batch(opt_cfg, st['n'], cands, label=study_name)
        for tr in asked:
            r = res[tr.number]
            for a in ('cost_se', 'n_trials', 'n_scored', 'kill_rate', 'fail_rate', 'objectives', 'campaign'):
                tr.set_user_attr(a, r[a])
            if r['cost'] is None:
                study.tell(tr, state=optuna.trial.TrialState.FAIL)
            else:
                study.tell(tr, r['cost'])
            print(f'[{time.strftime("%H:%M:%S")}] {study_name} #{tr.number} cost='
                  f'{r["cost"] if r["cost"] is None else round(r["cost"], 4)} '
                  f'kill={r["kill_rate"]} fail={r["fail_rate"]} scored={r["n_scored"]}/{r["n_trials"]}',
                  flush=True)
    best = study.best_trial
    inc = [t for t in study.trials if t.user_attrs.get('role') == 'incumbent'
           and t.state == optuna.trial.TrialState.COMPLETE]
    inc_cost = inc[0].value if inc else None
    if not inc or best.number == inc[0].number:
        return best.user_attrs['params'], best.value, inc_cost, best.user_attrs, None
    # CHANGE 2026-09-28 (approved by user): confirm the block winner before
    # it can replace the incumbent. Found in the smoke search: one swarm
    # collision (FLIGHT_FAIL = 1.5) moves an 8-trial mean by ~0.14 with the
    # parameters unchanged (same params scored 0.406, then 0.574), and both
    # smoke blocks "won" by 0.001-0.03. So the winner and the incumbent are
    # flown once more together on the same 8 scenarios (own campaign dir,
    # resumable) and compared on the pooled 16 trials each.
    res = evaluate_batch(opt_cfg, st['n'], [('best', best.user_attrs['params']),
                                            ('incumbent', inc[0].user_attrs['params'])],
                         label=f'{study_name}_confirm')

    def pooled(tr, r):
        n1, n2 = tr.user_attrs.get('n_scored') or 0, r['n_scored'] if r['cost'] is not None else 0
        if n1 + n2 == 0:
            return None
        return (tr.value * n1 + (r['cost'] or 0.0) * n2) / (n1 + n2)
    pb, pi = pooled(best, res['best']), pooled(inc[0], res['incumbent'])
    confirm = {'best_first': best.value, 'best_repeat': res['best']['cost'], 'best_pooled': pb,
               'inc_first': inc_cost, 'inc_repeat': res['incumbent']['cost'], 'inc_pooled': pi,
               'campaign': res['best']['campaign']}
    print(f'[{time.strftime("%H:%M:%S")}] {study_name} confirm: best {best.value:.4f} -> '
          f'{res["best"]["cost"]} (pooled {pb}), incumbent {inc_cost:.4f} -> '
          f'{res["incumbent"]["cost"]} (pooled {pi})', flush=True)
    return best.user_attrs['params'], pb, pi, best.user_attrs, confirm


def cmd_run(a):
    space = load_yaml('search_space.yaml')
    opt_cfg = load_yaml(a.config)
    os.makedirs(OPT_ROOT, exist_ok=True)
    run_id = a.mode + (f'_{a.tag}' if a.tag else '')
    storage = f'sqlite:///{os.path.join(OPT_ROOT, f"n{a.n}_{run_id}.db")}'
    st = load_state(a.n, run_id, space)
    order = space['order']
    plan = ([(c, b) for c in range(1, a.cycles + 1) for b in order] if a.mode == 'joint'
            else [(1, b) for b in order] + [(1, 'combined')])
    steps_done = 0
    while st['step'] < len(plan) and (a.max_steps is None or steps_done < a.max_steps):
        steps_done += 1
        cycle, block = plan[st['step']]
        name = f'n{a.n}_{run_id}_c{cycle}_{block}'
        print(f'== {name} (step {st["step"] + 1}/{len(plan)})', flush=True)
        if block == 'combined':
            params = defaults_for(space)
            for b in order:
                params.update({k: st['block_winners'][b][k] for k in space['blocks'][b]})
            r = evaluate_batch(opt_cfg, a.n, [('combined', params)], label=name)['combined']
            st['incumbent'], st['incumbent_cost'] = params, r['cost']
            st['history'].append({'step': st['step'], 'block': 'combined', 'cost': r['cost'],
                                  'kill_rate': r['kill_rate'], 'fail_rate': r['fail_rate']})
        else:
            base = st['incumbent'] if a.mode == 'joint' else defaults_for(space)
            params, best, inc_cost, attrs, confirm = run_block(
                st, space, opt_cfg, block, name, storage, a.per_block, a.batch, base,
                seed=1000 * a.n + st['step'])
            # best / inc_cost are the pooled (first + confirmation) costs when
            # a confirmation ran; a winner that is not confirmed is dropped.
            improved = inc_cost is None or (best is not None and best < inc_cost)
            if a.mode == 'joint' and improved:
                st['incumbent'], st['incumbent_cost'] = params, best
            elif a.mode == 'joint':
                st['incumbent_cost'] = inc_cost
            winner = params if improved else base
            st['block_winners'][block] = {k: winner[k] for k in space['blocks'][block]}
            st['history'].append({'step': st['step'], 'cycle': cycle, 'block': block,
                                  'best_cost': best, 'incumbent_cost_measured': inc_cost,
                                  'adopted': bool(improved), 'confirm': confirm,
                                  'kill_rate': attrs.get('kill_rate'), 'fail_rate': attrs.get('fail_rate')})
        st['step'] += 1
        save_state(st)
    print(json.dumps({'n': a.n, 'mode': a.mode, 'incumbent_cost': st['incumbent_cost'],
                      'incumbent': st['incumbent']}, indent=1, default=float))


def cmd_show(a):
    p = state_path(a.n, a.mode + (f'_{a.tag}' if a.tag else ''))
    if not os.path.exists(p):
        print('no state yet'); return 1
    st = json.load(open(p))
    for h in st['history']:
        print(h)
    print('incumbent cost:', st['incumbent_cost'])
    d = swarm_config.DEFAULTS
    for k, v in sorted(st['incumbent'].items()):
        mark = '' if abs(float(v) - float(d[k])) < 1e-9 else f'   (default {d[k]})'
        print(f'  {k:24s} {float(v):8.3f}{mark}')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('--n', type=int, required=True)
    r.add_argument('--mode', choices=['joint', 'isolated'], default='joint')
    r.add_argument('--cycles', type=int, default=2)
    r.add_argument('--per-block', type=int, default=8)
    r.add_argument('--batch', type=int, default=2)
    r.add_argument('--config', default='optimize.yaml')
    r.add_argument('--tag', default='', help='separate state/db, e.g. smoke')
    r.add_argument('--max-steps', type=int, default=None, help='stop after this many blocks')
    s = sub.add_parser('show')
    s.add_argument('--tag', default='')
    s.add_argument('--n', type=int, required=True)
    s.add_argument('--mode', choices=['joint', 'isolated'], default='joint')
    a = ap.parse_args()
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    return cmd_run(a) if a.cmd == 'run' else cmd_show(a)


if __name__ == '__main__':
    sys.exit(main() or 0)
