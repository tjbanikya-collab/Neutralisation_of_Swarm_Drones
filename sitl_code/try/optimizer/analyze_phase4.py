#!/usr/bin/env python3
"""
Phase 4 analysis: figures + tables for the report, from files only.

Added 2026-09-30 (user: build the analysis while N=8 runs). Re-runnable at
any time; parts whose data does not exist yet are skipped with a note.

    python3 optimizer/analyze_phase4.py [--out results/phase4]

SEARCH side (runs/optuna/*, runs/campaigns/opt/*):
  progress.png         incumbent cost after every block, per N
  identification.csv   per N x parameter: Spearman rho(value, cost) over every
                       candidate of the block studies holding it (both cycles)
                       -> is the parameter actually determined at that N?
  params_vs_n.png      final value per N inside its search range; filled marker
                       = identified (p < 0.05), hollow = weakly determined
  coupling.csv         hysteresis values after cycle 1 vs cycle 2 (SPEC §4)
  collisions_vs_n.png  swarm-collision rate, patrol vs engaged, per N
  health.csv           attempts, simulator faults, unresolved trials, per N
VALIDATION side (runs/campaigns/validation_opt, once flown):
  validation.csv       per N x config: cost +- se, kill/fail rate, objectives,
                       kill rate per enemy type
  validation_cost.png  default vs tuned cost per N (the headline figure)
  pareto.png           capability vs resource / avoidance / recoverability
  joint_vs_isolated    N=5 rows of validation.csv (SPEC §4 deliverable)
  summary.md           all tables as text
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import sys
from collections import Counter, defaultdict

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))   # swarm_config lives one level up
import cost as costmod  # noqa: E402

NS = (3, 4, 5, 6, 8)
OPT = os.path.join(HERE, 'runs', 'optuna')
CAMP = os.path.join(HERE, 'runs', 'campaigns')
# dataviz reference palette, categorical slots 1-5 in fixed order (one per N)
NCOL = {3: '#2a78d6', 4: '#eb6834', 5: '#1baf7a', 6: '#eda100', 8: '#e87ba4'}
GREY, INK, MUTE = '#8a8984', '#0b0b0b', '#52514e'
ENEMY = {1: 'go1 oblivious', 2: 'go2 original', 3: 'go3 flee-nearest', 4: 'go4 lure-juke'}


def plt_setup():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.edgecolor': GREY, 'axes.labelcolor': MUTE,
                         'xtick.color': MUTE, 'ytick.color': MUTE, 'axes.grid': True,
                         'grid.color': '#e6e5e0', 'grid.linewidth': 0.6, 'axes.axisbelow': True})
    return plt


def save(fig, out, name):
    fig.savefig(os.path.join(out, name + '.png'), dpi=220, bbox_inches='tight')
    fig.savefig(os.path.join(out, name + '.pdf'), bbox_inches='tight')


def state(n, mode='joint'):
    p = os.path.join(OPT, f'n{n}_{mode}_state.json')
    return json.load(open(p)) if os.path.exists(p) else None


def write_csv(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)


def md_table(rows, cols):
    f = lambda v: f'{v:.3f}' if isinstance(v, float) else ('' if v is None else str(v))
    return '\n'.join(['| ' + ' | '.join(cols) + ' |', '|' + '---|' * len(cols)]
                     + ['| ' + ' | '.join(f(r.get(c)) for c in cols) + ' |' for r in rows])


# ── search side ───────────────────────────────────────────────────────────

def progress(out, plt, md):
    fig, ax = plt.subplots(figsize=(7.2, 3.4))
    rows = []
    for n in NS:
        st = state(n)
        if not st or not st['history']:
            continue
        h = st['history']
        ys = [h[0]['incumbent_cost_measured']]
        for x in h:
            ys.append(x['best_cost'] if x.get('adopted') else x['incumbent_cost_measured'])
        xs = list(range(len(ys)))
        ax.plot(xs, ys, color=NCOL[n], lw=2, marker='o', ms=4)
        ax.text(xs[-1] + 0.15, ys[-1], f'N={n}', color=INK, va='center', fontsize=8)
        rows.append({'N': n, 'steps_done': st['step'], 'defaults': ys[0], 'final': ys[-1],
                     'adopted': sum(bool(x.get('adopted')) for x in h)})
    labels = ['defaults'] + [f'{"c1" if i < 5 else "c2"} {b}' for i, b in
                             enumerate(['yaw', 'hyst', 'guid', 'trans', 'switch'] * 2)]
    ax.set_xticks(range(11), labels, rotation=40, ha='right', fontsize=7.5)
    ax.set_ylabel('incumbent cost (pooled; lower is better)')
    ax.set_title('Search progress per swarm size (search scenarios, not held-out)', loc='left', fontsize=9.5)
    save(fig, out, 'progress'); plt.close(fig)
    md.append('## Search progress\n\n' + md_table(rows, ['N', 'steps_done', 'defaults', 'final', 'adopted']))
    return rows


def identification(out, md):
    import optuna
    from scipy.stats import spearmanr
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    space = yaml.safe_load(open(os.path.join(HERE, 'search_space.yaml')))
    rows = []
    for n in NS:
        db = os.path.join(OPT, f'n{n}_joint.db')
        if not os.path.exists(db):
            continue
        store = f'sqlite:///{db}'
        names = [s.study_name for s in optuna.get_all_study_summaries(store)]
        for block, keys in space['blocks'].items():
            pts = defaultdict(list)
            for sn in names:
                if not sn.endswith('_' + block):
                    continue
                for t in optuna.load_study(study_name=sn, storage=store).trials:
                    if t.state == optuna.trial.TrialState.COMPLETE and 'params' in t.user_attrs:
                        for k in keys:
                            pts[k].append((float(t.user_attrs['params'][k]), t.value))
            for k in keys:
                v = pts.get(k, [])
                if len(v) < 6:
                    continue
                rho, p = spearmanr([a for a, _ in v], [b for _, b in v])
                rows.append({'N': n, 'block': block, 'param': k, 'n_cand': len(v),
                             'rho': float(rho) if rho == rho else None,
                             'p': float(p) if p == p else None,
                             'identified': bool(p == p and p < 0.05)})
    return rows


def params_vs_n(out, plt, ident, md):
    space = yaml.safe_load(open(os.path.join(HERE, 'search_space.yaml')))
    import swarm_config
    D = swarm_config.DEFAULTS
    finals = {n: state(n)['incumbent'] for n in NS if state(n) and state(n)['step'] >= 10}
    if not finals:
        return
    idf = {(r['N'], r['param']): r['identified'] for r in ident}
    keys = [k for b in space['order'] for k in space['blocks'][b]]
    cols = 5
    rows_ = math.ceil(len(keys) / cols)
    fig, axs = plt.subplots(rows_, cols, figsize=(11, 2.0 * rows_))
    rng = {}
    for b in space['blocks'].values():
        for k, s in b.items():
            if 'delta_of' in s:
                base = space['blocks'][[bb for bb, v in space['blocks'].items() if s['delta_of'] in v][0]][s['delta_of']]
                rng[k] = (base.get('low', 0) + s['low'], min(base.get('high', 1) + s['high'], s.get('cap', 1e9)))
            else:
                rng[k] = (s['low'], s['high'])
    for ax, k in zip(axs.flat, keys):
        ns = sorted(finals)
        for n in ns:
            filled = idf.get((n, k), False)
            ax.plot([n], [finals[n][k]], 'o', ms=6, color=NCOL[n],
                    mfc=NCOL[n] if filled else 'white', mew=1.5)
        ax.axhline(D[k], color=GREY, lw=1, ls='--')
        ax.set_ylim(*rng[k]); ax.set_xticks(NS); ax.set_xlim(2.5, 8.5)
        ax.set_title(k, fontsize=7.5, loc='left'); ax.tick_params(labelsize=6.5)
    for ax in list(axs.flat)[len(keys):]:
        ax.axis('off')
    fig.suptitle('Tuned value per N within its search range (dashed = default; filled = identified, '
                 'p<0.05; hollow = weakly determined)', x=0.01, ha='left', fontsize=9.5)
    fig.tight_layout(); save(fig, out, 'params_vs_n'); plt.close(fig)
    ids = Counter((r['N'], r['identified']) for r in ident)
    md.append('## Parameter identification\n\n' + '\n'.join(
        f'- N={n}: {ids[(n, True)]} of {ids[(n, True)] + ids[(n, False)]} parameters identified (p<0.05)'
        for n in NS if ids[(n, True)] + ids[(n, False)])
        + '\n\nCaution: ~25 tests per N at p<0.05 -> ~1.25 false positives expected by chance; '
          '16 candidates per parameter (8 at an unfinished N). Read "not identified" as '
          '"the cost is flat in this direction at this N", not as proof of no effect.')


def coupling(out, md):
    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    keys = ['rho_engage', 'futility_enter', 'futility_exit', 'risk_trail_enter', 'risk_trail_exit']
    rows = []
    for n in NS:
        st = state(n)
        if not st or st['step'] < 7:
            continue
        store = f'sqlite:///{os.path.join(OPT, f"n{n}_joint.db")}'
        for cyc in (1, 2):
            h = [x for x in st['history'] if x.get('cycle') == cyc and x['block'] == 'hysteresis']
            if not h:
                continue
            adopted = h[0].get('adopted')
            p = (optuna.load_study(study_name=f'n{n}_joint_c{cyc}_hysteresis', storage=store)
                 .best_trial.user_attrs['params'] if adopted else None)
            rows.append({'N': n, 'cycle': cyc, 'adopted': adopted,
                         **({k: round(float(p[k]), 3) for k in keys} if p else {})})
    md.append('## Coupling: hysteresis after cycle 1 vs cycle 2\n\n'
              + md_table(rows, ['N', 'cycle', 'adopted'] + keys))
    return rows


def trial_records(n):
    """All final attempts + all attempts of the N's search campaigns."""
    finals, attempts = [], []
    for man in glob.glob(os.path.join(CAMP, 'opt', f'n{n}', f'n{n}_joint_*', 'manifest.jsonl')):
        latest = {}
        for line in open(man):
            r = json.loads(line)
            attempts.append(r)
            latest[r['id']] = r
        finals += list(latest.values())
    return finals, attempts


def collisions(out, plt, md):
    rows = []
    for n in NS:
        finals, attempts = trial_records(n)
        if not finals:
            continue
        ph, scored, fails, intercept = Counter(), 0, 0, 0
        for r in finals:
            if r.get('status') not in ('OK', 'FLIGHT_FAIL'):
                continue
            scored += 1
            res = json.load(open(os.path.join(r['dir'], 'trial_result.json')))
            if r['status'] == 'FLIGHT_FAIL':
                fails += 1
                for e in res.get('contacts') or []:
                    ph[e.get('phase', '?')] += 1
            intercept += bool(res.get('intercept_lost'))
        att = Counter(a['status'] for a in attempts if a['status'] != 'INTERRUPTED')
        unresolved = sum(1 for r in finals if r.get('final') and r['status'] in ('INVALID_SIM', 'INCOMPLETE', 'TIMEOUT'))
        rows.append({'N': n, 'scored_trials': scored, 'flight_fail': fails,
                     'fail_rate': fails / scored if scored else None,
                     'contacts_patrol': ph['patrol'], 'contacts_engaged': ph['engaged'],
                     'drone_lost_at_intercept': intercept,
                     'attempts': sum(att.values()), 'sim_faults': att['INVALID_SIM'] + att['INCOMPLETE'] + att['TIMEOUT'],
                     'sim_fault_rate': (att['INVALID_SIM'] + att['INCOMPLETE'] + att['TIMEOUT']) / max(1, sum(att.values())),
                     'unresolved': unresolved})
    if not rows:
        return rows
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 2.8))
    ns = [r['N'] for r in rows]
    axs[0].bar(ns, [100 * r['fail_rate'] for r in rows], 0.6, color=[NCOL[n] for n in ns])
    for r in rows:
        axs[0].text(r['N'], 100 * r['fail_rate'], f"{100 * r['fail_rate']:.1f}%", ha='center', va='bottom', fontsize=7.5)
    axs[0].set_title('Trials ending in a swarm collision (%)', loc='left', fontsize=9)
    # per 100 scored trials, so N values with different trial counts compare
    pa = [100 * r['contacts_patrol'] / r['scored_trials'] for r in rows]
    en = [100 * r['contacts_engaged'] / r['scored_trials'] for r in rows]
    axs[1].bar(ns, en, 0.6, color='#2a78d6', label='during engagement')
    axs[1].bar(ns, pa, 0.6, bottom=en, color='#eb6834', label='during patrol', edgecolor='white', linewidth=1)
    axs[1].set_title('Contact episodes per 100 trials, by phase', loc='left', fontsize=9)
    axs[1].legend(frameon=False, fontsize=7.5)
    for ax in axs:
        ax.set_xticks(ns); ax.set_xlabel('swarm size N'); ax.grid(axis='x', visible=False)
    fig.suptitle('Collisions vs swarm size — all search trials (guard and avoidance gains not tuned)',
                 x=0.01, ha='left', fontsize=9.5)
    fig.tight_layout(); save(fig, out, 'collisions_vs_n'); plt.close(fig)
    md.append('## Collisions and simulator health (search trials)\n\n' + md_table(
        rows, ['N', 'scored_trials', 'fail_rate', 'contacts_patrol', 'contacts_engaged',
               'drone_lost_at_intercept', 'sim_fault_rate', 'unresolved']))
    return rows


# ── validation side ───────────────────────────────────────────────────────

LABEL = re.compile(r'^v_n(\d+)_(.+?)_b\d{3}_e(\d)$')


def validation(out, plt, md, camp):
    path = os.path.join(CAMP, camp)
    if not os.path.isdir(path):
        md.append(f'## Validation\n\n_not flown yet ({camp})_')
        return []
    W = costmod.load_weights()
    groups = defaultdict(list)
    for meta, res in costmod.load_trials(path):
        m = LABEL.match(meta.get('id', ''))
        if m:
            n, label, enemy = int(m.group(1)), m.group(2), int(m.group(3))
        else:                       # older campaigns (e.g. validation_v1): all defaults
            n, label, enemy = res.get('n'), 'default', int(meta.get('enemy', 2))
        groups[(n, label)].append((enemy, costmod.score(res, W)))
    rows = []
    for (n, label), items in sorted(groups.items()):
        valid = [s for _, s in items if s['cost'] is not None]
        c = [s['cost'] for s in valid]
        mean = sum(c) / len(c) if c else None
        se = math.sqrt(sum((x - mean) ** 2 for x in c) / (len(c) - 1) / len(c)) if len(c) > 1 else None
        ok = [s for s in valid if s['status'] == 'OK']
        row = {'N': n, 'config': label, 'trials': len(items), 'scored': len(valid), 'cost': mean, 'se': se,
               'kill_rate': sum(s['kill'] for s in valid) / len(valid) if valid else None,
               'fail_rate': sum(s['status'] == 'FLIGHT_FAIL' for s in valid) / len(valid) if valid else None}
        for o in costmod.OBJECTIVES:
            v = [s['objectives'][o] for s in ok if s['objectives'][o] is not None]
            row[o] = sum(v) / len(v) if v else None
        for e in sorted({e for e, _ in items}):
            ve = [s for ee, s in items if ee == e and s['cost'] is not None]
            row[f'kill_{ENEMY.get(e, e).split()[0]}'] = sum(s['kill'] for s in ve) / len(ve) if ve else None
        rows.append(row)
    md.append(f'## Validation ({camp}, held-out)\n\n' + md_table(
        rows, ['N', 'config', 'scored', 'cost', 'se', 'kill_rate', 'fail_rate',
               'capability', 'resource', 'recoverability', 'avoidance']))
    # headline figure: cost per N, one dot per config, +-1 se
    fig, ax = plt.subplots(figsize=(6.4, 3.2))
    confs = list(dict.fromkeys(r['config'] for r in rows))
    ccol = {'default': GREY, 'final': '#2a78d6', 'c2_transition': '#1baf7a', 'isolated': '#eb6834'}
    for i, cf in enumerate(confs):
        rr = [r for r in rows if r['config'] == cf and r['cost'] is not None]
        xs = [r['N'] + (i - (len(confs) - 1) / 2) * 0.18 for r in rr]
        ax.errorbar(xs, [r['cost'] for r in rr], yerr=[r['se'] or 0 for r in rr], fmt='o', ms=6,
                    color=ccol.get(cf, INK), capsize=3, lw=1.2, label=cf)
    ax.set_xticks(NS); ax.set_xlabel('swarm size N'); ax.set_ylabel('mean trial cost ± SE (lower is better)')
    ax.legend(frameon=False, fontsize=8, ncol=len(confs), loc='upper left')
    ax.set_title('Held-out validation: defaults vs tuned, per swarm size', loc='left', fontsize=9.5)
    save(fig, out, 'validation_cost'); plt.close(fig)
    # Pareto panels (lower is better on every axis)
    fig, axs = plt.subplots(1, 3, figsize=(10, 3))
    for ax, o in zip(axs, ('resource', 'avoidance', 'recoverability')):
        for r in rows:
            if r['capability'] is None or r[o] is None:
                continue
            ax.plot(r[o], r['capability'], 'o' if r['config'] != 'default' else 's', ms=7,
                    color=NCOL.get(r['N'], INK), mfc=NCOL.get(r['N'], INK) if r['config'] != 'default' else 'white', mew=1.5)
            ax.annotate(f"{r['N']}{'' if r['config'] == 'final' else ' ' + r['config'][:4]}",
                        (r[o], r['capability']), fontsize=6.5, xytext=(4, 3), textcoords='offset points')
        ax.set_xlabel(f'{o} (lower is better)'); ax.set_ylabel('capability (lower is better)')
    fig.suptitle('Trade-offs per N and configuration (squares = defaults, dots = tuned)', x=0.01, ha='left', fontsize=9.5)
    fig.tight_layout(); save(fig, out, 'pareto'); plt.close(fig)
    return rows


def paired(out, md, camp):
    """Tuned minus default on the SAME held-out trials (common random numbers),
    so scenario difficulty cancels. Negative = tuned better. Reported for the
    full cost and for the soft cost (collisions scored at their soft value,
    i.e. what the tactic did, without the 1.5 crash penalty)."""
    import statistics as S
    path = os.path.join(CAMP, camp)
    if not os.path.isdir(path):
        return []
    W = costmod.load_weights()
    pat = re.compile(r'^v_n(\d+)_(.+?)_(b\d{3}_e\d)$')
    d = defaultdict(dict)
    for meta, res in costmod.load_trials(path):
        m = pat.match(meta.get('id', ''))
        if m:
            d[(int(m.group(1)), m.group(2))][m.group(3)] = costmod.score(res, W)
    rows = []
    pairs = [((n, lab), (n, 'default')) for (n, lab) in sorted(d) if lab != 'default']
    if (5, 'final') in d and (5, 'isolated') in d:
        pairs.append(((5, 'final'), (5, 'isolated')))
    for a, b in pairs:
        if b not in d:
            continue
        row = {'N': a[0], 'compare': f'{a[1]} - {b[1]}'}
        for key in ('cost', 'soft_cost'):
            xs = [d[a][k][key] - d[b][k][key] for k in d[a]
                  if k in d[b] and d[a][k][key] is not None and d[b][k][key] is not None]
            if len(xs) > 1:
                m_, se = S.mean(xs), S.stdev(xs) / math.sqrt(len(xs))
                row.update({f'{key}_diff': m_, f'{key}_se': se, f'{key}_t': m_ / se if se else None, 'n': len(xs)})
        rows.append(row)
    md.append('## Paired comparison on the held-out trials (negative = first config better)\n\n' + md_table(
        rows, ['N', 'compare', 'n', 'cost_diff', 'cost_se', 'cost_t', 'soft_cost_diff', 'soft_cost_se', 'soft_cost_t']))
    return rows


def release_wrong_slot(trial_dir, n):
    """True if, at the first tick with every swarm drone moving, any drone's
    commanded velocity is > 2 m/s off the median (shared lead) velocity --
    i.e. it is heading for another drone's slot (F-21). None if not decidable."""
    import statistics as S
    ticks = defaultdict(dict)
    try:
        with open(os.path.join(trial_dir, 'setpoints.csv')) as fh:
            for row in csv.DictReader(fh):
                if row['vehicle'] != f'px4_{n}':
                    ticks[round(float(row['wall']), 1)][row['vehicle']] = (float(row['vx']), float(row['vy']))
    except (OSError, ValueError):
        return None
    for t in sorted(ticks):
        v = ticks[t]
        if len(v) == n and all(abs(a) + abs(b) > 1.0 for a, b in v.values()):
            mx = S.median(a for a, _ in v.values()); my = S.median(b for _, b in v.values())
            return any(((a - mx) ** 2 + (b - my) ** 2) ** 0.5 > 2.0 for a, b in v.values())
    return None


def f21(out, plt, md):
    """F-21 (stale patrol slot assignment at release) -- evidence and fix effect."""
    rows = []
    for n in NS:                                   # search trials (pre-fix)
        finals, _ = trial_records(n)
        k = w = pc = 0
        for r in finals:
            if r.get('status') not in ('OK', 'FLIGHT_FAIL'):
                continue
            ws = release_wrong_slot(r['dir'], n)
            if ws is None:
                continue
            k += 1; w += ws
            res = json.load(open(os.path.join(r['dir'], 'trial_result.json')))
            pc += any(e.get('phase') == 'patrol' for e in res.get('contacts') or [])
        if k:
            rows.append({'N': n, 'source': 'search (pre-fix)', 'trials': k, 'wrong_slot_rate': w / k,
                         'patrol_contact_trials': pc})
    W = costmod.load_weights()
    cmp_rows = []
    for camp, label in (('validation_opt', 'pre-fix'), ('f21_check', 'fix part 1'), ('f21_check2', 'full fix')):
        path = os.path.join(CAMP, camp)
        if not os.path.isdir(path):
            continue
        for n in (6, 8):
            items = [(meta, res) for meta, res in costmod.load_trials(path)
                     if re.match(rf'^v_n{n}_default_', meta.get('id', ''))]
            if not items:
                continue
            sc = [costmod.score(res, W) for _, res in items]
            ws = [release_wrong_slot(res['run_dir'], n) for _, res in items]
            cmp_rows.append({'N': n, 'code': label, 'trials': len(items),
                             'cost': sum(x['cost'] for x in sc if x['cost'] is not None) / max(1, sum(x['cost'] is not None for x in sc)),
                             'kills': sum(x['kill'] for x in sc),
                             'flight_fails': sum(x['status'] == 'FLIGHT_FAIL' for x in sc),
                             'patrol_contact_trials': sum(any(e.get('phase') == 'patrol' for e in r.get('contacts') or []) for _, r in items),
                             'engaged_contact_trials': sum(any(e.get('phase') != 'patrol' for e in r.get('contacts') or []) for _, r in items),
                             'wrong_slot_at_release': sum(bool(x) for x in ws)})
    md.append('## F-21: stale patrol slot assignment at release\n\nSearch trials (all pre-fix):\n\n'
              + md_table(rows, ['N', 'trials', 'wrong_slot_rate', 'patrol_contact_trials'])
              + '\n\nSame 16 held-out default trials per N, before / after the fix:\n\n'
              + md_table(cmp_rows, ['N', 'code', 'trials', 'cost', 'kills', 'flight_fails',
                                    'patrol_contact_trials', 'engaged_contact_trials', 'wrong_slot_at_release']))
    if rows:
        fig, ax = plt.subplots(figsize=(4.6, 2.8))
        ns = [r['N'] for r in rows]
        ax.bar(ns, [100 * r['wrong_slot_rate'] for r in rows], 0.6, color=[NCOL[n] for n in ns])
        for r in rows:
            lab = f"{100 * r['wrong_slot_rate']:.0f}%" + (f"\n{r['patrol_contact_trials']} contact" + ("s" if r['patrol_contact_trials'] > 1 else "") if r['patrol_contact_trials'] else '')
            ax.text(r['N'], 100 * r['wrong_slot_rate'] + 0.8, lab, ha='center', va='bottom', fontsize=7)
        ax.set_xticks(ns); ax.set_xlabel('swarm size N'); ax.grid(axis='x', visible=False)
        ax.set_ylim(0, 60)
        ax.set_title('F-21: trials with a drone sent to a wrong slot at release (%)', loc='left', fontsize=9)
        save(fig, out, 'f21_wrong_slot'); plt.close(fig)
    return rows, cmp_rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=os.path.join(HERE, 'results', 'phase4'))
    ap.add_argument('--validation', default='validation_opt', help='campaign name under runs/campaigns')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    plt = plt_setup()
    md = ['# Phase 4 analysis (generated by analyze_phase4.py)\n']
    write_csv(os.path.join(a.out, 'progress.csv'), progress(a.out, plt, md))
    ident = identification(a.out, md)
    write_csv(os.path.join(a.out, 'identification.csv'), ident)
    params_vs_n(a.out, plt, ident, md)
    write_csv(os.path.join(a.out, 'coupling.csv'), coupling(a.out, md))
    write_csv(os.path.join(a.out, 'health.csv'), collisions(a.out, plt, md))
    val = validation(a.out, plt, md, a.validation)
    write_csv(os.path.join(a.out, 'validation.csv'), val)
    write_csv(os.path.join(a.out, 'paired.csv'), paired(a.out, md, a.validation))
    r1, r2 = f21(a.out, plt, md)
    write_csv(os.path.join(a.out, 'f21_search.csv'), r1)
    write_csv(os.path.join(a.out, 'f21_fix.csv'), r2)
    open(os.path.join(a.out, 'summary.md'), 'w').write('\n\n'.join(md) + '\n')
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
