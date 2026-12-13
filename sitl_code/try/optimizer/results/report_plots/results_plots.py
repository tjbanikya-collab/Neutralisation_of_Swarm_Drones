"""Figures and tables for Chapter 8 (Results), drawn only from recorded SITL
data under optimizer/runs (manifests, trial_result.json, groundtruth.csv,
swarm_node.log) and the analysis CSVs in ../phase4.
Part 1: kill rate vs N, tuned parameters grouped by search block.
Part 2: the N=4 and N=5 'optimal' parameter sets (sitl_code/optimal_*_run):
every trial flown with exactly those values, plus trajectory plots."""
import os, glob, json, re, csv, shutil, math
import numpy as np, yaml
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
OPT = os.path.abspath(os.path.join(HERE, '..', '..'))
CAMP = os.path.join(OPT, 'runs', 'campaigns')
SIT = os.path.abspath(os.path.join(OPT, '..', '..'))
OUT = '/home/tanjoy/Desktop/MTP/MTP_Report/Chapters/Chapter_8/figures'
os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.3, 'savefig.bbox': 'tight'})
NS = [3, 4, 5, 6, 8]
NCOL = {3: '#1f77b4', 4: '#2ca02c', 5: '#d62728', 6: '#9467bd', 8: '#ff7f0e'}
import sys; sys.path.insert(0, os.path.join(SIT, 'try'))
import swarm_config; D = swarm_config.DEFAULTS
from patrol_behaviour import SWARM_CHECKPOINTS as WP

def save(fig, name):
    p = os.path.join(HERE, name); fig.savefig(p); plt.close(fig); shutil.copy(p, OUT)

def wilson(k, n, z=1.96):
    if n == 0: return 0, 0, 0
    p = k / n; d = 1 + z * z / n; c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, c - h, c + h

# ---------- Part 1a: kill rate vs N
search = {}
for n in NS:
    k = m = 0; e2k = []
    for man in glob.glob(os.path.join(CAMP, 'opt', f'n{n}', f'n{n}_joint_*', 'manifest.jsonl')):
        latest = {}
        for line in open(man):
            r = json.loads(line); latest[r['id']] = r
        for r in latest.values():
            s = r.get('summary') or {}
            if r.get('status') not in ('OK', 'FLIGHT_FAIL'): continue
            m += 1
            if s.get('kill_s') is not None:
                k += 1
                if s.get('engage_to_kill_s') is not None: e2k.append(s['engage_to_kill_s'])
    search[n] = (k, m, float(np.median(e2k)) if e2k else float('nan'))
val = {}
for r in csv.DictReader(open(os.path.join(OPT, 'results', 'phase4', 'validation.csv'))):
    val[(int(r['N']), r['config'])] = (round(float(r['kill_rate']) * int(r['scored'])), int(r['scored']))
v1 = {3: 4, 4: 4, 5: 3, 6: 8, 8: 7}   # validation_v1 (pre-rework defaults), 16 trials each, RESULTS.md 2b
fig, ax = plt.subplots(1, 2, figsize=(7.4, 3.0))
off = {'v1': -0.24, 'default': -0.08, 'final': 0.08, 'search': 0.24}
lab = {'v1': 'before rework (16 flights)', 'default': 'reworked defaults, held-out (16)', 'final': 'tuned, held-out (16)', 'search': 'all search flights (~770)'}
col = {'v1': 'gray', 'default': 'k', 'final': '#1f77b4', 'search': '#ff7f0e'}
rows = []
for key in ('v1', 'default', 'final', 'search'):
    xs, ps, lo, hi = [], [], [], []
    for n in NS:
        kk, mm = (v1[n], 16) if key == 'v1' else (search[n][:2] if key == 'search' else val[(n, key)])
        p, a, b = wilson(kk, mm); xs.append(n + off[key]); ps.append(100 * p); lo.append(100 * (p - a)); hi.append(100 * (b - p))
        rows.append((key, n, kk, mm, 100 * p, 100 * a, 100 * b))
    ax[0].errorbar(xs, ps, yerr=[lo, hi], fmt='o', color=col[key], ms=4, capsize=2, lw=0.9, label=lab[key])
ax[0].set_xticks(NS); ax[0].set_xlabel('swarm size N'); ax[0].set_ylabel('flights ending in a kill [%]'); ax[0].set_ylim(0, 100); ax[0].legend(fontsize=6.3, loc='lower right')
ax[0].set_title('(a) kill rate (95% Wilson interval)', fontsize=9)
ax[1].plot(NS, [search[n][2] for n in NS], 'o-', color='#ff7f0e'); ax[1].set_xticks(NS); ax[1].set_xlabel('swarm size N'); ax[1].set_ylabel('median engage-to-kill [s]')
ax[1].set_title('(b) time to kill, search flights', fontsize=9)
save(fig, 'kill_rate_vs_n.pdf')
with open(os.path.join(HERE, 'kill_rate_vs_n.csv'), 'w') as f:
    f.write('set,N,kills,flights,pct,lo95,hi95\n'); [f.write('%s,%d,%d,%d,%.1f,%.1f,%.1f\n' % r) for r in rows]
    for n in NS: f.write('median_engage_to_kill,%d,%.1f\n' % (n, search[n][2]))

# ---------- Part 1b: tuned parameters per block
space = yaml.safe_load(open(os.path.join(OPT, 'search_space.yaml')))
ident = {(int(r['N']), r['param']): r['identified'] == 'True' for r in csv.DictReader(open(os.path.join(OPT, 'results', 'phase4', 'identification.csv')))}
finals = {n: json.load(open(os.path.join(OPT, 'runs', 'optuna', f'n{n}_joint_state.json')))['incumbent'] for n in NS}
rng = {}
for b in space['blocks'].values():
    for k, s in b.items():
        if 'delta_of' in s:
            base = [v for v in space['blocks'].values() if s['delta_of'] in v][0][s['delta_of']]
            rng[k] = (base.get('low', 0) + s['low'], min(base.get('high', 1) + s['high'], s.get('cap', 1e9)))
        else: rng[k] = (s['low'], s['high'])
for bname in space['order']:
    keys = list(space['blocks'][bname]); c = min(4, len(keys)); rr = math.ceil(len(keys) / c)
    fig, axs = plt.subplots(rr, c, figsize=(1.85 * c, 1.7 * rr), squeeze=False)
    for ax, k in zip(axs.flat, keys):
        for n in NS:
            f = ident.get((n, k), False)
            ax.plot([n], [finals[n][k]], 'o', ms=5, color=NCOL[n], mfc=NCOL[n] if f else 'white', mew=1.3)
        ax.axhline(D[k], color='gray', ls='--', lw=0.9); ax.set_ylim(*rng[k]); ax.set_xticks(NS); ax.set_xlim(2.5, 8.5)
        ax.set_title(k.replace('_', r'\_') if False else k, fontsize=7); ax.tick_params(labelsize=6)
    for ax in list(axs.flat)[len(keys):]: ax.axis('off')
    fig.tight_layout(); save(fig, f'params_{bname}.pdf')

# ---------- Part 2: optimal N=4 / N=5 runs
def timeline(log):
    ev, t0 = [], None
    for line in open(log, errors='replace'):
        m = re.search(r'\[(\d+\.\d+)\]', line)
        if not m: continue
        t = float(m.group(1)); t0 = t0 or t
        if 'Engaging enemy' in line: ev.append(('engage', t))
        elif 'Disengaged' in line:
            c = re.search(r'cause=(\w+)', line); ev.append(('return:' + (c.group(1) if c else '?'), t))
        elif 'NEUTRALIZED' in line: ev.append(('kill', t))
    return ev

def matched(folder):
    opt = yaml.safe_load(open(os.path.join(folder, 'optimal_params.yaml'))); tuned = yaml.safe_load(open(os.path.join(folder, 'tuned_values.yaml')))
    n = opt['num_drones']; out = []
    for tr in glob.glob(os.path.join(CAMP, '**', 'trial_result.json'), recursive=True):
        d = os.path.dirname(tr)
        try: spec = json.load(open(os.path.join(d, 'trial_spec.json'))); res = json.load(open(tr))
        except (OSError, ValueError): continue
        p = spec.get('params', {})
        if spec.get('n') != n or set(p) != set(tuned) or any(abs(float(p[k]) - float(tuned[k])) > 1e-9 for k in tuned): continue
        out.append((d, spec, res))
    return n, out

summ = []
for name in ('optimal_4_run', 'optimal_5_run'):
    n, trials = matched(os.path.join(SIT, name))
    by = {}
    for d, spec, res in trials:
        ev = res.get('events', {}); e = spec.get('enemy')
        st = res.get('status'); kill = ev.get('kill')
        by.setdefault(e, []).append(dict(status=st, kill=kill, e2k=ev.get('engage_to_kill_s'), eng=ev.get('engagements') or 0,
                                         ret=ev.get('disengagements') or 0, minsep=(res.get('min_separation') or {}).get('m'), d=d, spec=spec))
    for e in sorted(by) + ['all']:
        L = sum(by.values(), []) if e == 'all' else by[e]
        sc = [x for x in L if x['status'] in ('OK', 'FLIGHT_FAIL')]
        kills = [x for x in sc if x['kill']]
        summ.append(dict(N=n, enemy=e, flights=len(sc), kills=len(kills), fails=sum(x['status'] == 'FLIGHT_FAIL' for x in sc),
                         e2k=float(np.median([x['e2k'] for x in kills if x['e2k']])) if kills else float('nan'),
                         returns=float(np.mean([x['ret'] for x in sc])) if sc else float('nan'),
                         minsep=float(np.median([x['minsep'] for x in sc if x['minsep'] is not None])) if sc else float('nan')))
    # trajectory plots for the three recording scenarios
    sc_yaml = yaml.safe_load(open(os.path.join(SIT, name, 'scenarios.yaml')))
    picks = []
    for key in ('rec1_kill_go2', 'rec2_returns_go2', 'rec3_go3'):
        s = sc_yaml[key]
        cands = [(d, sp, r) for d, sp, r in trials if sp.get('enemy') == s['enemy'] and sp.get('seed') == s['seed']
                 and np.allclose(sp.get('enemy_spawn'), s['enemy_spawn'], atol=0.05) and r.get('status') == 'OK']
        # prefer the run with the most returns (shows the behaviour the scenario was chosen for)
        cands.sort(key=lambda c: -(c[2].get('events', {}).get('disengagements') or 0))
        if cands: picks.append((key, cands[0]))
    fig, axs = plt.subplots(1, len(picks), figsize=(2.6 * len(picks) + 0.6, 3.1))
    for ax, (key, (d, sp, res)) in zip(np.atleast_1d(axs), picks):
        gt = {}
        for row in csv.DictReader(open(os.path.join(d, 'groundtruth.csv'))):
            gt.setdefault(row['model'], []).append((float(row['wall']), float(row['x_east']), float(row['y_north'])))
        ev = timeline(os.path.join(d, 'swarm_node.log'))
        tk = [t for k, t in ev if k == 'kill']; tend = tk[0] if tk else 1e18
        cx = np.append(WP[0], WP[0, 0]); cy = np.append(WP[1], WP[1, 0]); ax.plot(cx, cy, 'k--', lw=0.6, alpha=0.5)
        for mdl, arr in sorted(gt.items()):
            a = np.array([x for x in arr if x[0] <= tend + 0.5])
            if len(a) == 0: continue
            idx = int(mdl.split('_')[1])
            if idx == n: ax.plot(a[:, 1], a[:, 2], 'r', lw=1.1)
            else: ax.plot(a[:, 1], a[:, 2], lw=0.6, alpha=0.85)
            if idx == n and tk: ax.plot(a[-1, 1], a[-1, 2], 'r*', ms=10)
        # mark the swarm centroid at each event
        sw = {m: np.array(v) for m, v in gt.items() if int(m.split('_')[1]) != n}
        for k, t in ev:
            pts = []
            for a in sw.values():
                j = np.searchsorted(a[:, 0], t); j = min(j, len(a) - 1); pts.append(a[j, 1:])
            c = np.mean(pts, axis=0)
            mk = {'engage': ('o', '#ff7f0e'), 'kill': ('*', 'r')}.get(k, ('s', '#1f77b4'))
            if k != 'kill': ax.plot(*c, mk[0], color=mk[1], ms=5, mec='k', mew=0.4)
        t0 = None
        for line in open(os.path.join(d, 'swarm_node.log'), errors='replace'):
            m = re.search(r'\[(\d+\.\d+)\]', line)
            if m: t0 = float(m.group(1)); break
        txt = ', '.join(f"{k.split(':')[0]} {t - t0:.0f}" for k, t in ev)
        ax.set_title(f"{key.split('_')[0]}: {txt}", fontsize=6.5); ax.set_aspect('equal'); ax.set_xlabel('East [m]')
        ax.tick_params(labelsize=7)
    np.atleast_1d(axs)[0].set_ylabel('North [m]')
    save(fig, f'traj_n{n}.pdf')
with open(os.path.join(HERE, 'optimal_runs_summary.csv'), 'w') as f:
    w = csv.DictWriter(f, list(summ[0])); w.writeheader(); [w.writerow(r) for r in summ]
for r in summ: print(r)
for n in NS: print('search', n, search[n])

# ---------- Part 2b: in-sample (search) vs held-out (validation) split for the optimal sets
with open(os.path.join(HERE, 'optimal_runs_split.csv'), 'w') as f:
    f.write('N,set,flights,kills,flight_fails,median_engage_to_kill,mean_returns\n')
    for name in ('optimal_4_run', 'optimal_5_run'):
        n, trials = matched(os.path.join(SIT, name))
        for lab, sel in (('search', lambda d: '/validation_opt/' not in d), ('held_out', lambda d: '/validation_opt/' in d)):
            sc = [(d, r) for d, s, r in trials if sel(d) and r.get('status') in ('OK', 'FLIGHT_FAIL')]
            ks = [r['events'].get('engage_to_kill_s') for d, r in sc if r.get('events', {}).get('kill')]
            row = (n, lab, len(sc), len(ks), sum(r['status'] == 'FLIGHT_FAIL' for d, r in sc),
                   float(np.median([k for k in ks if k])) if ks else float('nan'),
                   float(np.mean([r['events'].get('disengagements') or 0 for d, r in sc])))
            f.write('%d,%s,%d,%d,%d,%.1f,%.2f\n' % row); print(row)
