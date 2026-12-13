"""Figures for Chapter 2 (Low Fidelity Mission), drawn from the .npz logs
written by run_code1.py and run_code2.py in this folder.
Saves PDFs here and copies them into the report's Chapter_2/figures."""
import os, shutil
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = '/home/tanjoy/Desktop/MTP/MTP_Report/Chapters/Chapter_2/figures'
plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.3, 'savefig.bbox': 'tight'})
DC = ['#1f77b4', '#2ca02c', '#9467bd', '#ff7f0e']
ROLE = {0: 'transit', 1: 'hunt', 2: 'comms', 3: 'anchor'}

def save(fig, name):
    p = os.path.join(HERE, name); fig.savefig(p); plt.close(fig)
    os.makedirs(OUT, exist_ok=True); shutil.copy(p, OUT)

# --- code1: trajectories (80 s) and drift (400 s)
r = np.load(os.path.join(HERE, 'code1_run_80s.npz')); rl = np.load(os.path.join(HERE, 'code1_run_400s.npz'))
fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.0))
for i in range(4):
    ax[0].plot(r['d'][:, 0, i], r['d'][:, 1, i], color=DC[i], lw=1, label=f'D{i}')
    ax[0].plot(*r['d'][0, :, i], 'o', color=DC[i], ms=4)
ax[0].plot(r['e'][:, 0], r['e'][:, 1], 'r', lw=1.4, label='intruder')
ax[0].plot(*r['wp'], 'kx--', lw=0.6, ms=5, alpha=0.6, label='intruder waypoints')
ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]'); ax[0].set_aspect('equal'); ax[0].legend(fontsize=6.5, loc='lower left')
ax[0].set_title('(a) paths, first 80 s', fontsize=9)
cen = rl['d'].mean(axis=2); drift = np.linalg.norm(cen - cen[0], axis=1)
gap = np.linalg.norm(rl['d'] - rl['e'][:, :, None], axis=1)
ax[1].plot(rl['t'], drift, 'k', lw=1.2, label='centroid drift from start')
ax[1].plot(rl['t'], gap.max(axis=1), color='#d62728', lw=0.8, label='farthest drone to intruder')
ax[1].axhline(5.0, color='gray', ls=':', lw=1, label=r'$\rho_{atk}$ = 5 m')
ax[1].set_xlabel('t [s]'); ax[1].set_ylabel('distance [m]'); ax[1].legend(fontsize=6.5, loc='upper left')
ax[1].set_title('(b) 400 s run', fontsize=9)
save(fig, 'code1_divergence.pdf')

def runplot(name, seed, title):
    r = np.load(os.path.join(HERE, f'{name}_seed{seed}.npz'))
    W = r['wp']; t = r['t']; kt = float(r['kill_t'])
    eng = (r['roles'] != 0).any(axis=1)
    fig, ax = plt.subplots(1, 2, figsize=(7.4, 3.1), gridspec_kw={'width_ratios': [1.15, 1]})
    cx = np.append(W[0], W[0, 0]); cy = np.append(W[1], W[1, 0])
    ax[0].plot(cx, cy, 'k--', lw=0.7, alpha=0.5, label='patrol loop')
    ax[0].plot(W[0], W[1], 'ks', ms=3)
    for i in range(4):
        ax[0].plot(r['d'][:, 0, i], r['d'][:, 1, i], color=DC[i], lw=0.6, alpha=0.8)
    ax[0].plot(r['e'][:, 0], r['e'][:, 1], 'r', lw=0.9, label='intruder')
    ec = r['d'].mean(axis=2)
    ax[0].plot(np.where(eng, ec[:, 0], np.nan), np.where(eng, ec[:, 1], np.nan), color='orange', lw=2.2, alpha=0.8, label='swarm engaged')
    if kt > 0:
        k = np.searchsorted(t, kt); ax[0].plot(*r['e'][k], 'r*', ms=11, label=f'neutralised, t = {kt:.0f} s')
    ax[0].set_aspect('equal'); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]'); ax[0].legend(fontsize=6.3, loc='lower left')
    ax[0].set_title('(a) paths', fontsize=9)
    ax[1].plot(t, r['risk'], 'k', lw=1, label='risk_trail')
    ax[1].axhline(0.5, color='#ff7f0e', ls='--', lw=0.8, label='0.5: 2 hunt, comms, anchor')
    ax[1].axhline(0.85, color='#d62728', ls='--', lw=0.8, label='0.85: back to patrol')
    nh = (r['roles'] == 1).sum(axis=1)
    a2 = ax[1].twinx(); a2.step(t, nh, color='#1f77b4', lw=0.7, alpha=0.6, where='post'); a2.set_ylabel('hunting drones', color='#1f77b4'); a2.set_ylim(-0.2, 4.5); a2.grid(False)
    if kt > 0: ax[1].axvline(kt, color='r', lw=0.8, ls=':')
    ax[1].set_ylim(-0.03, 1.05); ax[1].set_xlabel('t [s]'); ax[1].legend(fontsize=6.3, loc='upper left'); ax[1].set_title('(b) ' + title, fontsize=9)
    save(fig, f'{name}_seed{seed}.pdf')

runplot('code2b', 3, 'code2b, seed 3')
runplot('codeD1', 1, 'codeD1, seed 1')
runplot('codeD1', 3, 'codeD1, seed 3')

# leash function used by both iterations
d = np.linspace(0, 60, 400); risk = np.clip((d - 15) / 35, 0, 1)
fig, ax = plt.subplots(figsize=(3.4, 2.3))
ax.plot(d, risk, 'k'); ax.axhline(0.5, color='#ff7f0e', ls='--', lw=0.8); ax.axhline(0.85, color='#d62728', ls='--', lw=0.8)
ax.set_xlabel(r'largest deviation from current leg, $d_{max}$ [m]'); ax.set_ylabel('risk_trail')
save(fig, 'risk_trail_lowfi.pdf')

# summary table
rows = []
for name in ('code2b', 'codeD1'):
    for s in range(1, 6):
        r = np.load(os.path.join(HERE, f'{name}_seed{s}.npz'))
        eng = (r['roles'] != 0).any(axis=1).astype(int)
        n_eng = int((np.diff(eng) == 1).sum() + eng[0])
        rows.append((name, s, float(r['kill_t']), float(r['risk'].max()), n_eng))
with open(os.path.join(HERE, 'lowfi_summary.txt'), 'w') as f:
    for row in rows: f.write('%s seed %d kill_t %.1f max_risk %.2f engagements %d\n' % row)
print(open(os.path.join(HERE, 'lowfi_summary.txt')).read())
