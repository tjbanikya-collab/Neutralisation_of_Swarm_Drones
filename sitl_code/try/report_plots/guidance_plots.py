"""Figures for Chapter 5 (Guidance Laws) and Chapter 6 (Algorithm).
Every command below comes from the real flight-code functions in sitl_code/try
(PP_FF, Deviated_Pursuit, Neutralization_Behaviour, role_allocation). The
vehicles are moved with a simple kinematic integrator (velocity follows the
command with a first-order lag), so these are ILLUSTRATIONS of the laws, not
evidence of performance -- performance numbers come only from the SITL runs."""
import os, sys, shutil
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import PP_FF, Deviated_Pursuit, Neutralization_Behaviour as NB, role_allocation, patrol_behaviour, swarm_config
P = swarm_config.load()
R5 = '/home/tanjoy/Desktop/MTP/MTP_Report/Chapters/Chapter_5/figures'
R6 = '/home/tanjoy/Desktop/MTP/MTP_Report/Chapters/Chapter_6/figures'
plt.rcParams.update({'font.size': 9, 'axes.grid': True, 'grid.alpha': 0.3, 'savefig.bbox': 'tight'})
C = ['#1f77b4', '#2ca02c', '#9467bd', '#ff7f0e', '#8c564b']
DT, TAU, VMAX = 0.1, 0.6, 10.0

def save(fig, name, out):
    p = os.path.join(HERE, name); fig.savefig(p); plt.close(fig); os.makedirs(out, exist_ok=True); shutil.copy(p, out)

def step(pos, vel, cmd):
    vel = vel + (cmd - vel) * DT / TAU
    return pos + vel * DT, vel

# 1. pure pursuit against a straight-line target at several speed ratios
fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.9))
for k, ratio in enumerate([0.3, 0.8, 1.0]):
    pe = np.array([30.0, 0.0]); ve = np.array([0.0, 1.0]) * VMAX * ratio
    pi = np.zeros(2); vi = np.zeros(2); traj = []; gaps = []
    for n in range(400):
        cmd = PP_FF.f_pure_pursuit(pi, pe, VMAX)
        pi, vi = step(pi, vi, cmd); pe = pe + ve * DT
        traj.append(pi.copy()); gaps.append(np.linalg.norm(pe - pi))
        if gaps[-1] < P.rho_kill: break
    traj = np.array(traj)
    ax[0].plot(traj[:, 0], traj[:, 1], color=C[k], label=f'$v_T/v_P$ = {ratio}')
    ax[1].plot(np.arange(len(gaps)) * DT, gaps, color=C[k])
ax[0].plot([30, 30], [0, 400 * DT * VMAX], 'r:', lw=0.8, label='target line')
ax[0].set_xlim(-5, 40); ax[0].set_ylim(-5, 60); ax[0].set_aspect('equal'); ax[0].legend(fontsize=7); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
ax[0].set_title('(a) pursuit curves', fontsize=9)
ax[1].axhline(P.rho_kill, color='gray', ls=':'); ax[1].set_xlabel('t [s]'); ax[1].set_ylabel('range to target [m]'); ax[1].set_title('(b) range', fontsize=9)
save(fig, 'pp_tailchase.pdf', R5)

# 2. deviated pursuit paths toward a stationary target (feint_lioness = DPP at fixed offset)
fig, ax = plt.subplots(figsize=(3.6, 3.2))
tgt = np.array([0.0, 40.0])
for k, a in enumerate([0, 15, 30, 65]):
    for s in ([1] if a == 0 else [1, -1]):
        pi = np.zeros(2); vi = np.zeros(2); tr = [pi.copy()]
        for n in range(150):
            cmd = PP_FF.feint_lioness(pi, tgt, VMAX, np.deg2rad(s * a), close_radius=P.rho_kill)
            pi, vi = step(pi, vi, cmd); tr.append(pi.copy())
            if np.linalg.norm(tgt - pi) < P.rho_kill: break
        tr = np.array(tr); ax.plot(tr[:, 0], tr[:, 1], color=C[k], label=f'$\\alpha_0$ = {a}°' if s == 1 else None)
ax.plot(*tgt, 'r*', ms=10); ax.plot(0, 0, 'ko', ms=4); ax.set_aspect('equal'); ax.legend(fontsize=7); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
save(fig, 'dpp_offsets.pdf', R5)

# 3. DP mode: cut-off points and the heading jump at the DP -> direct switch
fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.0))
pe = np.array([0.0, 0.0]); ve = np.array([6.0, 2.0])
pos = {0: np.array([-40.0, -5.0]), 1: np.array([-35.0, 15.0]), 2: np.array([-38.0, -22.0])}
dp = np.column_stack([pos[i] for i in range(3)])
sub, side = role_allocation.assign_attacker_subroles(dp, [0, 1, 2], pe)
rc = float(np.clip(P.rho_det_max * P.cutoff_radius_scale, P.cutoff_radius_min, P.cutoff_radius_max))
pts = Deviated_Pursuit.assign_cutoff_bearings([0, 1, 2], pe, ve, sub, side, cutoff_radius=rc)
th = np.linspace(0, 2 * np.pi, 200); ax[0].plot(rc * np.cos(th), rc * np.sin(th), 'k:', lw=0.7)
ax[0].arrow(0, 0, ve[0] * 2, ve[1] * 2, head_width=1.2, color='r'); ax[0].plot(0, 0, 'r*', ms=10, label='intruder')
for i in range(3):
    ax[0].plot(*pos[i], 'o', color=C[i]); ax[0].plot(*pts[i], 'x', color=C[i], ms=8, mew=2)
    ax[0].annotate(sub[i], pos[i] + np.array([1, 1.5]), fontsize=7, color=C[i])
    ax[0].plot([pos[i][0], pts[i][0]], [pos[i][1], pts[i][1]], color=C[i], ls='--', lw=0.6)
ax[0].set_aspect('equal'); ax[0].set_title(f'(a) cut-off points, $r_c$ = {rc:.0f} m', fontsize=9); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]'); ax[0].legend(fontsize=7)
# heading history for the wing flying to its cut-off point
pe2 = pe.copy(); pi = pos[0].copy(); vi = np.zeros(2); hd = []; tt = []
for n in range(200):
    p_now = Deviated_Pursuit.assign_cutoff_bearings([0, 1, 2], pe2, ve, sub, side, cutoff_radius=rc)[0]
    cmd = NB.interception_dp(pi, pe2, p_now, P)
    hd.append(np.degrees(np.arctan2(cmd[1], cmd[0]))); tt.append(n * DT)
    pi, vi = step(pi, vi, cmd); pe2 = pe2 + ve * DT
    if np.linalg.norm(pe2 - pi) < P.rho_kill: break
hd = np.array(hd); jumps = np.abs((np.diff(hd) + 180) % 360 - 180)
ax[1].plot(tt, hd, 'k'); ax[1].set_xlabel('t [s]'); ax[1].set_ylabel('commanded heading [deg]'); ax[1].set_title(f'(b) wing heading, largest jump {jumps.max():.0f}° in one tick', fontsize=9)
save(fig, 'dp_cutoff.pdf', R5)
print('cutoff radius', rc, 'subroles', sub, side, 'max heading jump', jumps.max())

# 4. feints: wavy and fake-return against a target moving at 3 m/s
fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.0))
for k, (name, fn) in enumerate([('wavy (bee)', 'wavy'), ('fake-return (wolf)', 'ret')]):
    for idx in (2, 3):
        pe = np.array([60.0, 0.0]); ve = np.array([0.0, 3.0]); pi = np.array([0.0, -5.0 * (idx - 2.5)]); vi = np.zeros(2); tr = []; et = []; rng = []
        for n in range(300):
            t = n * DT
            if fn == 'wavy': cmd = PP_FF.feint_wavy(pi, pe, VMAX, t, idx, 5, close_radius=P.rho_kill)
            else: cmd = PP_FF.feint_return(pi, pe, VMAX, t, idx, 5, close_radius=P.rho_kill)
            pi, vi = step(pi, vi, cmd); pe = pe + ve * DT; tr.append(pi.copy()); et.append(pe.copy()); rng.append(np.linalg.norm(pe - pi))
            if rng[-1] < P.rho_kill: break
        tr = np.array(tr); et = np.array(et)
        ax[k].plot(tr[:, 0], tr[:, 1], color=C[idx], label=f'drone index {idx}, caught at {len(tr)*DT:.1f} s')
    ax[k].plot(et[:, 0], et[:, 1], 'r', lw=1, label='target (3 m/s)')
    ax[k].set_aspect('equal'); ax[k].legend(fontsize=6.5, loc='upper left'); ax[k].set_title('(%s) %s' % ('ab'[k], name), fontsize=9); ax[k].set_xlabel('x [m]')
ax[0].set_ylabel('y [m]')
save(fig, 'feints.pdf', R5)

# 5. wing blocking: stations and the inward speed cap, kinematic illustration
NB.reset_pre_attack()
pe = np.array([0.0, 0.0]); ve = np.array([2.0, 0.5])
dp = np.array([[-45.0, -40.0, -42.0], [0.0, 18.0, -16.0]])
fig, ax = plt.subplots(1, 2, figsize=(7.2, 3.2))
vel = np.zeros_like(dp); hist = [dp.copy()]; ehist = [pe.copy()]; phase = []
for n in range(250):
    out = NB._block_guidance(dp, pe, ve, 0, [1, 2], P, n * DT)
    for i in range(3):
        vel[:, i] = vel[:, i] + (out[i] - vel[:, i]) * DT / TAU; dp[:, i] = dp[:, i] + vel[:, i] * DT
    pe = pe + ve * DT; hist.append(dp.copy()); ehist.append(pe.copy()); phase.append(NB.get_block_phase()[0])
    if np.min(np.linalg.norm(dp - pe[:, None], axis=0)) < P.rho_kill: break
hist = np.array(hist); ehist = np.array(ehist)
names = ['main', 'wing', 'wing']
kc = phase.index('close') if 'close' in phase else len(phase) - 1
for i in range(3):
    ax[0].plot(hist[:kc + 1, 0, i], hist[:kc + 1, 1, i], color=C[i], label=names[i] if i < 2 else None)
    ax[0].plot(hist[kc:, 0, i], hist[kc:, 1, i], color=C[i], ls='--')
ax[0].plot(ehist[:, 0], ehist[:, 1], 'r', label='intruder')
cen = ehist[kc] + ve * 1.5
ax[0].plot(cen[0] + P.block_standoff * np.cos(th), cen[1] + P.block_standoff * np.sin(th), 'k:', lw=0.7, label=f'standoff {P.block_standoff:.0f} m')
ax[0].set_aspect('equal'); ax[0].legend(fontsize=6.5, loc='lower right'); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
ax[0].set_title('(a) position (solid), then close (dashed)', fontsize=9)
rr = np.linspace(0, 60, 300); a, lag = P.block_brake_accel, 0.6
room = np.maximum(rr - P.block_standoff, 0); vallow = a * (-lag + np.sqrt(lag * lag + 2 * room / a))
ax[1].plot(rr, np.minimum(vallow, VMAX), 'k'); ax[1].axvline(P.block_standoff, color='gray', ls=':')
ax[1].set_xlabel('range to lead point r [m]'); ax[1].set_ylabel('allowed inward speed [m/s]'); ax[1].set_title('(b) inward speed cap', fontsize=9)
save(fig, 'wing_blocking.pdf', R5)
print('block close at tick', kc, 'reason', NB.get_block_phase())

# 6. Algorithm chapter: futility progress term and risk_trail band (current definitions)
fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.7))
d = np.linspace(0, 120, 300)
for k, closing in enumerate([2.0, 0.0, -2.0]):
    prog = np.clip(0.5 - closing / (2 * P.futility_closing_ref), 0, 1)
    F = 0.5 * np.minimum(d / P.futility_dist_scale, 1) + 0.4 * prog
    ax[0].plot(d, F, color=C[k], label=f'nearest gap closing at {closing:+.0f} m/s')
ax[0].axhline(P.futility_enter, color='#ff7f0e', ls='--', lw=0.8, label='enter < 0.7'); ax[0].axhline(P.futility_exit, color='#d62728', ls='--', lw=0.8, label='exit > 0.8')
ax[0].set_xlabel('intruder range from centroid [m]'); ax[0].set_ylabel('futility'); ax[0].legend(fontsize=6.3); ax[0].set_title('(a) futility', fontsize=9)
dm = np.linspace(0, 120, 300)
ax[1].plot(dm, np.clip((dm - 15) / 45, 0, 1), color='gray', ls='--', label='before rework: 15-60 m')
ax[1].plot(dm, np.clip((dm - 15) / 85, 0, 1), 'k', label='current: 15-100 m')
ax[1].axhline(0.5, color='#ff7f0e', ls=':', lw=0.8); ax[1].axhline(0.85, color='#d62728', ls=':', lw=0.8)
ax[1].set_xlabel(r'$d_{max}$ [m]'); ax[1].set_ylabel('risk_trail'); ax[1].legend(fontsize=6.5); ax[1].set_title('(b) risk_trail', fontsize=9)
save(fig, 'futility_risk.pdf', R6)
