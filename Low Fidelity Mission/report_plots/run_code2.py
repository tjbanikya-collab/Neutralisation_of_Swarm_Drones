"""Headless re-run of code2b.py and codeD1.py (second iteration) for the report.
Uses the modules' own functions unchanged; only the main loop is repeated here
(without animation) so the states can be logged. Seeds are fixed so a run can
be repeated. Output: code2b_seed<k>.npz / codeD1_seed<k>.npz"""
import sys, os, random
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import code2b, codeD1

def run(mod, seed, T_MAX=400.0, after_kill=20.0):
    random.seed(seed)
    p = mod.Params(); p.SHOW_ANIM = False
    W = mod.SWARM_CHECKPOINTS
    sx, sy = W[0, 0], W[1, 0]
    d3 = mod is codeD1
    if d3:
        dpos = np.zeros((3, p.NUM_DRONES)); dpos[0] = [sx-3, sx+3, sx-2, sx+2]; dpos[1] = [sy-3, sy-2, sy+3, sy+2]; dpos[2] = 10.0
        dvel = np.zeros((3, p.NUM_DRONES)); dth = np.zeros((3, p.NUM_DRONES)); dom = np.zeros((3, p.NUM_DRONES))
    else:
        dpos = np.array([[sx-3, sx+3, sx-2, sx+2], [sy-3, sy-2, sy+3, sy+2]], dtype=float); dvel = np.zeros((2, 4))
    wps = np.zeros(p.NUM_DRONES, dtype=int)
    epos = np.array([-20.0, 10.0]); evel = np.zeros(2); alive = True
    mem = mod.IntruderMemory()
    log = {k: [] for k in ('t', 'e', 'd', 'roles', 'risk', 'estate', 'z', 'tilt')}
    kill_t = None
    for k in range(int(T_MAX / p.DT)):
        t = k * p.DT
        d2 = dpos[0:2, :]; v2 = dvel[0:2, :]
        for i in range(p.NUM_DRONES):
            if np.linalg.norm(d2[:, i] - W[:, (wps[i] + 1) % mod.NUM_WPS]) < 6.0:
                wps[i] = (wps[i] + 1) % mod.NUM_WPS
        if alive:
            for i in range(p.NUM_DRONES):
                if np.linalg.norm(d2[:, i] - epos) <= p.rho_kill:
                    alive = False; evel = np.zeros(2); kill_t = t; break
        a_e, es = mod.intruder_brain(t, epos, evel, d2, alive, p, mem)
        acc, roles, risk, _ = mod.swarm_tactical_coordinator(d2, v2, epos, evel, wps, alive, p)
        evel = mod.saturate(evel + (a_e - p.lambda_d * evel) * p.DT, p.ve_max); epos = epos + evel * p.DT
        if d3:
            for i in range(p.NUM_DRONES):
                g = mod.quadcopter_controller(acc[:, i], dpos[:, i], dvel[:, i], dth[:, i], dom[:, i], p)
                dpos[:, i], dvel[:, i], dth[:, i], dom[:, i] = mod.quadcopter_physics(dpos[:, i], dvel[:, i], dth[:, i], dom[:, i], g, p)
        else:
            for i in range(p.NUM_DRONES):
                dvel[:, i] = mod.saturate(dvel[:, i] + (acc[:, i] - p.lambda_d * dvel[:, i]) * p.DT, p.v_max)
                dpos[:, i] = dpos[:, i] + dvel[:, i] * p.DT
        log['t'].append(t); log['e'].append(epos.copy()); log['d'].append(dpos[0:2].copy())
        log['roles'].append(roles.copy()); log['risk'].append(risk); log['estate'].append(es)
        log['z'].append(dpos[2].copy() if d3 else np.full(p.NUM_DRONES, np.nan))
        log['tilt'].append(np.degrees(np.abs(dth[0:2]).max(axis=0)) if d3 else np.full(p.NUM_DRONES, np.nan))
        if kill_t is not None and t > kill_t + after_kill:
            break
    out = {k: np.array(v) for k, v in log.items()}
    out['kill_t'] = -1.0 if kill_t is None else kill_t; out['wp'] = W
    return out

if __name__ == '__main__':
    for name, mod in (('code2b', code2b), ('codeD1', codeD1)):
        for seed in range(1, 6):
            r = run(mod, seed)
            np.savez(os.path.join(HERE, f'{name}_seed{seed}.npz'), **r)
            dev = None
            print(name, seed, 'kill_t', round(float(r['kill_t']), 1), 'max risk', round(float(r['risk'].max()), 2),
                  'engaged frac', round(float((r['roles'] != 0).any(axis=1).mean()), 2),
                  'z range', np.nanmin(r['z']), np.nanmax(r['z']), 'tilt max', np.nanmax(r['tilt']) if name=='codeD1' else '')
