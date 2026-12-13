"""Headless re-run of code1.py (first iteration) for the report.
Imports the functions from code1.py unchanged and repeats its main loop
without the live animation, logging the states to code1_run.npz."""
import sys, os
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import code1 as c

def run(T_MAX=80.0):
    p = c.Params(); p.SHOW_ANIM = False; p.T_MAX = T_MAX
    epos = np.array([40.0, 0.0]); evel = np.zeros(2)
    dpos = np.array([[-20.0, -20.0, -20.0, -25.0], [8.0, 0.0, -8.0, 0.0]]); dvel = np.zeros((2, 4))
    mem = c.IntruderMemory()
    T, E, D, A, S = [], [], [], [], []
    success_t = None
    for k in range(int(p.T_MAX / p.DT)):
        t = k * p.DT
        a_e, e_state, _ = c.intruder_brain_fcn(t, epos, evel, dpos, p, mem)
        epos, evel = c.intruder_dynamics_fcn(a_e, epos, evel, p)
        acc, act = c.swarm_coordinator_fcn(epos, evel, dpos, dvel, p)
        dpos, dvel = c.drone_dynamics_fcn(acc, dpos, dvel, p)
        suc, dist = c.success_check_fcn(dpos, epos, p)
        if suc and success_t is None:
            success_t = t
        T.append(t); E.append(epos.copy()); D.append(dpos.copy()); A.append(act.copy()); S.append(e_state)
    return dict(t=np.array(T), e=np.array(E), d=np.array(D), act=np.array(A), es=np.array(S),
                success_t=-1.0 if success_t is None else success_t, wp=c.WAYPOINTS)

if __name__ == '__main__':
    for T in (80.0, 400.0):
        r = run(T)
        np.savez(os.path.join(os.path.dirname(__file__), f'code1_run_{int(T)}s.npz'), **r)
        cen = r['d'].mean(axis=2)
        dist_start = np.linalg.norm(cen - cen[0], axis=1)
        gap = np.linalg.norm(r['d'] - r['e'][:, :, None], axis=1)
        print(T, 'success_t', r['success_t'], 'final centroid', cen[-1], 'max dist from start', dist_start.max(),
              'enemy final', r['e'][-1], 'min gap', gap.min(), 'final mean gap', gap[-1].mean(),
              'actions final', r['act'][-1])
