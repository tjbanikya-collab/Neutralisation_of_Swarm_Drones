"""Check for the report: code1.f_risk_contour builds its push (Cx, Cy) in the
world frame (pointing away from the ellipse centre) but then returns
[-cos(th)Cx - sin(th)Cy, -sin(th)Cx + cos(th)Cy], a rotated + mirrored copy,
which the coordinator adds as a WORLD-frame acceleration. This script re-runs
code1 with (a) the original function and (b) a variant that returns the world
push directly, and compares spacing and outcome. code1.py itself is unchanged."""
import os, sys, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import code1 as c
import run_code1

orig = c.f_risk_contour
def world_push(pos_i, vel_i, other_pos, other_vel, a_max, Rr, Rgx, Rgy):
    v = orig(pos_i, vel_i, other_pos, other_vel, a_max, Rr, Rgx, Rgy)
    th = math.atan2(vel_i[1], vel_i[0]) if np.linalg.norm(vel_i) > 1e-3 else 0.0
    # invert the returned map M = [[-c,-s],[-s,c]] (M is its own inverse) to recover the world push
    M = np.array([[-math.cos(th), -math.sin(th)], [-math.sin(th), math.cos(th)]])
    return M @ v
def stats(r):
    d = r['d']; n = d.shape[2]
    sep = min(np.linalg.norm(d[:, :, i] - d[:, :, j], axis=1).min() for i in range(n) for j in range(i + 1, n))
    gap = np.linalg.norm(d - r['e'][:, :, None], axis=1)
    hard = float((r['act'] == 6).mean())
    return dict(min_sep=round(float(sep), 2), hard_sep_share=round(hard, 3), success_t=float(r['success_t']),
                best_all4=round(float(gap.max(axis=1).min()), 2))
a = stats(run_code1.run(80.0))
c.f_risk_contour = world_push
b = stats(run_code1.run(80.0))
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'risk_contour_check.txt'), 'w').write(f'original: {a}\nworld-frame push: {b}\n')
print('original', a); print('world-frame push', b)
