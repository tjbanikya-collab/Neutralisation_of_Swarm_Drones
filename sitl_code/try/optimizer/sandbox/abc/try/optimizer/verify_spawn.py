"""
Launch gate: do the vehicles physically sit where the nodes believe?

Added 2026-09-21 after F-14 (WORKLOG §16). The nodes convert every PX4
local position to world coordinates using swarm_config's spawn table.
If the launcher spawns vehicles anywhere else, every world-frame
quantity -- inter-drone spacing, collision avoidance, formation,
encirclement, and the kill check itself -- is silently wrong. F-14 was
exactly that: poses emitted "north,east" into a field Gazebo reads as
"east,north", which produced a near-collision the swarm could not see
and a "neutralization" with the nearest real drone 8.7 m away.

The unit test (test_config_propagation.py) could not catch it: it
counted poses but never checked what the simulator did with them. This
asks the simulator directly -- `gz model -p` is ground truth -- right
after spawn, before any node starts, so a mismatched trial never runs.

Exit 0 if every vehicle is within --tol metres (horizontal) of its
table entry, 1 otherwise, 2 if a model could not be queried.

    python3 optimizer/verify_spawn.py [--tol 0.5] [--world default]
"""

import argparse
import math
import re
import subprocess
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import swarm_config  # noqa: E402

POSE_RE = re.compile(r'\[\s*(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)\s*\]')


def gz_pose(model):
    """Ground-truth (x=East, y=North) of a gz model; the PX4 gz worlds are ENU."""
    out = subprocess.run(['gz', 'model', '-m', model, '-p'],
                         capture_output=True, text=True, timeout=15).stdout
    m = POSE_RE.search(out)
    return (float(m.group(1)), float(m.group(2))) if m else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tol', type=float, default=0.5)
    a = ap.parse_args()

    cfg = swarm_config.load()
    bad = missing = 0
    print(f'  {"vehicle":8s} {"table E,N":>16s} {"gazebo E,N":>16s}  error')
    for i in range(cfg.num_drones + 1):
        name = f'px4_{i}'
        exp = cfg.spawn_enu[name]
        got = gz_pose(f'x500_{i}')
        if got is None:
            print(f'  {name:8s} {exp[0]:7.2f},{exp[1]:7.2f}  {"(no model)":>16s}')
            missing += 1
            continue
        err = math.dist(exp, got)
        flag = '' if err <= a.tol else '   <-- MISMATCH'
        bad += err > a.tol
        print(f'  {name:8s} {exp[0]:7.2f},{exp[1]:7.2f}  {got[0]:7.2f},{got[1]:7.2f}  {err:5.2f} m{flag}')
    if missing:
        print(f'spawn check: {missing} model(s) not found in Gazebo')
        return 2
    if bad:
        print(f'spawn check FAILED: {bad} vehicle(s) are not where the nodes think they are '
              f'(tol {a.tol} m). Every world-frame result from this trial would be wrong.')
        return 1
    print('spawn check ok: Gazebo agrees with the nodes\' spawn table')
    return 0


if __name__ == '__main__':
    sys.exit(main())
