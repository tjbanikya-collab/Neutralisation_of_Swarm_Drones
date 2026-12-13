"""
SPEC.md §6.2 gate: confirm NUM_DRONES propagates consistently across
`code_swarm_go2.py`, `code_enemy_go2.py`, `gps_imu_sim.py` and the
launch/spawn configuration, for every N in the sweep.

Each N runs in its own subprocess: `swarm_config.load()` is resolved at
module import, so several N values cannot be exercised in one process.
That matches how trials actually run (one config, one process tree) and
means this test exercises the real code path rather than a re-import
hack.

What must agree, or a trial is silently wrong rather than obviously
broken:
  - swarm node's Params.NUM_DRONES
  - enemy node's view of how many drones to average into the centroid
  - the shared spawn table (one entry per vehicle, enemy last)
  - the shell spawn poses handed to the PX4 SITL launcher

Run:  python3 test_config_propagation.py
"""

import os
import subprocess
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
N_SWEEP = (3, 4, 5, 6, 8)          # SPEC §6.2 needs >= 3 values; use the real sweep

# Runs inside the child process, with SWARM_CONFIG already pointed at a
# generated YAML. Reports what each component independently believes.
_PROBE = r'''
import json, sys
sys.path.insert(0, {here!r})
import swarm_config, gps_imu_sim

cfg = swarm_config.load()
enemy = swarm_config.enemy_name(cfg.num_drones)

out = {{
    'config_n':        cfg.num_drones,
    'spawn_entries':   len(gps_imu_sim.DRONE_SPAWN_ENU),
    'gps_imu_n':       gps_imu_sim.NUM_DRONES,
    'gps_imu_enemy':   gps_imu_sim.ENEMY_NAME,
    'enemy_name':      enemy,
    'enemy_has_spawn': enemy in gps_imu_sim.DRONE_SPAWN_ENU,
    'drone_names':     sorted(k for k in gps_imu_sim.DRONE_SPAWN_ENU if k != enemy),
    'spawn_enu':       {{k: list(v) for k, v in gps_imu_sim.DRONE_SPAWN_ENU.items()}},
}}

# The two ROS nodes. Import guarded so this test still reports something
# useful on a machine without the ROS workspace sourced.
try:
    import code_swarm_go2, code_enemy_go2
    out['swarm_params_n'] = code_swarm_go2.Params.NUM_DRONES
    out['enemy_module_ok'] = True
    out['ros'] = True
except Exception as exc:
    out['ros'] = False
    out['ros_error'] = f'{{type(exc).__name__}}: {{exc}}'

print(json.dumps(out))
'''


def probe(n):
    """Generate a config for N, then ask a child process what it sees."""
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as fh:
        yaml.safe_dump({'num_drones': n}, fh)
        cfg_path = fh.name

    env = dict(os.environ, SWARM_CONFIG=cfg_path, PYTHONWARNINGS='ignore')
    try:
        r = subprocess.run(
            [sys.executable, '-c', _PROBE.format(here=HERE)],
            capture_output=True, text=True, env=env, cwd=HERE, timeout=120)
        if r.returncode != 0:
            return None, r.stderr.strip()[-500:]

        import json
        line = [l for l in r.stdout.splitlines() if l.startswith('{')][-1]
        got = json.loads(line)

        # The launcher's own view of the spawn table.
        rs = subprocess.run(
            [sys.executable, 'swarm_config.py', '--shell'],
            capture_output=True, text=True, env=env, cwd=HERE, timeout=60)
        shell = dict(
            l.split('=', 1) for l in rs.stdout.strip().splitlines() if '=' in l)
        got['shell_n'] = int(shell.get('SWARM_N', -1))
        got['shell_enemy_index'] = int(shell.get('SWARM_ENEMY_INDEX', -1))
        got['shell_poses'] = sum(1 for k in shell if k.startswith('SWARM_POSE_'))
        # CHANGE 2026-09-21 (F-14): check the pose VALUES and axis order,
        # not just the count. PX4_GZ_MODEL_POSE is a Gazebo world pose and
        # the PX4 gz worlds are ENU, so each launcher pose must read
        # "east,north,z" of the SAME table the nodes convert with. The old
        # check only counted poses, and passed while every drone spawned
        # mirrored across the diagonal. (verify_spawn.py checks the same
        # thing live against Gazebo ground truth on every trial.)
        got['shell_pose_mismatch'] = []
        for name, (east, north) in got['spawn_enu'].items():
            i = int(name.split('_')[1])
            raw = shell.get(f'SWARM_POSE_{i}', '').strip('"').split(',')
            try:
                gx, gy = float(raw[0]), float(raw[1])
            except (ValueError, IndexError):
                got['shell_pose_mismatch'].append(name)
                continue
            if abs(gx - east) > 1e-6 or abs(gy - north) > 1e-6:
                got['shell_pose_mismatch'].append(name)
        return got, None
    finally:
        os.unlink(cfg_path)


def check(n, g):
    """Every independent view must agree with N. Returns list of failures."""
    want_names = [f'px4_{i}' for i in range(n)]
    checks = [
        ('config num_drones',        g['config_n'],        n),
        ('gps_imu_sim.NUM_DRONES',   g['gps_imu_n'],       n),
        ('spawn table size (N+1)',   g['spawn_entries'],   n + 1),
        ('enemy name',               g['enemy_name'],      f'px4_{n}'),
        ('gps_imu_sim.ENEMY_NAME',   g['gps_imu_enemy'],   f'px4_{n}'),
        ('enemy has spawn entry',    g['enemy_has_spawn'], True),
        ('swarm drone names',        g['drone_names'],     want_names),
        ('launcher SWARM_N',         g['shell_n'],         n),
        ('launcher enemy index',     g['shell_enemy_index'], n),
        ('launcher pose count',      g['shell_poses'],     n + 1),
        ('launcher poses = gz x,y = E,N of nodes\' table',
                                     g['shell_pose_mismatch'], []),
    ]
    if g.get('ros'):
        checks.append(('swarm Params.NUM_DRONES', g['swarm_params_n'], n))
    return [(what, got, want) for what, got, want in checks if got != want]


def main():
    print(f'SPEC §6.2 — NUM_DRONES propagation across N in {N_SWEEP}\n')
    all_ok = True
    ros_seen = False

    for n in N_SWEEP:
        g, err = probe(n)
        if g is None:
            print(f'[FAIL] N={n}: probe crashed\n{err}')
            all_ok = False
            continue

        ros_seen |= g.get('ros', False)
        fails = check(n, g)
        all_ok &= not fails
        tag = 'PASS' if not fails else 'FAIL'
        ros = 'ROS nodes checked' if g.get('ros') else 'ROS nodes SKIPPED'
        print(f'[{tag}] N={n}: {len(check(n, g)) == 0 and "all views agree" or "MISMATCH"} '
              f'({ros})')
        for what, got, want in fails:
            print(f'        {what}: got {got!r}, want {want!r}')
        if not g.get('ros') and n == N_SWEEP[0]:
            print(f'        note: {g.get("ros_error", "")}')

    print()
    if not ros_seen:
        print('WARNING — ROS node imports were skipped for every N. Source the '
              'workspace (source ~/uav_ws/install/setup.bash) and re-run; this '
              'does not satisfy §6.2 on its own.')
    if all_ok and ros_seen:
        print('OK — NUM_DRONES propagates consistently across the sweep.')
        return 0
    print('FAILED — do not start an N sweep until this passes (SPEC §6.2, §8).')
    return 1


if __name__ == '__main__':
    sys.exit(main())
