"""
Execute both nodes' control loops, without a simulator.

Why this exists: on 2026-09-15 an edit dropped a single line
(`mode_msg = OffboardControlMode()`), which import checks passed
happily because the resulting NameError only fires inside the timer
callback. It cost a full trial launch to discover. Importing a module
proves almost nothing about a ROS node -- essentially all the logic
lives in callbacks that importing never runs.

This drives `control_loop()` directly against default state (no PX4, no
Gazebo, no telemetry) and catches NameError / KeyError / AttributeError /
shape errors in ~10 s instead of ~4 min.

It does NOT verify behaviour -- with no telemetry the nodes see their
spawn positions and nothing else. It verifies the code paths execute.
Behavioural checks need a real trial (`optimizer/run_trial.sh`).

Run:  python3 test_control_loop_smoke.py
"""

import sys

ITERATIONS = 20


def main():
    try:
        import rclpy
    except ImportError:
        print('SKIP — rclpy not available; source the ROS workspace first')
        return 0

    import code_swarm_go2
    import code_enemy_go2

    rclpy.init()
    failures = []
    swarm = enemy = None
    try:
        swarm = code_swarm_go2.SwarmNode()
        enemy = code_enemy_go2.EnemyNode()

        for i in range(ITERATIONS):
            try:
                swarm.control_loop()
            except Exception as exc:
                failures.append(('swarm', i, f'{type(exc).__name__}: {exc}'))
                break
            try:
                enemy.control_loop()
            except Exception as exc:
                failures.append(('enemy', i, f'{type(exc).__name__}: {exc}'))
                break

        # Exercise the engagement path too. Default state leaves the enemy
        # at (1000, 1000) and the swarm permanently patrolling, so the
        # whole neutralization branch -- role allocation, cordon geometry,
        # guidance laws -- would otherwise never execute here. That branch
        # is where the assignment solver and the sub-role logic live, so
        # skipping it would miss exactly the code most recently changed.
        try:
            import numpy as np
            swarm.epos_2d = np.array([20.0, 20.0])
            swarm.enemy_data_received = True
            swarm._confirmed = True
            swarm._confirm_ticks_elapsed = swarm.p.confirm_ticks
            for d in swarm.drones:            # pretend everyone is airborne
                swarm._airborne[d] = True
            for i in range(ITERATIONS):
                swarm.control_loop()
        except Exception as exc:
            failures.append(('swarm-engaged', i, f'{type(exc).__name__}: {exc}'))
    finally:
        for n in (swarm, enemy):
            if n is not None:
                try:
                    n.destroy_node()
                except Exception:
                    pass
        try:
            rclpy.shutdown()
        except Exception:
            pass

    if failures:
        print('FAILED:')
        for who, i, err in failures:
            print(f'  {who} iteration {i}: {err}')
        return 1

    print(f'OK — swarm and enemy control loops ran {ITERATIONS} iterations '
          f'each (patrol), plus {ITERATIONS} engaged iterations, no exceptions.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
