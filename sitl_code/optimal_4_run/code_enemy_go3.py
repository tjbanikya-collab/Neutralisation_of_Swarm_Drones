#### code_enemy_go3.py
"""
Enemy type go3 -- FLEE FROM THE NEAREST DRONE. ADDED 2026-09-24 (user request).

Same trigger (any drone inside 15 m), release (all beyond 25 m), speed
and wander as code_enemy_go2; only the flee direction differs: go2 runs
straight away from the swarm CENTROID, go3 runs straight away from the
NEAREST drone. Against go3 a drone on the far side does not simply get
run into -- the enemy turns away from whichever drone is closest, so
blocking has to cover several directions at once.
"""
import numpy as np
from enemy_variants import EnemyVariant, run


class FleeNearestEnemy(EnemyVariant):
    KIND = 'go3_flee_nearest'

    def behaviour(self, dpos_2d, swarm_centroid):
        if not self.update_locked(dpos_2d):
            self._mode = 'WANDER'
            return self.wander(swarm_centroid)
        self._mode = 'FLEE'
        self.was_locked = True
        rel = self.epos_2d[:, None] - dpos_2d
        k = int(np.argmin(np.linalg.norm(rel, axis=0)))
        away = rel[:, k] / max(np.linalg.norm(rel[:, k]), 1e-6)
        return self.p.v_max * away + self.boundary_push()


def main(args=None):
    run(FleeNearestEnemy, args)


if __name__ == '__main__':
    main()
