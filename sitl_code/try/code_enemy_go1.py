#### code_enemy_go1.py
"""
Enemy type go1 -- OBLIVIOUS. ADDED 2026-09-24 (user request).

Wanders between waypoint-vicinity targets at 3 m/s exactly like
code_enemy_go2 in WANDER mode, and never reacts to the swarm at all.
The easiest target: tests whether the swarm can close and finish on an
intruder that does not evade, and how much effort it spends doing so.
"""
import numpy as np
from enemy_variants import EnemyVariant, run


class ObliviousEnemy(EnemyVariant):
    KIND = 'go1_oblivious'

    def behaviour(self, dpos_2d, swarm_centroid):
        self._mode = 'WANDER'
        return self.wander(swarm_centroid)


def main(args=None):
    run(ObliviousEnemy, args)


if __name__ == '__main__':
    main()
