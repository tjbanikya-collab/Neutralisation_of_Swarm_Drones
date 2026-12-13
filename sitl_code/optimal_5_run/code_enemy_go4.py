#### code_enemy_go4.py
"""
Enemy type go4 -- LURE AND JUKE. ADDED 2026-09-24 (user request: "a drone
that reads the heading of the closest drone to make it overcommit to an
attack and lose communication (or something similar)").

Reads the closest drone's position AND velocity (heading, speed):

  WANDER  no drone within AWARE_R: go2's wander law.
  LURE    a drone within AWARE_R: keep the closest drone following at
          about LURE_GAP -- fast enough that it never quite closes, slow
          enough that it does not give up -- while running AWAY FROM THE
          REST OF THE SWARM, so the chaser is drawn out of its team
          (the "lose communication" part: the chaser ends up far from
          its teammates). Direction = away from the centroid of the
          OTHER drones, blended with away from the chaser.
  JUKE    the closest drone has COMMITTED: inside JUKE_R, faster than
          JUKE_V, and heading within JUKE_CONE of straight at the enemy.
          The enemy breaks perpendicular to the drone's velocity at full
          speed for JUKE_T, to the side away from the second-closest
          drone; the committed drone's momentum carries it past.
          JUKE_COOLDOWN between jukes.

Honest limits: the swarm has no communication-range model, so "lose
communication" is measured, not enforced -- each JUKE log line records
how far the chaser is from its teammates' centroid. Speed cap and arena
are the same as every enemy type (§2). AWARE_R is longer than go2's 15 m
trigger: go4 is meant to be the harder, sensing enemy.
"""
import numpy as np
from enemy_variants import EnemyVariant, run

AWARE_R       = 30.0   # [m] starts luring when a drone is this close
RELEASE_R     = 40.0   # [m] back to wander when all drones are beyond this
LURE_GAP      = 12.0   # [m] gap it tries to hold to the chaser
JUKE_R        = 8.0    # [m] commitment range
JUKE_V        = 5.0    # [m/s] commitment speed
JUKE_CONE     = np.deg2rad(25.0)
JUKE_T        = 1.5    # [s] length of the break
JUKE_COOLDOWN = 1.0    # [s]


class LureJukeEnemy(EnemyVariant):
    KIND = 'go4_lure_juke'

    def __init__(self):
        super().__init__()
        self._aware = False
        self._juke_until = -1.0
        self._juke_dir = np.zeros(2)
        self._next_juke = 0.0

    def behaviour(self, dpos_2d, swarm_centroid):
        t = self.counter * self.p.e_acc
        rel = self.epos_2d[:, None] - dpos_2d          # drone -> enemy
        dist = np.linalg.norm(rel, axis=0)
        order = np.argsort(dist)
        k = int(order[0])
        gap = float(dist[k])

        self._aware = (gap < RELEASE_R) if self._aware else (gap < AWARE_R)
        if not self._aware and t >= self._juke_until:
            self._mode = 'WANDER'
            return self.wander(swarm_centroid)
        self.was_locked = True

        if t < self._juke_until:
            self._mode = 'JUKE'
            return self.p.v_max * self._juke_dir + self.boundary_push()

        v_k = self.swarm_vel.get(k, np.zeros(2))
        speed_k = float(np.linalg.norm(v_k))
        los = rel[:, k] / max(gap, 1e-6)                # unit, drone -> enemy
        heading_err = (np.arccos(np.clip(v_k @ los / speed_k, -1.0, 1.0))
                       if speed_k > 1e-3 else np.pi)
        if (gap < JUKE_R and speed_k > JUKE_V and heading_err < JUKE_CONE
                and t >= self._next_juke):
            perp = np.array([-v_k[1], v_k[0]]) / speed_k
            if len(order) > 1:
                j = int(order[1])
                # break to the side AWAY from the second-closest drone
                if perp @ (dpos_2d[:, j] - self.epos_2d) > 0.0:
                    perp = -perp
            self._juke_dir = perp
            self._juke_until = t + JUKE_T
            self._next_juke = t + JUKE_T + JUKE_COOLDOWN
            others = [i for i in range(self.n) if i != k]
            sep = (float(np.linalg.norm(dpos_2d[:, k] - dpos_2d[:, others].mean(axis=1)))
                   if others else 0.0)
            self.get_logger().info(
                f'[Enemy] JUKE vs px4_{k} | gap={gap:.1f} m speed={speed_k:.1f} m/s '
                f'heading_err={np.degrees(heading_err):.0f} deg | '
                f'chaser_to_team={sep:.1f} m')
            self._mode = 'JUKE'
            return self.p.v_max * perp + self.boundary_push()

        # LURE: away from the rest of the team, blended with away from the chaser
        others = [i for i in range(self.n) if i != k]
        team_c = dpos_2d[:, others].mean(axis=1) if others else swarm_centroid
        away_team = self.epos_2d - team_c
        away_team = away_team / max(np.linalg.norm(away_team), 1e-6)
        # Never toward the chaser: drop any part of away_team that points
        # back at it (a plain 50/50 blend cancelled to zero when the chaser
        # and the team were on opposite sides -- the enemy just stopped).
        a_l = float(away_team @ los)
        if a_l < -0.5:
            # Sandwiched (team ahead, chaser behind): go sideways, to the
            # side the team is NOT offset towards.
            perp = np.array([-los[1], los[0]])
            if perp @ (team_c - self.epos_2d) > 0.0:
                perp = -perp
            d = 0.5 * los + perp
        else:
            d = los + away_team - min(a_l, 0.0) * los
        d = d / max(np.linalg.norm(d), 1e-6)
        closing = float(max(v_k @ los, 0.0))           # chaser's speed toward us
        speed = float(np.clip(closing + 1.0 * (LURE_GAP - gap), 2.0, self.p.v_max))
        self._mode = 'LURE'
        return speed * d + self.boundary_push()


def main(args=None):
    run(LureJukeEnemy, args)


if __name__ == '__main__':
    main()
