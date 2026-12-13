"""
Enemy type go5 -- VIDEO / DEMONSTRATION ENEMY. ADDED 2026-10-08 (user: "design
an enemy for the video that will help showcase the features of the
algorithm" -- larger detection range, random manoeuvres).

NOT PART OF THE OPTIMIZATION. The swarm's parameters were tuned against
go2 (and checked on go1/go3/go4); go5 was written afterwards, only to make
the recordings show what the algorithm does. Results flown against go5 are
demonstrations, not evidence for the search.

Behaviour, chosen so each feature of the swarm shows up on video:

  INTRUDE  no drone within AWARE_R. Flies toward the swarm's patrol route
           (a random waypoint, like go2) but NOT in straight lines: the
           heading wanders smoothly around the target bearing (random,
           mean-reverting noise) and the speed drifts between CRUISE_MIN
           and CRUISE_MAX. -> curved, organic approach; the swarm's
           detection (100 m) and engagement (~70 m) trigger well before
           the intruder notices anything.
  EVADE    any drone within AWARE_R (40 m, vs go2's 15 m). Runs away from
           the THREAT-WEIGHTED direction of all drones (closer drones
           count more, 1/d^2), so it heads for the gaps in the formation
           -- and when the swarm's wings have blocked the sides, the
           pushes cancel and it has nowhere to go. Random jinks: every
           JINK_EVERY_MIN..MAX s the flee heading is kicked by up to
           +-JINK_MAX_DEG. -> shows the swarm's cut-off/pursuit switching
           and wing blocking against a manoeuvring target.
  SPRINT   while evading it sprints at SPRINT_V (9 m/s, just under the
  STAMINA  swarm's 10 m/s) for at most STAMINA_S seconds; then it is TIRED
           and evades at TIRED_V until the stamina has recovered (slowly,
           while not sprinting). -> early on it can out-run the chase and
           drag the swarm off its route (route-exposure RETURN to patrol),
           or the chase stops closing (futility RETURN); after a couple
           of attempts it is catchable -> NEUTRALIZED.
  RELEASE  back to INTRUDE once every drone is beyond RELEASE_R; it then
           heads for the patrol route again, so the swarm RE-ENGAGES.

Everything else (speed cap enemy_v_max, arena bounds, takeoff gate, kill
handling, slew limit) is the shared enemy_variants code. Random draws use
ENEMY_SEED when set (reproducible), otherwise differ every run.
State changes are logged as "[Enemy] state -> X" (live_view.py shows them).
"""
import math
import random

import numpy as np
from enemy_variants import EnemyVariant, run
from code_enemy_go2 import SWARM_CHECKPOINTS, NUM_WPS

AWARE_R        = 40.0   # [m] notices the swarm (go2: 15 m)
RELEASE_R      = 55.0   # [m] calms down when every drone is beyond this
CRUISE_MIN     = 2.5    # [m/s] intrude speed range
CRUISE_MAX     = 5.0
HEADING_SIGMA  = math.radians(35.0)   # spread of the wandering heading
HEADING_TAU    = 4.0    # [s] how quickly the heading noise changes
SPRINT_V       = 9.0    # [m/s] evading, fresh
TIRED_V        = 5.0    # [m/s] evading, out of stamina
STAMINA_S      = 12.0   # [s] of sprint
RECOVER_RATE   = 0.4    # stamina seconds regained per second not sprinting
JINK_EVERY_MIN = 1.5    # [s]
JINK_EVERY_MAX = 3.0
JINK_MAX_DEG   = 45.0


def rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


class VideoEnemy(EnemyVariant):
    KIND = 'go5_video'

    def __init__(self):
        super().__init__()
        self._state = None
        self._stamina = STAMINA_S
        self._head_noise = 0.0
        self._speed = 0.5 * (CRUISE_MIN + CRUISE_MAX)
        self._jink = 0.0
        self._next_jink = 0.0
        self._target = self._pick_target()
        self._aware = False

    def _pick_target(self):
        wp = SWARM_CHECKPOINTS[:, random.randint(0, NUM_WPS - 1)]
        return wp + np.array([random.uniform(-10.0, 10.0), random.uniform(-10.0, 10.0)])

    def _set_state(self, s, why=''):
        if s != self._state:
            self._state = s
            self._mode = s
            self.get_logger().info(f'[Enemy] state -> {s}' + (f' | {why}' if why else ''))

    def behaviour(self, dpos_2d, swarm_centroid):
        dt = self.p.e_acc
        t = self.counter * dt
        rel = self.epos_2d[:, None] - dpos_2d            # drone -> enemy
        dist = np.linalg.norm(rel, axis=0)
        k = int(np.argmin(dist))
        near = float(dist[k])
        self._aware = (near < RELEASE_R) if self._aware else (near < AWARE_R)
        self.was_locked = self._aware                     # keeps the base status line honest

        if not self._aware:
            # ── INTRUDE: noisy heading around the bearing to a route target ──
            self._stamina = min(STAMINA_S, self._stamina + RECOVER_RATE * dt)
            if np.linalg.norm(self._target - self.epos_2d) < 6.0:
                self._target = self._pick_target()
            self.patrol_target = self._target
            # Ornstein-Uhlenbeck heading noise and a slowly drifting speed
            a = dt / HEADING_TAU
            self._head_noise += (-a * self._head_noise
                                 + HEADING_SIGMA * math.sqrt(2 * a) * random.gauss(0.0, 1.0))
            self._speed = float(np.clip(self._speed + random.gauss(0.0, 0.15),
                                        CRUISE_MIN, CRUISE_MAX))
            to_t = self._target - self.epos_2d
            d = rot(to_t / max(np.linalg.norm(to_t), 1e-6), self._head_noise)
            self._set_state('INTRUDE')
            return self._speed * d + self.boundary_push()

        # ── EVADE: away from the threat-weighted direction, with jinks ──
        w = 1.0 / np.maximum(dist, 1.0) ** 2
        away = (rel / np.maximum(dist, 1e-6) * w).sum(axis=1)
        if np.linalg.norm(away) < 1e-6:
            away = rel[:, k]
        away = away / max(np.linalg.norm(away), 1e-6)
        if t >= self._next_jink:
            self._jink = math.radians(random.uniform(-JINK_MAX_DEG, JINK_MAX_DEG))
            self._next_jink = t + random.uniform(JINK_EVERY_MIN, JINK_EVERY_MAX)
        d = rot(away, self._jink)

        if self._stamina > 0.0 and self._state != 'TIRED':
            self._stamina -= dt
            speed = SPRINT_V
            self._set_state('EVADE', f'px4_{k} at {near:.0f} m')
        else:
            self._stamina = min(STAMINA_S, self._stamina + RECOVER_RATE * dt)
            speed = TIRED_V
            if self._stamina >= 0.5 * STAMINA_S:
                self._set_state('EVADE', 'stamina recovered')
            else:
                self._set_state('TIRED', f'stamina {self._stamina:.0f} s')
        return speed * d + self.boundary_push()


def main(args=None):
    run(VideoEnemy, args)


if __name__ == '__main__':
    main()
