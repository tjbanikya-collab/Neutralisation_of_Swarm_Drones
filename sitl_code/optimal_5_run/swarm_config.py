"""
Single source of truth for swarm size, spawn geometry, and every tunable
behaviour parameter.

SPEC.md §1.1(a): `NUM_DRONES` was previously duplicated across
`code_swarm_go2.Params`, six hardcoded `5`s in `code_enemy_go2.py`, a
literal `gps_imu_sim.DRONE_SPAWN_ENU` dict, and the launch commands in
readME.txt. Sweeping N with those out of sync produces silently-wrong
trials -- e.g. the enemy node averaging a swarm centroid over five
drones when only three are flying, so its flee vector points somewhere
that has nothing to do with the actual swarm.

Everything that needs to agree about N now reads it from here:

    both ROS 2 nodes  ->  load() at startup
    the launch script ->  `python3 -m swarm_config --shell` (emits
                          spawn poses + instance indices for the PX4
                          SITL command lines)
    the optimizer     ->  writes a fresh YAML per trial (θ + N), points
                          SWARM_CONFIG at it, launches the stack

Config file resolution order:
    1. the path passed to load()
    2. $SWARM_CONFIG
    3. ./swarm_config.yaml next to this module

A missing file is not an error -- the defaults below are the current
production values, so the nodes run unconfigured exactly as they did
before. This keeps the normal manual workflow in readME.txt working
without requiring a YAML to exist.

§2-FROZEN values live in `FROZEN` and are deliberately NOT loadable from
YAML. A trial config cannot override them even by accident; attempting
to raises. See SPEC.md §2 and §8.
"""

from __future__ import annotations

import math
import os
import sys

import numpy as np

try:
    import yaml
except ImportError:                                     # pragma: no cover
    yaml = None


_HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG_NAME = 'swarm_config.yaml'

# ── §2-frozen mission specs. Not tunable, not loadable from YAML. ────────
FROZEN = {
    'v_max':        10.0,    # [m/s] platform spec
    'rho_kill':     2.5,     # [m]   mission-defined neutralization range
    'DT':           0.1,     # [s]   10 Hz control loop, platform/timing spec
    'enemy_v_max':  10.0,
    'enemy_rho_det': 15.0,
}

# ── Tunable defaults == current production values. ───────────────────────
# Changing a value here changes the swarm's *default* behaviour; the
# optimizer overrides them per-trial via YAML rather than editing this.
DEFAULTS = {
    'num_drones': 5,

    # block 1 -- camera cueing
    'k_yaw':                1.5,
    'omega_max_deg':        30.0,
    'confirm_ticks':        10,

    # block 2 -- detection / engagement hysteresis
    'rho_det_max':          100.0,
    'rho_det_min':          0.5,
    'rho_engage':           80.0,
    'rho_disengage':        100.0,
    # SPEC §3.2 / DECISIONS S-4: these were single-sided (one threshold
    # used for both entering and exiting). Split into a genuine
    # two-sided dead-band; defaults preserve the old behaviour exactly
    # (entry == exit) so this change is behaviour-neutral until tuned.
    'risk_trail_enter':     0.85,
    'risk_trail_exit':      0.85,
    # CHANGE 2026-09-24 (approved by user, DECISIONS 2026-09-24): futility
    # gets a real dead-band (exit 0.8 > enter 0.7; was 0.7/0.7, zero width)
    # and its terms are now tunable -- see Neutralization_Behaviour.futility_cal.
    #   futility_dist_scale: distance at which the range term saturates
    #     (was a hardcoded 60 m, shorter than rho_engage = 80 m).
    #   futility_window_s / futility_closing_ref: the progress term. Rate
    #     at which the nearest drone's gap to the enemy shrank over the last
    #     window_s seconds; closing at closing_ref m/s scores 0, a constant
    #     gap 0.5, opening at closing_ref m/s scores 1. Replaces the enemy-
    #     heading term, which assumed a particular enemy behaviour.
    'futility_enter':       0.7,
    'futility_exit':        0.8,
    'futility_dist_scale':  100.0,
    'futility_window_s':    2.0,
    'futility_closing_ref': 2.0,

    # block 3 -- guidance laws
    'alpha_wing_deg':       30.0,
    'alpha_faker_deg':      65.0,
    'cutoff_radius_scale':  0.15,
    'cutoff_radius_min':    4.0,
    'cutoff_radius_max':    12.0,
    # CHANGE 2026-09-24 (approved by user): the PP/DP switch now keys on
    # RANGE -- nearest attacker to the enemy -- with a dead-band, instead of
    # risk_trail >= 0.5 (distance travelled). The old dp_switch_enter/exit
    # keys were never read (0.5 was hardcoded) and are removed.
    #   gap > dp_range_enter -> DP (cut-off points ahead of the enemy)
    #   gap < dp_range_exit  -> PP (cordon + direct pursuit to finish)
    'dp_range_enter':       30.0,   # [m]
    'dp_range_exit':        20.0,   # [m]
    # Attacker count drops to 3 (rest support) at this risk_trail -- the
    # route-exposure part of the old 0.5 switch, now its own key.
    'reduced_team_risk':    0.5,
    # CHANGE 2026-09-24 (approved by user): wing blocking. 'block' = main +
    # wings take evenly spaced stations around the enemy (largest bearing
    # gap minimised) at block_standoff, wings orbiting to theirs rather than
    # cutting through; all close together once in place. Uses only what
    # the swarm observes (enemy position/velocity) -- no model of how a
    # particular enemy reacts. 'cordon' = previous behaviour.
    'wing_mode':            'block',
    'block_standoff':       20.0,   # [m] station radius around the enemy
    'block_ready_tol':      5.0,    # [m] "at station" tolerance
    'block_max_wait_s':     10.0,    # [s] close anyway after this long
    'block_close_speed':    6.0,    # [m/s] close early if the enemy moves faster
    'block_orbit_step_deg': 40.0,   # [deg] how far round the ring each aim point leads
    'block_brake_accel':    3.0,    # [m/s^2] inward-speed cap: must stop AT the standoff

    # blocks 4/5 -- formation & staging
    'formation_d':          5.0,
    'formation_margin':     1.05,
    # CHANGE 2026-09-21 (F-17, approved by user): N-dependent formation geometry. Each is
    # behaviour-neutral at its "off" value (0 / inf / 0) -- see
    # patrol_behaviour.calculate_dynamic_formation.
    #   formation_min_spacing: minimum gap between ADJACENT slots of the
    #     patrol ring. The ring radius grows with N to honour it
    #     (formation_radius below) instead of staying at formation_d while
    #     the slots crowd together: at formation_d = 5 m the neighbour gap
    #     is 8.7 m at N=3 but 3.8 m at N=8 and 3.1 m at N=10 -- barely
    #     outside rho_safe. 6.0 = 2 x rho_safe.
    #   formation_lookahead_max: cap on how far ahead of the swarm the
    #     formation centre is placed. Uncapped (75% of the way to the
    #     next waypoint) it sat 25-35 m ahead; every drone chased a far
    #     target at v_max and the ring shape barely constrained relative
    #     positions -- measured: two drones in tandem 5 m apart, not in
    #     formation, collided at the next turn.
    #   formation_hysteresis: keep the current drone->slot assignment
    #     unless the new optimum is this fraction cheaper. Without it the
    #     assignment flipped 3 times in 1.5 s between two converging
    #     drones on near-ties, crossing their commanded paths.
    'formation_min_spacing':   6.0,
    'formation_lookahead_max': 10.0,
    'formation_hysteresis':    0.15,
    # CHANGE 2026-09-21 (F-17, approved by user): patrol control law. 'slots' = the old
    # law (each drone chases its own slot on a ring placed ahead).
    # 'virtual_structure' = rigid ring around the swarm's own centroid,
    # shared leader velocity, fixed assignment -- see
    # patrol_behaviour._patrol_virtual_structure for why it cannot cross.
    'patrol_mode':          'virtual_structure',
    'formation_speed_frac': 0.8,    # shared leader speed cap, fraction of v_max
    'formation_k':          1.0,    # [1/s] gain holding each drone on its offset
    # CHANGE 2026-09-21 (F-17, approved by user): closing-speed guard (code_swarm_go2).
    # Acts only when a pair is closer than its stopping distance
    #   guard_d_min + v_close^2 / (2 guard_a_brake) + v_close * guard_tau
    # and closing. a_brake 6 m/s^2 is below both our slew limit (a_max 8)
    # and PX4's tilt-limited ~9.8 m/s^2; tau 0.3 s covers the ~0.15 s
    # estimate lag plus one 0.1 s tick. False = old behaviour.
    'guard_enabled':        True,
    'guard_d_min':          1.5,    # [m] hard floor; x500 body contact is < 0.5 m
    'guard_a_brake':        6.0,    # [m/s^2] braking assumed per drone
    'guard_tau':            0.3,    # [s] sensing + command latency
    'guard_k_push':         2.0,    # [1/s] push-apart gain inside guard_d_min
    # CHANGE 2026-09-21 (F-17, approved by user, engagement): stickiness for every discrete
    # engagement assignment. Measured: roles changed 16-30 times per drone
    # per minute and 13 of 14 contacts happened while engaged -- wing/wing,
    # main/wing, support/support -- each swap sending a drone across
    # another's path to a new target. 0 = old behaviour (recompute fresh).
    #   role_hysteresis: keep attacker/support/anchor unless the new
    #     optimum is this fraction cheaper (anchor and support score
    #     IDENTICALLY today, so they flipped on exact ties).
    #   subrole_hysteresis: the current main (or wing) keeps its sub-role
    #     unless another attacker is this fraction closer to the enemy.
    #   flank_swap_margin_m: wings keep their flanks unless their lateral
    #     order is reversed by more than this many metres.
    'role_hysteresis':      0.15,
    'subrole_hysteresis':   0.15,
    'flank_swap_margin_m':  3.0,
    'staging_speed_frac':   0.6,

    # collision avoidance (§7 "found but not requested" -- frozen pending
    # approval, exposed here only so trials can record what was used)
    'rho_safe':             3.0,
    'rho_obs_safe':         4.0,
    'rep_gain_drone':       2.0,
    'rep_gain_obstacle':    5.0,

    'a_max':                8.0,
    'rho_sensor':           10.0,
    'waypoint_advance_dist': 10.0,

    # flight-phase gate (F-7). takeoff_alt matches the z setpoint the
    # nodes publish; changing one without the other means the gate can
    # never be satisfied and the swarm never leaves the ground.
    'takeoff_alt':          10.0,
    'takeoff_alt_tol':      1.5,
    'takeoff_settle_ticks': 10,     # ~1 s held within tolerance at DT=0.1
    'k_alt':                1.0,    # P-gain, altitude-hold vertical velocity
    'v_z_max':              3.0,    # [m/s] climb/descend rate cap

    # Spawn geometry. 5 m, not the original 2 m: at 2 m the vehicles are
    # spawned closer together than their own formation spacing
    # (formation_d = 5.0) and closer than rho_safe (3.0), so the
    # collision-avoidance layer is fighting from tick 0 and the airframes
    # physically interfere while all five climb at once. That produced
    # `Preflight Fail: Attitude failure (roll)` -> failsafe -> RTL, and
    # ultimately crashed the Gazebo server inside ODE's collision
    # detector (aabbBound assertion). See optimizer/DECISIONS.md F-10.
    'spawn_spacing':        5.0,

    # SPAWN HEIGHT. 0.0 is correct, and was mistakenly changed to 0.25
    # before being reverted -- recorded here so it is not "fixed" again.
    #
    # x500_base/model.sdf places base_link at z=0.24 WITHIN the model, so
    # a model origin at z=0 already rests the airframe on its legs.
    # Raising the include pose to 0.25 lifts the whole model, the vehicle
    # drops on spawn, and it can settle tilted -- which shows up as
    # `Preflight Fail: Attitude failure (roll)` BEFORE any arming attempt,
    # followed by repeated `Arming denied`.
    'spawn_z':              0.0,
    'enemy_spawn':          [100.0, 100.0],
}


class Config:
    """Resolved configuration. Attribute access for every key in DEFAULTS."""

    def __init__(self, data: dict, source: str):
        self._data = data
        self.source = source
        for k, v in data.items():
            setattr(self, k, v)

        # Derived / unit-converted convenience values.
        self.omega_max = np.deg2rad(self.omega_max_deg)
        self.alpha_wing = np.deg2rad(self.alpha_wing_deg)
        self.alpha_faker = np.deg2rad(self.alpha_faker_deg)
        for k, v in FROZEN.items():
            setattr(self, k, v)

        self.NUM_DRONES = self.num_drones          # legacy alias
        self.spawn_enu = generate_spawn_positions(
            self.num_drones, max(self.spawn_spacing, self.formation_min_spacing),
            tuple(self.enemy_spawn), self.formation_d)

    def as_dict(self) -> dict:
        """Everything that was actually used, for the trial record."""
        out = dict(self._data)
        out.update({f'FROZEN_{k}': v for k, v in FROZEN.items()})
        return out

    def __repr__(self):
        return f'<Config N={self.num_drones} from {self.source}>'


def formation_radius(n: int, formation_d: float, min_spacing: float) -> float:
    """
    Patrol-ring radius for N drones (CHANGE 2026-09-21, F-17, approved by user).

    A regular N-gon of circumradius R has adjacent vertices 2R sin(pi/N)
    apart, so a FIXED R crowds the slots as N grows. Take the larger of
    formation_d and the radius that keeps adjacent slots min_spacing
    apart. min_spacing = 0 reproduces the old fixed-radius ring exactly.
    """
    if n <= 1:
        return 0.0
    return max(float(formation_d), float(min_spacing) / (2.0 * math.sin(math.pi / n)))


def generate_spawn_positions(n: int, spacing: float = 6.0,
                             enemy: tuple = (100.0, 100.0),
                             formation_d: float = 5.0) -> dict:
    """
    World-ENU spawn position per vehicle, for arbitrary N.

    CHANGE 2026-09-21 (F-17, approved by user): the swarm spawns ON its patrol ring --
    the same N-dependent radius (formation_radius) and the same
    minimum neighbour gap -- instead of on a square grid. On release the
    drones are already in formation (up to a rotation the Hungarian
    assignment absorbs), rather than every drone reshuffling from grid
    cells into ring slots at once. Centred on the origin; vertex 0 East.

    Whatever spawns the PX4 SITL processes MUST use these same numbers
    (via `--shell`), or every node's NED->ENU transform is offset from
    where the vehicle physically is -- see F-14 and verify_spawn.py.
    """
    R = formation_radius(n, formation_d, spacing)
    positions = {}
    for i in range(n):
        th = 2.0 * math.pi * i / n
        positions[f'px4_{i}'] = (round(R * math.cos(th), 3), round(R * math.sin(th), 3))
    positions[f'px4_{n}'] = (float(enemy[0]), float(enemy[1]))
    return positions


def enemy_name(n: int) -> str:
    """The enemy is always the (N+1)-th vehicle, i.e. index N."""
    return f'px4_{n}'


def _resolve_path(path=None):
    if path:
        return path
    env = os.environ.get('SWARM_CONFIG')
    if env:
        return env
    local = os.path.join(_HERE, DEFAULT_CONFIG_NAME)
    return local if os.path.exists(local) else None


def load(path=None) -> Config:
    data = dict(DEFAULTS)
    resolved = _resolve_path(path)
    source = 'built-in defaults'

    if resolved and os.path.exists(resolved):
        if yaml is None:
            raise RuntimeError(
                f'{resolved} exists but PyYAML is not installed')
        with open(resolved) as fh:
            loaded = yaml.safe_load(fh) or {}

        frozen_hits = sorted(set(loaded) & set(FROZEN))
        if frozen_hits:
            raise ValueError(
                f'{resolved} tries to override §2-frozen mission specs '
                f'{frozen_hits}. These are not tunable -- see SPEC.md §2. '
                f'If a result depends on changing one, that is a finding '
                f'to report, not a value to change.')

        unknown = sorted(set(loaded) - set(DEFAULTS))
        if unknown:
            raise ValueError(
                f'{resolved} has unknown keys {unknown}; refusing to run '
                f'rather than silently ignoring a parameter you meant to set.')

        data.update(loaded)
        source = resolved

    return Config(data, source)


def _emit_shell(cfg: Config):
    """
    Shell-consumable spawn table for the PX4 SITL launch script, so the
    launcher and the nodes cannot disagree about where vehicles are.

    Emits:
        SWARM_N=5
        SWARM_ENEMY_INDEX=5
        SWARM_POSE_0="0,0,0"  # PX4_GZ_MODEL_POSE "x,y,z" = EAST,NORTH,UP
    """
    print(f'SWARM_N={cfg.num_drones}')
    print(f'SWARM_ENEMY_INDEX={cfg.num_drones}')
    for i in range(cfg.num_drones + 1):
        east, north = cfg.spawn_enu[f'px4_{i}']
        # CHANGE 2026-09-21 (F-14): PX4_GZ_MODEL_POSE is a Gazebo WORLD
        # pose, and the PX4 gz worlds are ENU (default.sdf declares
        # <world_frame_orientation>ENU</world_frame_orientation>; GZBridge
        # converts ENU->NED), so x = EAST, y = NORTH, z = UP.
        # This line used to emit "{north},{east}" under a comment calling
        # the pose "NED-ish" -- wrong, and introduced in Phase 1. Every
        # swarm drone then spawned mirrored across the diagonal from where
        # the nodes believed it was: 3.5-10.6 m off at 5 m spacing, one
        # real near-collision (0.38 m) invisible to collision avoidance,
        # and a "neutralization" declared with the nearest real drone
        # 8.7 m away (runs/repeat_1_phantomkill). The original hand-written
        # table and readME.txt had it right: px4_1 at "2,0" = 2 m EAST.
        # The z MUST be given explicitly -- see spawn_z in DEFAULTS.
        print(f'SWARM_POSE_{i}="{east},{north},{cfg.spawn_z}"')


def main(argv):
    cfg = load()
    if '--shell' in argv:
        _emit_shell(cfg)
        return 0
    print(f'source     : {cfg.source}')
    print(f'num_drones : {cfg.num_drones}  (+1 enemy = {cfg.num_drones + 1} vehicles)')
    print(f'spawns     :')
    for name, (e, n) in cfg.spawn_enu.items():
        tag = ' [enemy]' if name == enemy_name(cfg.num_drones) else ''
        print(f'   {name}: E={e:>8.2f}  N={n:>8.2f}{tag}')
    print(f'frozen     : {FROZEN}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
