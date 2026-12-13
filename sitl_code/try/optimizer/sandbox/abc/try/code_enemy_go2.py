import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
import os
import random

# CHANGE 2026-09-21 (Phase 2, deterministic seeding; approved by user): seed the enemy's
# RNG from ENEMY_SEED when the harness sets it, so parameter candidates
# can be compared on the SAME enemy draws (common random numbers) -- the
# wander target, its jitter, and max_patrol_ticks below. Must run before
# `class Params`, whose body draws max_patrol_ticks at import time.
# Unset (the manual readME workflow) = unseeded = exactly today's
# behaviour. Behaviour itself is untouched (SPEC §2 freezes it); only
# WHICH random draws occur becomes reproducible. Trajectories still
# diverge somewhat run-to-run through DDS/scheduling timing.
if os.environ.get('ENEMY_SEED'):
    random.seed(int(os.environ['ENEMY_SEED']))

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
from std_msgs.msg import Bool
import swarm_config
from gps_imu_sim import local_ned_to_world_enu, vel_ned_to_enu, vel_enu_to_ned


# Swarm patrol waypoints the enemy hunts around — world ENU (East, North)
SWARM_CHECKPOINTS = np.array([
    [-45.0,  10.0,  50.0,  60.0,  20.0, -20.0, -50.0],   # East
    [ 20.0,  45.0,  30.0, -10.0, -40.0, -35.0,  -5.0]    # North
])
NUM_WPS = SWARM_CHECKPOINTS.shape[1]

# Arena bounds matching waypoint extents + buffer (world ENU)
E_MIN, E_MAX = -200.0, 200.0
N_MIN, N_MAX = -200.0, 200.0


class Params:
    # §2-frozen: the intruder's behaviour is what's being defended
    # against, not a tunable. Sourced from swarm_config.FROZEN so a trial
    # config physically cannot override it (load() raises if one tries).
    e_acc            = swarm_config.FROZEN['DT']
    v_max            = swarm_config.FROZEN['enemy_v_max']
    rho_det          = swarm_config.FROZEN['enemy_rho_det']
    max_patrol_ticks = random.uniform(100, 150)
    rho_det_exit     = 25.0  # [m] exit-FLEE threshold -- see _locked_state
                              # below for why this needs to differ from
                              # rho_det rather than reusing one threshold.
    a_max            = 8.0   # [m/s^2] velocity-setpoint slew limit -- see
                              # code_swarm_go2.Params.a_max for the rationale.
    # Flight-phase gate (F-7), shared with the swarm via swarm_config so
    # both vehicles use the same takeoff altitude and tolerance.
    _c                   = swarm_config.load()
    takeoff_alt          = _c.takeoff_alt
    takeoff_alt_tol      = _c.takeoff_alt_tol
    takeoff_settle_ticks = _c.takeoff_settle_ticks
    k_alt                = _c.k_alt
    v_z_max              = _c.v_z_max


def saturate(v, limit):
    if not np.all(np.isfinite(v)):
        return np.zeros_like(v)
    nm = np.linalg.norm(v)
    if nm > limit and nm > 1e-5:
        return (v / nm) * limit
    return v.copy()


class EnemyNode(Node):
    def __init__(self):
        super().__init__('enemy_node')
        self.p = Params()

        # Swarm size comes from the shared config, never a literal
        # (SPEC.md §1.1(a)). With N hardcoded here, a trial at N=3 would
        # still average a five-drone centroid -- so the flee vector would
        # point away from two drones that aren't flying, and every trial
        # would be silently wrong rather than obviously broken.
        self.cfg = swarm_config.load()
        self.n   = self.cfg.num_drones
        self.enemy_name = swarm_config.enemy_name(self.n)

        # Initialise to known world-ENU spawn position
        from gps_imu_sim import DRONE_SPAWN_NP
        self.epos_2d   = DRONE_SPAWN_NP[self.enemy_name].copy()
        self.swarm_pos = {i: DRONE_SPAWN_NP[f'px4_{i}'].copy()
                          for i in range(self.n)}
        self.get_logger().info(
            f'[Enemy] N={self.n} swarm drones, self={self.enemy_name} '
            f'| config: {self.cfg.source}')

        self.patrol_target      = self._pick_wp_target()
        self._mode              = 'WANDER'
        self._log_throttle      = 0
        self.was_locked         = False
        self.ticks_since_target = 0

        # Set once the swarm confirms a kill (see neutralized_cb). Checked
        # at the top of control_loop so the enemy goes idle instead of
        # wandering/fleeing forever with no swarm left to react to it.
        self._neutralized = False
        self._prev_vel    = np.zeros(2)
        # CHANGE 2026-09-14 (F-5): arm-retry bookkeeping.
        self._arm_attempts = 0
        # CHANGE 2026-09-15 (F-7): flight-phase gate. Same rationale as
        # code_swarm_go2 -- commanding horizontal velocity before the
        # vehicle is off the ground drags and tumbles it.
        self._alt          = 0.0
        self._airborne     = False
        self._alt_ok_ticks = 0
        self._offboard_handover = False

        # Same class of issue as the swarm's engage/disengage flapping:
        # a single-threshold "locked" check recomputed fresh every tick has
        # no dead-band, so if the swarm sits right at rho_det the enemy
        # would flicker FLEE<->WANDER (and therefore its velocity target)
        # every tick. _locked_state makes it a Schmitt trigger: entry at
        # rho_det, exit only once ALL swarm drones are beyond rho_det_exit.
        self._locked_state = False

        qos = QoSProfile(
            reliability  = ReliabilityPolicy.BEST_EFFORT,
            durability   = DurabilityPolicy.VOLATILE,
            history      = HistoryPolicy.KEEP_LAST,
            depth        = 5
        )

        self.create_subscription(
            VehicleLocalPosition,
            f'/{self.enemy_name}/fmu/out/vehicle_local_position_v1',
            self.own_pos_cb, qos
        )
        for i in range(self.n):
            self.create_subscription(
                VehicleLocalPosition,
                f'/px4_{i}/fmu/out/vehicle_local_position_v1',
                lambda msg, idx=i: self.swarm_pos_cb(msg, idx),
                qos
            )

        # Matches the latched publisher in code_swarm_go2.SwarmNode --
        # RELIABLE + TRANSIENT_LOCAL so a kill message published before
        # this node finishes subscribing (or a brief dropout) still
        # arrives, since this fires at most once per run and must not be
        # missed.
        neutralize_qos = QoSProfile(
            reliability = ReliabilityPolicy.RELIABLE,
            durability  = DurabilityPolicy.TRANSIENT_LOCAL,
            history     = HistoryPolicy.KEEP_LAST,
            depth       = 1
        )
        self.create_subscription(
            Bool, '/enemy/neutralized', self.neutralized_cb, neutralize_qos
        )

        self.pub_mode = self.create_publisher(
            OffboardControlMode,
            f'/{self.enemy_name}/fmu/in/offboard_control_mode', 10)
        self.pub_traj = self.create_publisher(
            TrajectorySetpoint,
            f'/{self.enemy_name}/fmu/in/trajectory_setpoint', 10)
        self.pub_cmd  = self.create_publisher(
            VehicleCommand,
            f'/{self.enemy_name}/fmu/in/vehicle_command', 10)

        self.timer   = self.create_timer(self.p.e_acc, self.control_loop)
        self.counter = 0

    # ── Callbacks ──────────────────────────────────────────────────────────────

    @staticmethod
    def _valid_xy(msg) -> bool:
        # CHANGE 2026-09-14 (F-4): PX4 emits transient NaN / invalid
        # position samples during EKF resets and mode transitions.
        # Ingesting one here corrupts the swarm centroid, and therefore
        # the flee vector, for as long as it persists -- silently, since
        # NaN propagates through the norm comparisons without raising.
        return bool(msg.xy_valid) and np.isfinite(msg.x) and np.isfinite(msg.y)

    def own_pos_cb(self, msg):
        """Local NED -> world ENU via gps_imu_sim."""
        # Altitude tracked separately -- z can be valid while xy is not,
        # and the flight-phase gate needs altitude during the climb.
        if msg.z_valid and np.isfinite(msg.z):
            self._alt = -float(msg.z)          # PX4 NED: z is DOWN
        if not self._valid_xy(msg):
            return
        self.epos_2d = local_ned_to_world_enu(msg.x, msg.y, self.enemy_name)

    def swarm_pos_cb(self, msg, idx):
        """Local NED -> world ENU for each swarm drone."""
        if not self._valid_xy(msg):
            return
        self.swarm_pos[idx] = local_ned_to_world_enu(msg.x, msg.y, f'px4_{idx}')

    def neutralized_cb(self, msg):
        if msg.data and not self._neutralized:
            self._neutralized = True
            self.get_logger().info('[Enemy] Neutralized — disarming and going idle')

    # ── Patrol target helpers ──────────────────────────────────────────────────

    def _pick_wp_target(self):
        """Pick a jittered world-ENU target near a random swarm waypoint."""
        wp = SWARM_CHECKPOINTS[:, random.randint(0, NUM_WPS - 1)]
        jitter    = np.array([random.uniform(-8.0, 8.0), random.uniform(-8.0, 8.0)])
        candidate = wp + jitter
        candidate[0] = np.clip(candidate[0], E_MIN, E_MAX)
        candidate[1] = np.clip(candidate[1], N_MIN, N_MAX)
        return candidate

    def pick_patrol_target(self, swarm_centroid):
        """Find a waypoint-vicinity target not inside the swarm's detection range."""
        for _ in range(10):
            candidate = self._pick_wp_target()
            if np.linalg.norm(candidate - swarm_centroid) > self.p.rho_det:
                return candidate
        return candidate   # fallback

    def send_command_full(self, cmd, param1=0.0, param2=0.0, param7=0.0):
        """send_command plus param7 -- NAV_TAKEOFF carries altitude there."""
        msg = VehicleCommand()
        msg.command = cmd
        msg.param1, msg.param2, msg.param7 = param1, param2, param7
        msg.target_system    = self.n + 1
        msg.target_component = 1
        msg.source_system    = 255
        self.pub_cmd.publish(msg)

    def send_command(self, cmd, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = cmd
        msg.param1, msg.param2 = param1, param2
        # MAVLink system IDs are 1-based; the enemy is vehicle index N.
        msg.target_system    = self.n + 1
        msg.target_component = 1
        msg.source_system    = 255
        self.pub_cmd.publish(msg)

    # ── Main control loop ──────────────────────────────────────────────────────

    def control_loop(self):
        # ── Neutralized: go idle instead of running the normal
        # wander/flee logic. Not a hard rclpy.shutdown() from inside a
        # timer callback (unsafe mid-callback) — instead publish a
        # zero-velocity setpoint, disarm, and cancel the timer so the
        # node stops acting but exits its callback cleanly.
        if self._neutralized:
            mode_msg = OffboardControlMode()
            # Pure velocity control -- see the main publish path below.
            mode_msg.position, mode_msg.velocity = False, True
            self.pub_mode.publish(mode_msg)

            traj_msg = TrajectorySetpoint()
            traj_msg.position = [float('nan')] * 3
            traj_msg.velocity = [0.0, 0.0, 0.0]   # stop and hold
            traj_msg.yaw      = float('nan')   # never command absolute yaw directly
            traj_msg.yawspeed = 0.0
            self.pub_traj.publish(traj_msg)

            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
            self.timer.cancel()
            return

        dpos_2d       = np.column_stack([self.swarm_pos[i] for i in range(self.n)])
        swarm_centroid = np.mean(dpos_2d, axis=1)

        locked_now = any(
            np.linalg.norm(self.epos_2d - dpos_2d[:, i]) < self.p.rho_det
            for i in range(self.n)
        )
        clearly_safe = all(
            np.linalg.norm(self.epos_2d - dpos_2d[:, i]) > self.p.rho_det_exit
            for i in range(self.n)
        )
        self._locked_state = (not clearly_safe) if self._locked_state else locked_now
        locked = self._locked_state

        if locked:
            # ── FLEE MODE ────────────────────────────────────────────────────
            self._mode  = 'FLEE'
            flee_vec    = self.epos_2d - swarm_centroid

            # Boundary repulsion — keep enemy inside arena while fleeing
            margin = 8.0
            b_rep  = np.zeros(2)
            if self.epos_2d[0] < E_MIN + margin: b_rep[0] += self.p.v_max   # push East
            if self.epos_2d[0] > E_MAX - margin: b_rep[0] -= self.p.v_max   # push West
            if self.epos_2d[1] < N_MIN + margin: b_rep[1] += self.p.v_max   # push North
            if self.epos_2d[1] > N_MAX - margin: b_rep[1] -= self.p.v_max   # push South

            vel_enu = saturate(1.5 * flee_vec + b_rep, self.p.v_max)
            self.was_locked = True

        else:
            # ── WANDER MODE ──────────────────────────────────────────────────
            self._mode = 'WANDER'
            if self.was_locked:
                self.patrol_target      = self.pick_patrol_target(swarm_centroid)
                self.ticks_since_target = 0
                self.was_locked         = False
                self.get_logger().info(
                    f'[Enemy] Escaped — new patrol target ENU '
                    f'({self.patrol_target[0]:.1f}, {self.patrol_target[1]:.1f})')

            reached = np.linalg.norm(self.epos_2d - self.patrol_target) < 3.0
            stuck   = self.ticks_since_target > self.p.max_patrol_ticks
            if reached or stuck:
                reason             = 'reached' if reached else 'timeout'
                self.patrol_target = self.pick_patrol_target(swarm_centroid)
                self.ticks_since_target = 0
                self.get_logger().info(
                    f'[Enemy] New patrol target ({reason}) ENU '
                    f'({self.patrol_target[0]:.1f}, {self.patrol_target[1]:.1f})')

            nav     = self.patrol_target - self.epos_2d
            vel_enu = saturate(1.0 * nav, 3.0)
            self.ticks_since_target += 1

        # ── Periodic status log (~every 5 s) ──────────────────────────────────
        self._log_throttle += 1
        if self._log_throttle >= 50:
            self._log_throttle = 0
            self.get_logger().info(
                f'[Enemy] mode={self._mode} | '
                f'ENU pos=({self.epos_2d[0]:.1f}, {self.epos_2d[1]:.1f}) | '
                f'target=({self.patrol_target[0]:.1f}, {self.patrol_target[1]:.1f}) | '
                f'vel_enu=({vel_enu[0]:.2f}, {vel_enu[1]:.2f}) | '
                f'swarm_c=({swarm_centroid[0]:.1f}, {swarm_centroid[1]:.1f})')

        # ── Flight-phase gate (CHANGE 2026-09-15, F-7) ─────────────────────────
        # Hold horizontal velocity at zero until the vehicle has held
        # takeoff altitude for takeoff_settle_ticks. See code_swarm_go2
        # for why: lateral velocity commanded on the ground drags and
        # tumbles the airframe, which wrecks the attitude estimate.
        if not self._airborne:
            if abs(self._alt - self.p.takeoff_alt) <= self.p.takeoff_alt_tol:
                self._alt_ok_ticks += 1
                if self._alt_ok_ticks >= self.p.takeoff_settle_ticks:
                    self._airborne = True
                    self.get_logger().info(
                        f'[Enemy] airborne at {self._alt:.1f} m — mission released')
            else:
                self._alt_ok_ticks = 0
            vel_enu = np.zeros(2)

        # ── Publish mode ───────────────────────────────────────────────────────
        mode_msg = OffboardControlMode()
        # PURE VELOCITY CONTROL on all three axes -- no mixing.
        # (CHANGE 2026-09-15, F-9, supersedes F-3.) The previous mixed
        # setpoint (NaN x/y velocity + finite z position) was not accepted
        # by PX4 v1.17: the vehicle armed, never climbed, and was shut
        # down by "Disarmed by auto preflight disarming". See
        # code_swarm_go2 for the full reasoning.
        mode_msg.position, mode_msg.velocity = False, True
        self.pub_mode.publish(mode_msg)

        # ── Slew-rate limit -- same rationale as the swarm node: FLEE<->WANDER
        # (or a fresh patrol-target pick) can flip vel_enu's direction and
        # magnitude outright; don't hand PX4 that discontinuity directly.
        dv = vel_enu - self._prev_vel
        dv_norm = np.linalg.norm(dv)
        max_dv = self.p.a_max * self.p.e_acc
        if dv_norm > max_dv and dv_norm > 1e-9:
            dv = dv / dv_norm * max_dv
        vel_enu = self._prev_vel + dv
        self._prev_vel = vel_enu.copy()

        # ── Publish setpoint (ENU velocity -> PX4 NED) ────────────────────────
        ned_vx, ned_vy = vel_enu_to_ned(vel_enu)

        alt_err  = self.p.takeoff_alt - self._alt
        climb_up = float(np.clip(self.p.k_alt * alt_err,
                                 -self.p.v_z_max, self.p.v_z_max))

        traj_msg = TrajectorySetpoint()
        traj_msg.position = [float('nan')] * 3
        # PX4 NED: vz is DOWN-positive, so climbing is negative.
        traj_msg.velocity = [ned_vx, ned_vy, -climb_up]
        # DIAGNOSTIC 2026-09-15 (F-11): explicit yaw instead of NaN.
        # Everything else in this setpoint is now finite; yaw was the last
        # NaN left. Isolation testing (one vehicle, one node, nothing else
        # on the bus) still produced a vehicle that took off, flipped and
        # slid at 11 m/s while commanded to zero -- so the fault is in the
        # setpoint itself, and this is the remaining ambiguous field.
        traj_msg.yaw      = 0.0            # hold North
        traj_msg.yawspeed = 0.0
        self.pub_traj.publish(traj_msg)

        # Switch to OFFBOARD before arming -- see code_swarm_go2 for why.
        # CHANGE 2026-09-14 (F-5/F-6): bounded open-loop arm retry, rather
        # than a single shot at counter == 60. A lost race on a health
        # check used to leave the vehicle grounded for the whole trial
        # with no error anywhere. Both commands are idempotent, so this
        # needs no confirmation channel -- see code_swarm_go2 for why the
        # obvious one (VehicleStatus) is unusable on this setup.
        # F-12 (PX4-managed NAV_TAKEOFF then handover) was tried and
        # REVERTED: it was chasing the wrong cause. The real fault was
        # F-13 -- vehicles spawning 0.24 m underground because
        # PX4_GZ_MODEL_POSE defaults z to 0 and overrides the model's own
        # resting pose. Offboard-from-ground is fine once the airframe
        # actually starts on top of the ground rather than inside it.
        if 50 <= self.counter <= 250 and self.counter % 20 == 0:
            self._arm_attempts += 1
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.send_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = EnemyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
