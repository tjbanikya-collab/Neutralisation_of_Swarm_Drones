import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Bool

import patrol_behaviour
import Neutralization_Behaviour
import camera_cueing
import lidar_perception
import drone_profiles
import swarm_config
from gps_imu_sim import (local_ned_to_world_enu, vel_ned_to_enu, vel_enu_to_ned,
                          heading_ned_to_yaw_enu)

# Resolved once at import; every module that needs to agree about N or
# about a tunable reads this same object (SPEC.md §1.1(a)).
_CFG = swarm_config.load()

# Waypoint advance threshold - MISSION LOGIC, not a sensor range.
WAYPOINT_ADVANCE_DIST = _CFG.waypoint_advance_dist


class Params:
    """Behaviour parameters, sourced from swarm_config.

    Values are no longer literals here so the optimizer can vary them
    per-trial by writing a YAML and pointing $SWARM_CONFIG at it, with
    no code edits. Defaults in swarm_config.DEFAULTS reproduce exactly
    the values that used to be hardcoded in this class, so an
    unconfigured run behaves identically to before.

    §2-frozen specs (v_max, rho_kill, DT) come from swarm_config.FROZEN
    and cannot be overridden by a trial config -- load() raises if one
    tries. See SPEC.md §2.
    """
    NUM_DRONES    = _CFG.num_drones
    DT            = _CFG.DT          # §2-frozen
    v_max         = _CFG.v_max       # §2-frozen
    rho_det_max   = _CFG.rho_det_max # TF03 sensor range: raw LiDAR detection trigger only.
                             # This is NOT the tactical engagement radius any more --
                             # a raw detection now has to survive the camera-confirm
                             # dwell below before it's treated as a real contact.
    rho_det_min   = _CFG.rho_det_min  # TF03 blind-zone floor (0.1 m rated min range + 0.4 m
                             # safety margin). Below this, a raw detection can't be
                             # trusted and is excluded from detection counts.

    # ── Mode-switch hysteresis thresholds ───────────────────────────────────
    # Two separate distances prevent the swarm from vibrating when the enemy
    # sits near the boundary (Schmitt-trigger / dead-band pattern):
    #   rho_engage    — enemy must be CLOSER than this to ENTER neutralization.
    #   rho_disengage — enemy must be FARTHER than this to EXIT back to patrol.
    # The dead-band between them (80–100 m) latches the current mode so a
    # small oscillation in enemy range cannot flip the mode every tick.
    rho_engage    = _CFG.rho_engage     # [m] enter-neutralization threshold
    rho_disengage = _CFG.rho_disengage  # [m] exit-neutralization threshold

    # ── Risk/futility dead-band (SPEC §3.2, DECISIONS S-4) ──────────────
    # These used to be single thresholds (risk_trail >= 0.85, futility >
    # 0.7) applied identically on the entry and exit branches -- i.e. no
    # dead-band at all on either quantity, so a swarm sitting near the
    # boundary could abort an engagement it had just entered. Now
    # two-sided, same Schmitt-trigger pattern as rho_engage/rho_disengage:
    # ENTER needs the value below *_enter, EXIT needs it above *_exit.
    # CHANGE 2026-09-24 (approved by user): futility now has a real
    # dead-band by default (enter 0.7 / exit 0.8) and a new progress-based
    # definition -- see Neutralization_Behaviour.futility_cal. risk_trail
    # still enter == exit (0.85).
    risk_trail_enter = _CFG.risk_trail_enter
    risk_trail_exit  = _CFG.risk_trail_exit
    futility_enter   = _CFG.futility_enter
    futility_exit    = _CFG.futility_exit
    futility_dist_scale  = _CFG.futility_dist_scale
    futility_window_s    = _CFG.futility_window_s
    futility_closing_ref = _CFG.futility_closing_ref
    # CHANGE 2026-09-24 (approved by user): range-based PP/DP dead-band,
    # team-reduction threshold, wing blocking -- see swarm_config.
    dp_range_enter       = _CFG.dp_range_enter
    dp_range_exit        = _CFG.dp_range_exit
    reduced_team_risk    = _CFG.reduced_team_risk
    wing_mode            = _CFG.wing_mode
    block_standoff       = _CFG.block_standoff
    block_ready_tol      = _CFG.block_ready_tol
    block_max_wait_s     = _CFG.block_max_wait_s
    block_close_speed    = _CFG.block_close_speed
    block_orbit_step_deg = _CFG.block_orbit_step_deg
    block_brake_accel    = _CFG.block_brake_accel
    # CHANGE 2026-09-24 (approved by user): previously-unread config keys.
    staging_speed_frac   = _CFG.staging_speed_frac
    formation_margin     = _CFG.formation_margin
    cutoff_radius_scale  = _CFG.cutoff_radius_scale
    cutoff_radius_min    = _CFG.cutoff_radius_min
    cutoff_radius_max    = _CFG.cutoff_radius_max

    # ── Flight-phase gate (F-7) ─────────────────────────────────────────
    takeoff_alt          = _CFG.takeoff_alt
    takeoff_alt_tol      = _CFG.takeoff_alt_tol
    takeoff_settle_ticks = _CFG.takeoff_settle_ticks
    k_alt                = _CFG.k_alt
    v_z_max              = _CFG.v_z_max

    rho_kill      = _CFG.rho_kill    # §2-frozen
    rho_safe      = _CFG.rho_safe
    formation_d   = _CFG.formation_d
    # CHANGE 2026-09-21 (F-17, approved by user): N-dependent formation geometry -- see
    # swarm_config DEFAULTS and patrol_behaviour.calculate_dynamic_formation.
    formation_min_spacing   = _CFG.formation_min_spacing
    formation_lookahead_max = _CFG.formation_lookahead_max
    formation_hysteresis    = _CFG.formation_hysteresis
    patrol_mode             = _CFG.patrol_mode
    # CHANGE 2026-09-21 (F-17, approved by user): closing-speed guard -- see control_loop.
    guard_enabled  = _CFG.guard_enabled
    guard_d_min    = _CFG.guard_d_min
    guard_a_brake  = _CFG.guard_a_brake
    guard_tau      = _CFG.guard_tau
    guard_k_push   = _CFG.guard_k_push
    formation_speed_frac    = _CFG.formation_speed_frac
    formation_k             = _CFG.formation_k
    # CHANGE 2026-09-21 (F-17, approved by user, engagement stickiness) -- see swarm_config.
    role_hysteresis     = _CFG.role_hysteresis
    subrole_hysteresis  = _CFG.subrole_hysteresis
    flank_swap_margin_m = _CFG.flank_swap_margin_m
    rho_sensor    = _CFG.rho_sensor
    rho_obs_safe  = _CFG.rho_obs_safe
    rep_gain_drone    = _CFG.rep_gain_drone
    rep_gain_obstacle = _CFG.rep_gain_obstacle
    a_max         = _CFG.a_max  # [m/s^2] velocity-setpoint slew limit -- caps how
                             # fast a commanded velocity can change tick to
                             # tick so a mode/role switch can't hand PX4 a
                             # discontinuous setpoint (see slew_limit below).
    omega_max     = _CFG.omega_max     # yaw-rate cap for camera cueing -- TBD:
                                        # verify against actual airframe capability
    k_yaw         = _CFG.k_yaw         # P-gain, yaw-rate control law (Eq. 4.7)
    confirm_ticks = _CFG.confirm_ticks # LiDAR-detect -> camera-confirm dwell time,
                                        # ~1 s at DT=0.1 -- TBD: tune against real
                                        # scan-rate/false-positive rate once measured


class SwarmNode(Node):
    def __init__(self):
        super().__init__('swarm_node')
        self.p      = Params()
        self._pos_received = set()
        self.drones = [f'px4_{i}' for i in range(self.p.NUM_DRONES)]
        self.drone_states = {
            d: {'pos': np.zeros(2), 'vel': np.zeros(2)} for d in self.drones
        }
        self.drone_yaw = {d: 0.0 for d in self.drones}
        self._last_pos_tick = {d: -1 for d in self.drones}

        # Fixed per-drone camera boresight offsets (body frame, rad),
        # evenly distributed around 2π so every drone covers a unique arc.
        # select_cueing_drones re-tasks whichever drone/camera combination is
        # cheapest to slew onto a detection every tick, so this mapping does
        # not need to match physical drone "slot" roles.
        n = self.p.NUM_DRONES
        self.cam_boresights = {
            i: (2.0 * np.pi * i / n) for i in range(n)
        }

        # ── Enemy perception state ──────────────────────────────────────────
        self.tracker             = lidar_perception.EnemyTracker()
        self.epos_2d             = np.array([1000.0, 1000.0])
        self.evel_2d             = np.zeros(2)
        self.track_confidence    = 0.0
        self.enemy_active        = True
        self.enemy_data_received = False
        self.current_wp_idx      = 0
        self._wp_initialized     = False
        self._engaging           = False
        self._confirm_ticks_elapsed = 0
        self._confirmed          = False
        self._cue_ticks_elapsed  = 0
        self._prev_vel_cmd = {d: np.zeros(2) for d in self.drones}
        self._guard_hits = 0   # CHANGE (F-17, approved by user): ticks x pairs the guard acted

        self.dynamic_obstacles  = []

        # Fitness-based role allocation (role_allocation.py) reads a
        # profile per drone. Homogeneous multicopter swarm for now --
        # every profile is identical; see drone_profiles.py for why
        # heterogeneity (e.g. fixed-wing) is deferred rather than built
        # in here.
        self.profiles = drone_profiles.default_profiles(self.p.NUM_DRONES)

        self.pubs = {}
        qos = QoSProfile(
            reliability  = ReliabilityPolicy.BEST_EFFORT,
            durability   = DurabilityPolicy.VOLATILE,
            history      = HistoryPolicy.KEEP_LAST,
            depth        = 5
        )

        # CHANGE 2026-09-14 (F-5/F-6): arming is retried open-loop.
        #
        # This deliberately does NOT subscribe to VehicleStatus to confirm
        # arming. The installed px4_msgs and PX4 v1.17 disagree on that
        # message's FIELDS (px4_msgs adds nav_state_display,
        # accepts_offboard_setpoints and traffic_avoidance_system_present,
        # and drops failure_detector_status), so the DDS types are
        # incompatible and the subscription can never match. Adding one
        # cost a whole trial: the callback never fired, so the vehicles
        # were considered permanently unarmed and the retry never stopped.
        # See optimizer/DECISIONS.md F-6 for the full message audit.
        for drone in self.drones:
            self.create_subscription(
                VehicleLocalPosition,
                # _v1 SUFFIX IS LOAD-BEARING -- do not "tidy" it away.
                # PX4 v1.17 publishes the VERSIONED topic name; the
                # unversioned name in dds_topics.yaml is the message name,
                # not the wire name. Subscribing without _v1 silently
                # receives nothing: every callback goes quiet, positions
                # stay frozen at spawn, and the swarm flies blind while
                # still publishing setpoints. This regressed once already
                # (cost ~2 days to diagnose) -- see optimizer/DECISIONS.md F-2.
                f'/{drone}/fmu/out/vehicle_local_position_v1',
                lambda msg, d=drone: self.pos_cb(msg, d),
                qos
            )
            self.pubs[drone] = {
                'mode': self.create_publisher(
                    OffboardControlMode,
                    f'/{drone}/fmu/in/offboard_control_mode', 10),
                'traj': self.create_publisher(
                    TrajectorySetpoint,
                    f'/{drone}/fmu/in/trajectory_setpoint', 10),
                'cmd':  self.create_publisher(
                    VehicleCommand,
                    f'/{drone}/fmu/in/vehicle_command', 10),
            }

        # NOTE (see documentation Ch. 3 "Open Items"): this still subscribes
        # to px4_5's own privileged ground-truth topic as a stand-in for the
        # real TF03 perception pipeline until that driver/message type is
        # selected. The friend-check + EnemyTracker filtering in enemy_cb
        # below are written against a noisy/lagged detection, not ground
        # truth, so the only thing that needs to change once real hardware
        # lands is *where* raw_pos comes from -- everything downstream
        # (tracker, confirm-gate, cueing, neutralization) already expects
        # an imperfect measurement.
        self.enemy_name = swarm_config.enemy_name(self.p.NUM_DRONES)
        self.create_subscription(
            VehicleLocalPosition,
            f'/{self.enemy_name}/fmu/out/vehicle_local_position_v1',  # _v1: see above
            self.enemy_cb, qos
        )
        self.create_subscription(
            PoseArray,
            '/environment/detected_obstacles',
            self.obstacle_cb, qos
        )

        # Latched (transient-local) topic telling the enemy node it has
        # been neutralized. RELIABLE + TRANSIENT_LOCAL rather than the
        # BEST_EFFORT/VOLATILE qos used above, since this only ever fires
        # once per kill and a dropped message would leave the enemy node
        # running forever -- a late-joining subscriber still needs to
        # see it too, hence the latch.
        neutralize_qos = QoSProfile(
            reliability = ReliabilityPolicy.RELIABLE,
            durability  = DurabilityPolicy.TRANSIENT_LOCAL,
            history     = HistoryPolicy.KEEP_LAST,
            depth       = 1
        )
        self.pub_neutralized = self.create_publisher(
            Bool, '/enemy/neutralized', neutralize_qos)

        self._loop_ms       = []
        self._loop_overruns = 0
        # CHANGE 2026-09-14 (F-4/F-5): telemetry-hygiene counters.
        self._rejected_samples = 0
        self._arm_attempts     = 0
        # CHANGE 2026-09-15 (F-7): flight-phase state.
        self._alt          = {d: 0.0 for d in self.drones}
        self._airborne     = {d: False for d in self.drones}
        self._alt_ok_ticks = {d: 0 for d in self.drones}

        self.get_logger().info(
            f'Swarm node up | N={self.p.NUM_DRONES} | config: {_CFG.source}')

        self.timer   = self.create_timer(self.p.DT, self.control_loop)
        self.counter = 0

    # Callbacks 

    def pos_cb(self, msg, drone):
        # CHANGE 2026-09-14 (F-4): validate before ingesting.
        # PX4 publishes transient NaN / invalid samples during EKF resets
        # and mode transitions -- 18 were recorded in one 30 s trial. A
        # single NaN poisons drone_states, propagates into dpos_2d, and
        # reaches the assignment cost matrix, where linear_sum_assignment
        # raises and kills the node.
        #
        # It was worse before that raise existed: the old brute-force
        # search compared with `cost < best_cost`, always False against
        # NaN, so it silently fell back to the identity permutation and
        # handed out scrambled formation slots with no error at all.
        #
        # Dropping the sample keeps the last good value; a genuine
        # dropout is already caught by the staleness watchdog in
        # _control_loop_body, so no new failure path is needed.
        # Altitude is tracked separately from the xy gate: z can be valid
        # while xy is not, and the flight-phase gate needs altitude even
        # during the climb, before the horizontal estimate has settled.
        if msg.z_valid and np.isfinite(msg.z):
            self._alt[drone] = -float(msg.z)      # PX4 NED: z is DOWN

        if not (msg.xy_valid and np.isfinite(msg.x) and np.isfinite(msg.y)):
            self._rejected_samples += 1
            return

        self.drone_states[drone]['pos'] = local_ned_to_world_enu(msg.x, msg.y, drone)
        if msg.v_xy_valid and np.isfinite(msg.vx) and np.isfinite(msg.vy):
            self.drone_states[drone]['vel'] = vel_ned_to_enu(msg.vx, msg.vy)
        if np.isfinite(msg.heading):
            self.drone_yaw[drone] = heading_ned_to_yaw_enu(msg.heading)
        self._pos_received.add(drone)
        self._last_pos_tick[drone] = self.counter

    def enemy_cb(self, msg):
        # CHANGE 2026-09-14 (F-4): same validity gate as pos_cb. An
        # invalid enemy fix would be fed straight into the tracker's
        # correct() step and corrupt the track estimate.
        if not (msg.xy_valid and np.isfinite(msg.x) and np.isfinite(msg.y)):
            self._rejected_samples += 1
            return

        raw_pos = local_ned_to_world_enu(msg.x, msg.y, self.enemy_name)

        # Geometric friend-check (see lidar_perception.is_friend docstring
        # for why this is not the same thing as MAVLink signing).
        friendly_positions = [self.drone_states[d]['pos'] for d in self.drones]
        if lidar_perception.is_friend(raw_pos, friendly_positions, tol=1.5):
            return

        self.tracker.correct(raw_pos, self.p.DT)
        self.enemy_data_received = True

    def obstacle_cb(self, msg):
        # Obstacles assumed to be published in world ENU already
        self.dynamic_obstacles = [
            np.array([pose.position.x, pose.position.y]) for pose in msg.poses
        ]

    # ── Command helper ─────────────────────────────────────────────────────────

    def send_command(self, drone, cmd, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = cmd
        msg.param1, msg.param2 = param1, param2
        msg.target_system    = int(drone.split('_')[1]) + 1
        msg.target_component = 1
        msg.source_system    = 255
        self.pubs[drone]['cmd'].publish(msg)

    # ── Main loop ──────────────────────────────────────────────────────────────

    def control_loop(self):
        # SPEC §1.1(b): per-tick wall-clock must be measured across the N
        # sweep. An overrun here doesn't just make the swarm sluggish --
        # it stalls the offboard setpoint stream, PX4 drops out of
        # offboard and fail-safes to RTL mid-trial, which then looks like
        # "the swarm doesn't corner well at N=8" rather than "the solver
        # missed its deadline". Measured, logged, and reported per §1.1(b)
        # rather than left to be inferred from bad results.
        _t_start = time.perf_counter()
        try:
            self._control_loop_body()
        finally:
            elapsed_ms = (time.perf_counter() - _t_start) * 1e3
            self._loop_ms.append(elapsed_ms)
            budget_ms = self.p.DT * 1e3
            if elapsed_ms > budget_ms:
                self._loop_overruns += 1
                self.get_logger().error(
                    f'CONTROL LOOP OVERRUN: {elapsed_ms:.1f} ms > '
                    f'{budget_ms:.0f} ms budget (N={self.p.NUM_DRONES}, '
                    f'overrun #{self._loop_overruns})')
            if self.counter % 100 == 0 and self._loop_ms:
                arr = np.array(self._loop_ms[-100:])
                self.get_logger().info(
                    f'[TIMING] N={self.p.NUM_DRONES} loop ms '
                    f'mean={arr.mean():.2f} p95={np.percentile(arr, 95):.2f} '
                    f'max={arr.max():.2f} budget={budget_ms:.0f} '
                    f'overruns={self._loop_overruns} '
                    f'arm_cmds={self._arm_attempts} '
                    f'rejected_samples={self._rejected_samples} '
                    f'guard_hits={self._guard_hits}')

    def _control_loop_body(self):
        # ── Collect world-ENU positions and velocities ──────────────────────
        dpos_2d = np.zeros((2, self.p.NUM_DRONES))
        dvel_2d = np.zeros((2, self.p.NUM_DRONES))
        for i, drone in enumerate(self.drones):
            dpos_2d[:, i] = self.drone_states[drone]['pos']
            dvel_2d[:, i] = self.drone_states[drone]['vel']

        # ── Staleness watchdog ────────────────────────────────────────────
        stale = [d for d in self.drones if self.counter - self._last_pos_tick[d] > 50]
        if stale:
            self.get_logger().warn(
                f'No position update for {stale} in 50+ ticks — check QoS/topic connectivity')

        swarm_center = np.mean(dpos_2d, axis=1)

        # ── Advance the enemy tracker: predict every tick, enemy_cb corrects it ──
        self.tracker.predict(self.p.DT)
        t_pos, t_vel, t_conf = self.tracker.get_state()
        if t_pos is not None:
            self.epos_2d, self.evel_2d, self.track_confidence = t_pos, t_vel, t_conf
        else:
            self.epos_2d = np.array([1000.0, 1000.0])
            self.evel_2d = np.zeros(2)
            self.track_confidence = 0.0

        # ── One-shot: find nearest patrol segment on first valid tick ───────
        if not self._wp_initialized and len(self._pos_received) == self.p.NUM_DRONES:
            min_dist = float('inf')
            for w in range(patrol_behaviour.NUM_WPS):
                xa = patrol_behaviour.SWARM_CHECKPOINTS[:, w]
                xb = patrol_behaviour.SWARM_CHECKPOINTS[
                    :, (w + 1) % patrol_behaviour.NUM_WPS]
                _, dist = patrol_behaviour.get_line_projection(
                    swarm_center, xa, xb)
                if dist < min_dist:
                    min_dist = dist
                    self.current_wp_idx = w
            self._wp_initialized = True
            self.get_logger().info(
                f'GPS-IMU init | swarm ENU centre '
                f'({swarm_center[0]:.1f}, {swarm_center[1]:.1f}) | '
                f'starting at WP {self.current_wp_idx}')

        # ── Waypoint advancement (mission logic, not a sensor) ─────────────────
        next_wp_idx = (self.current_wp_idx + 1) % patrol_behaviour.NUM_WPS
        target_wp   = patrol_behaviour.SWARM_CHECKPOINTS[:, next_wp_idx]
        dist_to_wp  = np.linalg.norm(swarm_center - target_wp)
        if dist_to_wp < WAYPOINT_ADVANCE_DIST:
            self.current_wp_idx = next_wp_idx
            self.get_logger().info(
                f'WP advanced to {self.current_wp_idx} '
                f'(dist was {dist_to_wp:.1f} m)')

        # ── Neutralization check ───────────────────────────────────────────────
        if self.enemy_active and self.enemy_data_received:
            for i in range(self.p.NUM_DRONES):
                if np.linalg.norm(dpos_2d[:, i] - self.epos_2d) <= self.p.rho_kill:
                    self.enemy_active = False
                    self._engaging    = False
                    self._confirmed   = False
                    self._confirm_ticks_elapsed = 0
                    Neutralization_Behaviour.reset_pre_attack()
                    self.tracker.reset()
                    self.get_logger().info('ENEMY NEUTRALIZED — returning to patrol')
                    # Tell the enemy node it's been neutralized so it can
                    # stop moving/publishing instead of wandering forever
                    # with no swarm left to react to it.
                    self.pub_neutralized.publish(Bool(data=True))
                    self.epos_2d = np.array([1000.0, 1000.0])
                    break

        # ── Risk trail, futility, and detection count ───────────────────────
        risk_trail = Neutralization_Behaviour.swarm_form(
            dpos_2d, self.current_wp_idx)
        # CHANGE 2026-09-24 (approved by user): t and p passed so futility
        # uses measured closing progress + the configured distance scale.
        futility = Neutralization_Behaviour.futility_cal(
            dpos_2d, self.epos_2d, self.evel_2d,
            t=self.counter * self.p.DT, p=self.p)

        # ── Hysteretic detection counts ───────────────────────────────────────
        # engage_count    : drones that see the enemy within rho_engage.
        #                   Used to ENTER neutralization mode (tight threshold).
        # disengage_count : drones for which the enemy is beyond rho_disengage
        #                   or inside the blind zone. When ALL drones agree the
        #                   enemy is out of range we EXIT neutralization (loose
        #                   threshold). The dead-band between the two thresholds
        #                   latches the current mode and eliminates vibration.
        engage_count    = 0
        disengage_count = 0
        if self.enemy_active and self.enemy_data_received:
            for i in range(self.p.NUM_DRONES):
                dist = np.linalg.norm(dpos_2d[:, i] - self.epos_2d)
                if self.p.rho_det_min < dist < self.p.rho_engage:
                    engage_count += 1
                if dist >= self.p.rho_disengage or dist <= self.p.rho_det_min:
                    disengage_count += 1

        # ── LiDAR-detect -> camera-confirm dwell ─────────────────────────────
        # A raw LiDAR detection alone doesn't flip the swarm into engagement
        # mode. It cues 1 (then, if it persists, up to 2) drones to yaw their
        # camera onto the bearing; only once that's held for confirm_ticks
        # does the contact count as confirmed and unlock the mode switch
        # below. This is the "yaw to confirm before committing" behaviour.
        # Camera cueing is triggered on engage_count (rho_engage) so that we
        # start confirming the contact at the same threshold used to commit
        # to engagement — not at the looser disengage boundary.
        # Camera-cueing cadence (1 vs 2 drones cued) is purely a sensor
        # concern and must not share state with the commit gate below --
        # it used to reuse _confirm_ticks_elapsed directly, which meant it
        # (harmlessly) rode along with a counter that, before the fix
        # below, was also driving the exit decision. Kept independent now
        # so cueing behaviour can't be perturbed by changes to the commit
        # gate's reset rules, or vice versa.
        cue_assignment = {}
        if self.enemy_active and self.enemy_data_received and engage_count > 0:
            yaws = [self.drone_yaw[d] for d in self.drones]
            self._cue_ticks_elapsed += 1
            n_cue = 1 if self._cue_ticks_elapsed < self.p.confirm_ticks // 2 \
                      else min(2, self.p.NUM_DRONES)
            cue_assignment = camera_cueing.select_cueing_drones(
                dpos_2d, yaws, self.epos_2d,
                [self.cam_boresights[i] for i in range(self.p.NUM_DRONES)],
                self.p.omega_max, n_select=n_cue)
        else:
            self._cue_ticks_elapsed = 0

        # Commit gate (_confirmed): "has a fresh contact been held for
        # confirm_ticks" -- this is an ENTRY gate only. It must only be
        # updated while patrolling. Previously it was also recomputed
        # (reset to False on any single tick with engage_count == 0) while
        # already engaging, AND wired into the engaging-exit condition
        # below -- since the enemy sits right at the rho_engage boundary
        # in practice, engage_count flickers to 0 almost every tick, which
        # flipped _confirmed and forced an immediate disengage, which
        # re-armed engage_count next tick, etc. That's the rapid
        # Engaging/Disengaged flapping seen in testing. Freezing this
        # counter while _engaging is True removes that coupling entirely;
        # it plays no further role until the swarm is back in patrol and
        # needs to reconfirm a new contact from scratch.
        if not self._engaging:
            if self.enemy_active and self.enemy_data_received and engage_count > 0:
                self._confirm_ticks_elapsed += 1
                self._confirmed = self._confirm_ticks_elapsed >= self.p.confirm_ticks
            else:
                self._confirm_ticks_elapsed = 0
                self._confirmed = False

        # Mode switch (hysteretic)
        # The threshold applied depends on the CURRENT mode so the boundary
        # the swarm must cross to change state is always on the "safe" side:
        #   Patrolling  → only commit to neutralization when engage_count > 0
        #                 AND the contact has been camera-confirmed (enemy
        #                 clearly within rho_engage = 80 m, held >= confirm_ticks).
        #   Engaging    → only abort back to patrol when ALL drones report the
        #                 enemy beyond rho_disengage = 100 m (or lost). This
        #                 is a pure range/state check -- no dependency on the
        #                 entry-side confirm counter, so a transient dip in
        #                 engage_count while still well inside the dead-band
        #                 cannot force an exit.
        # The dead-band between 80 m and 100 m holds the current mode stable.
        # risk_trail and futility now use separate enter/exit values too
        # (SPEC §3.2, DECISIONS S-4). Previously both branches tested the
        # same constants (0.85 / 0.7), so those two quantities had no
        # dead-band at all -- an engagement entered at risk_trail = 0.84
        # would abort the moment it ticked to 0.85, with nothing holding
        # the mode. Exit values are the LOOSER (higher) ones: once
        # committed, tolerate more formation drift / more apparent
        # futility before giving up than was required to commit.
        if self._engaging:
            # Currently in neutralization: use the LOOSE exit thresholds.
            enemy_out_of_range = (disengage_count == self.p.NUM_DRONES)
            in_patrol = (not self.enemy_active or
                         enemy_out_of_range or
                         risk_trail >= self.p.risk_trail_exit or
                         futility > self.p.futility_exit)
            # CHANGE 2026-09-22 (Phase 3, approved by user): record WHICH exit
            # condition(s) fired, for the mode-switch-cause metric (SPEC §5).
            # The log used to say only "Disengaged", so an abort by
            # risk_trail could not be told from one by futility. Logging
            # only -- in_patrol above is unchanged.
            _exit_causes = [name for name, hit in (
                ('enemy_lost', not self.enemy_active),
                ('out_of_range', enemy_out_of_range),
                ('risk_trail', risk_trail >= self.p.risk_trail_exit),
                ('futility', futility > self.p.futility_exit)) if hit]
        else:
            # Currently patrolling: use the TIGHT entry thresholds.
            in_patrol = (not self.enemy_active or
                         engage_count == 0 or
                         not self._confirmed or
                         risk_trail >= self.p.risk_trail_enter or
                         futility > self.p.futility_enter)
        try:
            if in_patrol:
                if self._engaging:
                    self._engaging = False
                    # Force a fresh camera-confirm dwell before the next
                    # engagement can commit -- without this, a disengage
                    # right at the 100 m boundary followed by the enemy
                    # drifting back under 80 m would instantly re-latch
                    # using the stale (already-True) confirm state instead
                    # of re-earning it.
                    self._confirm_ticks_elapsed = 0
                    self._confirmed = False
                    Neutralization_Behaviour.reset_pre_attack()
                    # CHANGE 2026-09-22 (Phase 3, approved by user): cause and
                    # the values behind it appended; the prefix is unchanged so
                    # existing log parsers still match.
                    self.get_logger().info(
                        f'Disengaged — back on patrol | cause={",".join(_exit_causes)} '
                        f'risk_trail={risk_trail:.3f} futility={futility:.3f} '
                        f'out_of_range={disengage_count}/{self.p.NUM_DRONES}')
                vel_cmds = patrol_behaviour.execute_patrol(
                    dpos_2d, self.current_wp_idx, self.p)
                _roles_log    = None  # all TRANSIT during patrol
                _sub_roles_log = {}
            else:
                if not self._engaging:
                    self._engaging = True
                    Neutralization_Behaviour._pre_attack_wp  = self.current_wp_idx
                    Neutralization_Behaviour._pre_attack_pos = dpos_2d.copy()
                    # CHANGE 2026-09-22 (Phase 3, approved by user): entry-side
                    # values appended (prefix unchanged), so each engagement's
                    # margin to the entry thresholds is on record.
                    self.get_logger().info(
                        f'Engaging enemy at ENU '
                        f'({self.epos_2d[0]:.1f}, {self.epos_2d[1]:.1f}) | '
                        f'risk_trail={risk_trail:.3f} futility={futility:.3f} '
                        f'in_range={engage_count}/{self.p.NUM_DRONES}')
                vel_cmds, _roles_log, _sub_roles_log = \
                    Neutralization_Behaviour.execute_neutralization(
                        dpos_2d, dvel_2d,
                        self.epos_2d, self.evel_2d,
                        risk_trail, self.p, self.current_wp_idx, self.profiles,
                        t=self.counter * self.p.DT)
                # CHANGE 2026-09-24 (approved by user): log wing-blocking
                # phase changes (position -> close, and why) for the metrics.
                _bp = Neutralization_Behaviour.get_block_phase()
                if _bp != getattr(self, '_last_block_phase', (None, None)):
                    self._last_block_phase = _bp
                    if _bp[0] is not None:
                        self.get_logger().info(
                            f'Block phase={_bp[0]} reason={_bp[1]}')
        except Exception as exc:
            self.get_logger().error(
                f'Mode-switch error: {exc} — falling back to patrol')
            vel_cmds = patrol_behaviour.execute_patrol(
                dpos_2d, self.current_wp_idx, self.p)
            _roles_log, _sub_roles_log = None, {}

        # Role-status log — throttled to once every 10 ticks, and only
        # while actually engaging. During patrol every drone is TRANSIT
        # by definition, so logging it every 10 ticks added noise without
        # information; skip the block entirely when _roles_log is None.
        # Format per drone: SUPPORT | ANCHOR | ATTACKER [main/wing/faker]
        _ROLE_NAMES = {1: 'ATTACKER', 2: 'SUPPORT', 3: 'ANCHOR'}
        if self.counter % 10 == 0 and _roles_log is not None:
            parts = []
            for i, drone in enumerate(self.drones):
                role_code = int(_roles_log[i])
                label = _ROLE_NAMES.get(role_code, '?')
                if role_code == 1:  # attacker — append sub-role
                    sub = _sub_roles_log.get(i, 'main')
                    label = f'ATTACKER [{sub}]'
                parts.append(f'{drone}={label}')
            self.get_logger().info('[ROLES] ' + ' | '.join(parts))

        # ── Avoidance layer (entirely in ENU) ──────────────────────────────────
        for i in range(self.p.NUM_DRONES):
            v_rep = np.zeros(2)
            for j in range(self.p.NUM_DRONES):
                if i == j:
                    continue
                dv = dpos_2d[:, i] - dpos_2d[:, j]
                dm = np.linalg.norm(dv)
                if 0 < dm < self.p.rho_safe:
                    v_rep += (dv / dm) * (self.p.rho_safe - dm) * self.p.rep_gain_drone

            v_obs = np.zeros(2)
            for obs in self.dynamic_obstacles:
                dv_obs = dpos_2d[:, i] - obs
                dm_obs = np.linalg.norm(dv_obs)
                if 0 < dm_obs < self.p.rho_obs_safe:
                    v_obs += (dv_obs / dm_obs) * (self.p.rho_obs_safe - dm_obs) \
                             * self.p.rep_gain_obstacle

            vel_cmds[:, i] = patrol_behaviour.saturate(
                vel_cmds[:, i] + v_rep + v_obs, self.p.v_max)

        # ── Slew-rate limit (per drone) ──────────────────────────────────────
        # A mode/role switch (patrol<->neutralization, or a sub-role
        # reassignment within neutralization) can hand a drone a velocity
        # target pointing a completely different direction from one tick to
        # the next. Publishing that discontinuity straight to PX4 forces the
        # position controller to demand near-instantaneous acceleration,
        # which is what was tripping the accel/EKF health checks. Cap the
        # change in commanded velocity to a_max per second instead.
        max_dv = self.p.a_max * self.p.DT
        for i, drone in enumerate(self.drones):
            dv = vel_cmds[:, i] - self._prev_vel_cmd[drone]
            dv_norm = np.linalg.norm(dv)
            if dv_norm > max_dv and dv_norm > 1e-9:
                dv = dv / dv_norm * max_dv
            vel_cmds[:, i] = self._prev_vel_cmd[drone] + dv
            self._prev_vel_cmd[drone] = vel_cmds[:, i].copy()

        # ── Closing-speed guard (CHANGE 2026-09-21, F-17, approved by user) ──────────────────
        # Applied LAST, after the slew limit, so it is not rate-limited.
        # The repulsion above acts only inside rho_safe (3 m) and weakly
        # (1 m/s at 2.5 m), then is saturated into a guidance command of up
        # to 10 m/s and slew-limited to 0.8 m/s per tick. Two drones closing
        # at 7 m/s -- measured -- need ~5-6 m to stop (latency + braking),
        # so contact was nearly guaranteed at engagement speeds whatever
        # the gains. This guard uses each pair's MEASURED closing speed:
        #   stop_dist = guard_d_min + v_close^2 / (2 guard_a_brake) + v_close * guard_tau
        # and, only while the pair is inside that distance AND closing,
        # removes this drone's commanded velocity component toward the
        # other (both drones do it, symmetrically). Slow or tangential
        # passes are untouched, so it costs nothing when no collision is
        # coming -- the avoidance-burden concern. Inside guard_d_min it
        # also pushes apart. The §7 repulsion gains above are unchanged.
        if getattr(self.p, 'guard_enabled', False):
            for i, drone in enumerate(self.drones):
                v = vel_cmds[:, i].copy()
                for j in range(self.p.NUM_DRONES):
                    if j == i:
                        continue
                    rel = dpos_2d[:, i] - dpos_2d[:, j]
                    d = float(np.linalg.norm(rel))
                    if d < 1e-6:
                        continue
                    nhat = rel / d
                    v_close = -float(np.dot(dvel_2d[:, i] - dvel_2d[:, j], nhat))
                    vc = max(v_close, 0.0)
                    stop = (self.p.guard_d_min + vc * vc / (2.0 * self.p.guard_a_brake)
                            + vc * self.p.guard_tau)
                    if d >= max(stop, self.p.guard_d_min):
                        continue
                    toward = -float(np.dot(v, nhat))
                    if toward > 0.0:
                        v = v + toward * nhat
                        self._guard_hits += 1
                    if d < self.p.guard_d_min:
                        v = v + nhat * (self.p.guard_d_min - d) * self.p.guard_k_push
                vel_cmds[:, i] = patrol_behaviour.saturate(v, self.p.v_max)
                self._prev_vel_cmd[drone] = vel_cmds[:, i].copy()

        # ── Yaw-rate commands for any drones cued this tick (Eq. 4.7) ───────
        yaw_rate_cmds = {}
        for i, yaw_target in cue_assignment.items():
            yaw_rate_cmds[i] = camera_cueing.yaw_rate_command(
                self.drone_yaw[self.drones[i]], yaw_target,
                self.p.k_yaw, self.p.omega_max)

        # ── Flight-phase gate (CHANGE 2026-09-15, F-7) ──────────────────────
        # Nothing in this node used to care whether a drone was on the
        # ground, climbing, or in level flight. From tick 0 it streamed
        # full mission velocity -- and execute_patrol saturates at v_max --
        # so the instant PX4 armed, each drone was told to fly sideways at
        # up to 10 m/s with its legs still on the ground. A multicopter
        # given that tips, drags and tumbles: the "beyblading" (~55
        # revolutions of thrash with near-zero NET rotation), the
        # Attitude-failure preflight errors, and the physically impossible
        # sub-ground altitudes all follow from it.
        #
        # A drone is MISSION-ready only once it has held takeoff altitude
        # for takeoff_settle_ticks consecutive ticks. Until then it gets
        # zero horizontal velocity and climbs on the altitude setpoint
        # alone. Gating per-drone rather than fleet-wide so one slow
        # climber doesn't hold up the others.
        released_now = set()
        for drone in self.drones:
            if self._airborne[drone]:
                continue
            if abs(self._alt[drone] - self.p.takeoff_alt) <= self.p.takeoff_alt_tol:
                self._alt_ok_ticks[drone] += 1
                if self._alt_ok_ticks[drone] >= self.p.takeoff_settle_ticks:
                    self._airborne[drone] = True
                    released_now.add(drone)
                    self.get_logger().info(
                        f'{drone} airborne at {self._alt[drone]:.1f} m '
                        f'— mission control released')
            else:
                self._alt_ok_ticks[drone] = 0
        # CHANGE 2026-10-01 (F-21, approved by user): re-solve the patrol slot
        # assignment on real positions at release (it was solved on the ground
        # with placeholder positions and held -> drones crossed at release).
        # The drone released this tick keeps zero horizontal velocity for this
        # one tick: vel_cmds above were computed with the old assignment.
        if released_now:
            patrol_behaviour.reset_patrol_assignment()

        for i, drone in enumerate(self.drones):
            if not self._airborne[drone] or drone in released_now:
                vel_cmds[:, i] = np.zeros(2)
                # CHANGE 2026-10-01 (F-21 part 2, approved by user): the slew
                # limiter above stored the UN-gated patrol command, so during
                # the climb each drone's _prev_vel_cmd ramped toward a hidden
                # (wrong-slot) target and at release it carried that stale
                # velocity for ~1.5 s (0.8 m/s per tick). Gated = at rest.
                self._prev_vel_cmd[drone] = np.zeros(2)

        # Camera cueing is gated on the same condition (SPEC §3.1: "must
        # not fire while the drone is still climbing to hold altitude").
        # Yawing an airframe that is still fighting for altitude is what
        # turned a climb into a tumble. Filtering the COMMANDS (not just
        # the assignment) because yaw_rate_cmds was already computed above.
        yaw_rate_cmds = {i: r for i, r in yaw_rate_cmds.items()
                         if self._airborne[self.drones[i]]}

        # ── Publish (ENU velocity -> PX4 NED at this point only) ──────────────
        for i, drone in enumerate(self.drones):
            # PURE VELOCITY CONTROL on all three axes -- no mixing.
            # (CHANGE 2026-09-15, F-9, supersedes F-3.)
            #
            # This previously sent a MIXED setpoint: NaN x/y (velocity)
            # with a finite z (position), under position=True. PX4 v1.17
            # did not accept that combination -- the vehicles armed, got
            # no usable setpoint, never climbed, and were shut down by
            # "Disarmed by auto preflight disarming". Flipping the flag
            # (F-3) only changed which half was ignored.
            #
            # Velocity in every axis removes the ambiguity: one control
            # type, one flag, every component finite. Altitude is held by
            # a P-controller on altitude error instead of a position
            # setpoint -- slightly more code here, but it is the mode PX4
            # actually honours, and it makes the climb rate explicit and
            # bounded rather than leaving it to the position controller.
            mode_msg = OffboardControlMode()
            mode_msg.position, mode_msg.velocity = False, True
            self.pubs[drone]['mode'].publish(mode_msg)

            ned_vx, ned_vy = vel_enu_to_ned(vel_cmds[:, i])

            alt_err = self.p.takeoff_alt - self._alt[drone]
            climb_up = float(np.clip(self.p.k_alt * alt_err,
                                     -self.p.v_z_max, self.p.v_z_max))

            traj_msg = TrajectorySetpoint()
            traj_msg.position = [float('nan')] * 3
            # PX4 NED: z/vz are DOWN-positive, so climbing is negative.
            traj_msg.velocity = [ned_vx, ned_vy, -climb_up]
            traj_msg.yaw      = float('nan')   # never command absolute yaw directly
            # CHANGE 2026-09-22 (F-19, approved by user): ENU -> NED sign flip.
            # yaw_rate_cmds are d(yaw_enu)/dt (counter-clockwise positive:
            # drone_yaw comes from heading_ned_to_yaw_enu), but PX4 reads
            # yawspeed as NED heading rate (clockwise positive) =
            # -d(yaw_enu)/dt. The velocities above go through
            # vel_enu_to_ned; the yaw rate never got the equivalent. Sent
            # unconverted, every cue turned the camera AWAY from the target
            # and held it there (measured: facing 150-180 deg away 92-94 %
            # of cued time, never within 15 deg). DECISIONS F-19.
            traj_msg.yawspeed = -float(yaw_rate_cmds.get(i, 0.0))
            self.pubs[drone]['traj'].publish(traj_msg)

            # Switch to OFFBOARD before arming -- setpoints have been
            # streaming since tick 0 so the mode switch is valid immediately,
            # and PX4 arms cleanly into a mode that's already consuming our
            # setpoints rather than momentarily arming into whatever mode it
            # was in before.
            #
            # CHANGE 2026-09-14 (F-5): retry instead of firing once.
            # This used to be a single arm command at counter == 60. One
            # transient health-check failure (e.g. a datalink check losing
            # a race with parameter setup) meant that drone silently never
            # armed and sat on the ground for the entire trial, while every
            # other health signal looked normal. Across an unattended
            # campaign that is a steady trickle of quietly-degraded runs.
            #
            # Open-loop and bounded: re-issue mode+arm every 2 s over a
            # fixed window rather than until a confirmation arrives.
            # Both commands are idempotent -- re-arming an armed vehicle
            # and re-selecting the mode it is already in are both no-ops --
            # so no feedback channel is needed, which matters because the
            # obvious one (VehicleStatus) is type-incompatible here (F-6).
            if 50 <= self.counter <= 250 and self.counter % 20 == 0:
                self._arm_attempts += 1
                self.send_command(
                    drone, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.send_command(
                    drone, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = SwarmNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
