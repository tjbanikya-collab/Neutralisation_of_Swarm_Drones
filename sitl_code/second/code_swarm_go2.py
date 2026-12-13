import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
from geometry_msgs.msg import PoseArray

import patrol_behaviour
import Neutralization_Behaviour
import camera_cueing
import lidar_perception
from gps_imu_sim import (local_ned_to_world_enu, vel_ned_to_enu, vel_enu_to_ned,
                          heading_ned_to_yaw_enu)

# Waypoint advance threshold - MISSION LOGIC, not a sensor range.
WAYPOINT_ADVANCE_DIST = 10.0


class Params:
    NUM_DRONES    = 4
    DT            = 0.1
    v_max         = 10.0
    rho_det_max   = 100.0   # TF03 sensor range: raw LiDAR detection trigger only.
                             # This is NOT the tactical engagement radius any more --
                             # a raw detection now has to survive the camera-confirm
                             # dwell below before it's treated as a real contact.
    rho_det_min   = 0.5     # TF03 blind-zone floor (0.1 m rated min range + 0.4 m
                             # safety margin). Below this, a raw detection can't be
                             # trusted and is excluded from detect_count.
    rho_kill      = 2.5
    rho_safe      = 3.0
    formation_d   = 5.0
    rho_sensor    = 10.0
    rho_obs_safe  = 4.0
    omega_max     = np.deg2rad(90.0)   # yaw-rate cap for camera cueing -- TBD:
                                        # verify against actual airframe capability
    k_yaw         = 1.5                # P-gain, yaw-rate control law (Eq. 4.7)
    confirm_ticks = 10                 # LiDAR-detect -> camera-confirm dwell time,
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

        # Fixed per-drone camera boresight offsets (body frame, rad):
        # front / right / back / left. This is only the reference "home"
        # direction -- select_cueing_drones re-tasks whichever drone/camera
        # combination is cheapest to slew onto a detection every tick, so
        # this mapping does not need to match physical drone "slot" roles.
        self.cam_boresights = {0: 0.0, 1: -np.pi / 2.0, 2: np.pi, 3: np.pi / 2.0}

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

        self.dynamic_obstacles  = []

        self.pubs = {}
        qos = QoSProfile(
            reliability  = ReliabilityPolicy.BEST_EFFORT,
            durability   = DurabilityPolicy.VOLATILE,
            history      = HistoryPolicy.KEEP_LAST,
            depth        = 5
        )

        for drone in self.drones:
            self.create_subscription(
                VehicleLocalPosition,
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
        # to px4_4's own privileged ground-truth topic as a stand-in for the
        # real TF03 perception pipeline until that driver/message type is
        # selected. The friend-check + EnemyTracker filtering in enemy_cb
        # below are written against a noisy/lagged detection, not ground
        # truth, so the only thing that needs to change once real hardware
        # lands is *where* raw_pos comes from -- everything downstream
        # (tracker, confirm-gate, cueing, neutralization) already expects
        # an imperfect measurement.
        self.create_subscription(
            VehicleLocalPosition,
            '/px4_4/fmu/out/vehicle_local_position_v1',
            self.enemy_cb, qos
        )
        self.create_subscription(
            PoseArray,
            '/environment/detected_obstacles',
            self.obstacle_cb, qos
        )

        self.timer   = self.create_timer(self.p.DT, self.control_loop)
        self.counter = 0

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def pos_cb(self, msg, drone):
        self.drone_states[drone]['pos'] = local_ned_to_world_enu(msg.x, msg.y, drone)
        self.drone_states[drone]['vel'] = vel_ned_to_enu(msg.vx, msg.vy)
        self.drone_yaw[drone] = heading_ned_to_yaw_enu(msg.heading)
        self._pos_received.add(drone)
        self._last_pos_tick[drone] = self.counter

    def enemy_cb(self, msg):
        raw_pos = local_ned_to_world_enu(msg.x, msg.y, 'px4_4')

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
                    self.epos_2d = np.array([1000.0, 1000.0])
                    break

        # ── Risk trail, futility, and detection count ───────────────────────
        risk_trail = Neutralization_Behaviour.swarm_form(
            dpos_2d, self.current_wp_idx)
        futility = Neutralization_Behaviour.futility_cal(
            dpos_2d, self.epos_2d, self.evel_2d)

        detect_count = 0
        if self.enemy_active and self.enemy_data_received:
            for i in range(self.p.NUM_DRONES):
                dist = np.linalg.norm(dpos_2d[:, i] - self.epos_2d)
                if self.p.rho_det_min < dist < self.p.rho_det_max:
                    detect_count += 1

        # ── LiDAR-detect -> camera-confirm dwell ─────────────────────────────
        # A raw LiDAR detection alone doesn't flip the swarm into engagement
        # mode. It cues 1 (then, if it persists, up to 2) drones to yaw their
        # camera onto the bearing; only once that's held for confirm_ticks
        # does the contact count as confirmed and unlock the mode switch
        # below. This is the "yaw to confirm before committing" behaviour.
        cue_assignment = {}
        if self.enemy_active and self.enemy_data_received and detect_count > 0:
            yaws = [self.drone_yaw[d] for d in self.drones]
            n_cue = 1 if self._confirm_ticks_elapsed < self.p.confirm_ticks // 2 \
                      else min(2, self.p.NUM_DRONES)
            cue_assignment = camera_cueing.select_cueing_drones(
                dpos_2d, yaws, self.epos_2d,
                [self.cam_boresights[i] for i in range(self.p.NUM_DRONES)],
                self.p.omega_max, n_select=n_cue)
            self._confirm_ticks_elapsed += 1
            self._confirmed = self._confirm_ticks_elapsed >= self.p.confirm_ticks
        else:
            self._confirm_ticks_elapsed = 0
            self._confirmed = False

        # ── Mode switch ────────────────────────────────────────────────────────
        in_patrol = (not self.enemy_active or
                     detect_count == 0 or
                     not self._confirmed or
                     risk_trail >= 0.85 or
                     futility > 0.7)
        try:
            if in_patrol:
                if self._engaging:
                    self._engaging = False
                    Neutralization_Behaviour.reset_pre_attack()
                    self.get_logger().info('Disengaged — back on patrol')
                vel_cmds = patrol_behaviour.execute_patrol(
                    dpos_2d, self.current_wp_idx, self.p)
            else:
                if not self._engaging:
                    self._engaging = True
                    Neutralization_Behaviour._pre_attack_wp  = self.current_wp_idx
                    Neutralization_Behaviour._pre_attack_pos = dpos_2d.copy()
                    self.get_logger().info(
                        f'Engaging enemy at ENU '
                        f'({self.epos_2d[0]:.1f}, {self.epos_2d[1]:.1f})')
                vel_cmds = Neutralization_Behaviour.execute_neutralization(
                    dpos_2d, dvel_2d,
                    self.epos_2d, self.evel_2d,
                    risk_trail, self.p, self.current_wp_idx,
                    t=self.counter * self.p.DT)
        except Exception as exc:
            self.get_logger().error(
                f'Mode-switch error: {exc} — falling back to patrol')
            vel_cmds = patrol_behaviour.execute_patrol(
                dpos_2d, self.current_wp_idx, self.p)

        # ── Avoidance layer (entirely in ENU) ──────────────────────────────────
        for i in range(self.p.NUM_DRONES):
            v_rep = np.zeros(2)
            for j in range(self.p.NUM_DRONES):
                if i == j:
                    continue
                dv = dpos_2d[:, i] - dpos_2d[:, j]
                dm = np.linalg.norm(dv)
                if 0 < dm < self.p.rho_safe:
                    v_rep += (dv / dm) * (self.p.rho_safe - dm) * 2.0

            v_obs = np.zeros(2)
            for obs in self.dynamic_obstacles:
                dv_obs = dpos_2d[:, i] - obs
                dm_obs = np.linalg.norm(dv_obs)
                if 0 < dm_obs < self.p.rho_obs_safe:
                    v_obs += (dv_obs / dm_obs) * (self.p.rho_obs_safe - dm_obs) * 5.0

            vel_cmds[:, i] = patrol_behaviour.saturate(
                vel_cmds[:, i] + v_rep + v_obs, self.p.v_max)

        # ── Yaw-rate commands for any drones cued this tick (Eq. 4.7) ───────
        yaw_rate_cmds = {}
        for i, yaw_target in cue_assignment.items():
            yaw_rate_cmds[i] = camera_cueing.yaw_rate_command(
                self.drone_yaw[self.drones[i]], yaw_target,
                self.p.k_yaw, self.p.omega_max)

        # ── Publish (ENU velocity -> PX4 NED at this point only) ──────────────
        for i, drone in enumerate(self.drones):
            mode_msg = OffboardControlMode()
            mode_msg.position, mode_msg.velocity = False, True
            self.pubs[drone]['mode'].publish(mode_msg)

            ned_vx, ned_vy = vel_enu_to_ned(vel_cmds[:, i])

            traj_msg = TrajectorySetpoint()
            traj_msg.position = [float('nan'), float('nan'), -10.0]
            traj_msg.velocity = [ned_vx, ned_vy, float('nan')]
            traj_msg.yaw      = float('nan')   # never command absolute yaw directly
            traj_msg.yawspeed = float(yaw_rate_cmds.get(i, float('nan')))
            self.pubs[drone]['traj'].publish(traj_msg)

            if self.counter == 50:
                self.send_command(
                    drone, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            if self.counter == 60:
                self.send_command(
                    drone, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = SwarmNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
