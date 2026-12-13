import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
from geometry_msgs.msg import PoseArray

import patrol_behaviour
import Neutralization_Behaviour
from gps_imu_sim import local_ned_to_world_enu, vel_ned_to_enu, vel_enu_to_ned

# Waypoint advance threshold — MISSION LOGIC, not a sensor range.
WAYPOINT_ADVANCE_DIST = 10.0


class Params:
    NUM_DRONES   = 4
    DT           = 0.1
    v_max        = 10.0   
    rho_det_max  = 100.0   # SENSOR range: enemy detection only; we should change this part to make rho_det for lidar only, then once lidar detects a object the drone yaw to confirm before so the range of 'monocrome' camera also matter
    rho_det_min  = 0.5     # min range for LiDAR to detect the enemy (0.1 + 0.4 for safety)
    rho_kill     = 2.5
    rho_safe     = 3.0
    formation_d  = 5.0
    rho_sensor   = 10.0
    rho_obs_safe = 4.0


class SwarmNode(Node):
    def __init__(self):
        super().__init__('swarm_node')
        self.p      = Params()
        self._pos_received = set()
        self.drones = [f'px4_{i}' for i in range(self.p.NUM_DRONES)]
        self.drone_states = {
            d: {'pos': np.zeros(2), 'vel': np.zeros(2)} for d in self.drones
        }
        self._last_pos_tick = {d: -1 for d in self.drones}

        # Enemy starts far away (world ENU) to prevent premature engagement
        self.epos_2d            = np.array([1000.0, 1000.0])
        self.evel_2d            = np.zeros(2)
        self.enemy_active       = True
        self.enemy_data_received = False
        self.current_wp_idx     = 0
        self._wp_initialized    = False
        self._engaging          = False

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
        self._pos_received.add(drone)
        self._last_pos_tick[drone] = self.counter

    def enemy_cb(self, msg):
        
        self.epos_2d = local_ned_to_world_enu(msg.x, msg.y, 'px4_4')
        self.evel_2d = vel_ned_to_enu(msg.vx, msg.vy)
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
    # ── Collect world-ENU positions and velocities ──────────────────────────
        dpos_2d = np.zeros((2, self.p.NUM_DRONES))
        dvel_2d = np.zeros((2, self.p.NUM_DRONES))
        for i, drone in enumerate(self.drones):
            dpos_2d[:, i] = self.drone_states[drone]['pos']
            dvel_2d[:, i] = self.drone_states[drone]['vel']

    # ── Staleness watchdog — runs once per tick, not once per drone ─────────
        stale = [d for d in self.drones if self.counter - self._last_pos_tick[d] > 50]
        if stale:
            self.get_logger().warn(
                f'No position update for {stale} in 50+ ticks — check QoS/topic connectivity')

        swarm_center = np.mean(dpos_2d, axis=1)

    # ── One-shot: find nearest patrol segment on first valid tick ───────────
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
                    Neutralization_Behaviour.reset_pre_attack()
                    self.get_logger().info('ENEMY NEUTRALIZED — returning to patrol')
                    self.epos_2d = np.array([1000.0, 1000.0])
                    break

        # ── Risk trail and detection count ─────────────────────────────────────
        risk_trail   = Neutralization_Behaviour.swarm_form(
            dpos_2d, self.current_wp_idx)
        detect_count = 0
        if self.enemy_active and self.enemy_data_received:
            detect_count = sum(
                1 for i in range(self.p.NUM_DRONES)
                if np.linalg.norm(dpos_2d[:, i] - self.epos_2d) < self.p.rho_det_max
                # and put this condition: self.p.rho_det_min < np.linalg.norm(dpos_2d[:, i] - self.epos_2d)
            )

        # ── Mode switch ────────────────────────────────────────────────────────
        in_patrol = (not self.enemy_active or
                     detect_count == 0 or
                     risk_trail >= 0.85)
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
                    risk_trail, self.p, self.current_wp_idx)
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

        # ── Publish (ENU velocity -> PX4 NED at this point only) ──────────────
        for i, drone in enumerate(self.drones):
            mode_msg = OffboardControlMode()
            mode_msg.position, mode_msg.velocity = False, True
            self.pubs[drone]['mode'].publish(mode_msg)

            ned_vx, ned_vy = vel_enu_to_ned(vel_cmds[:, i])

            traj_msg = TrajectorySetpoint()
            traj_msg.position = [float('nan'), float('nan'), -10.0]
            traj_msg.velocity = [ned_vx, ned_vy, float('nan')]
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
