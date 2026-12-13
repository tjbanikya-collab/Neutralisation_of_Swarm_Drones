import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
import random

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
from gps_imu_sim import local_ned_to_world_enu, vel_ned_to_enu, vel_enu_to_ned

# ─────────────────────────────────────────────────────────────────────────────
# All positions and velocity commands are in world ENU throughout this file.
# The only NED conversion is at TrajectorySetpoint publish time.
# ─────────────────────────────────────────────────────────────────────────────

# Swarm patrol waypoints the enemy hunts around — world ENU (East, North)
SWARM_CHECKPOINTS = np.array([
    [-45.0,  10.0,  50.0,  60.0,  20.0, -20.0, -50.0],   # East
    [ 20.0,  45.0,  30.0, -10.0, -40.0, -35.0,  -5.0]    # North
])
NUM_WPS = SWARM_CHECKPOINTS.shape[1]

# Arena bounds matching waypoint extents + buffer (world ENU)
E_MIN, E_MAX = -55.0, 65.0
N_MIN, N_MAX = -50.0, 55.0


class Params:
    e_acc            = 0.1
    v_max            = 10.0
    rho_det          = 15.0
    max_patrol_ticks = random.uniform(100, 150)


def saturate(v, limit):
    nm = np.linalg.norm(v)
    if nm > limit and nm > 1e-5:
        return (v / nm) * limit
    return v.copy()


class EnemyNode(Node):
    def __init__(self):
        super().__init__('enemy_node')
        self.p = Params()

        # Initialise to known world-ENU spawn position
        from gps_imu_sim import DRONE_SPAWN_NP
        self.epos_2d   = DRONE_SPAWN_NP['px4_4'].copy()
        self.swarm_pos = {i: DRONE_SPAWN_NP[f'px4_{i}'].copy() for i in range(4)}

        self.patrol_target      = self._pick_wp_target()
        self._mode              = 'WANDER'
        self._log_throttle      = 0
        self.was_locked         = False
        self.ticks_since_target = 0

        qos = QoSProfile(
            reliability  = ReliabilityPolicy.BEST_EFFORT,
            durability   = DurabilityPolicy.VOLATILE,
            history      = HistoryPolicy.KEEP_LAST,
            depth        = 5
        )

        self.create_subscription(
            VehicleLocalPosition,
            '/px4_4/fmu/out/vehicle_local_position_v1',
            self.own_pos_cb, qos
        )
        for i in range(4):
            self.create_subscription(
                VehicleLocalPosition,
                f'/px4_{i}/fmu/out/vehicle_local_position_v1',
                lambda msg, idx=i: self.swarm_pos_cb(msg, idx),
                qos
            )

        self.pub_mode = self.create_publisher(
            OffboardControlMode, '/px4_4/fmu/in/offboard_control_mode', 10)
        self.pub_traj = self.create_publisher(
            TrajectorySetpoint,  '/px4_4/fmu/in/trajectory_setpoint',  10)
        self.pub_cmd  = self.create_publisher(
            VehicleCommand,      '/px4_4/fmu/in/vehicle_command',       10)

        self.timer   = self.create_timer(self.p.e_acc, self.control_loop)
        self.counter = 0

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def own_pos_cb(self, msg):
        """Local NED -> world ENU via gps_imu_sim."""
        self.epos_2d = local_ned_to_world_enu(msg.x, msg.y, 'px4_4')

    def swarm_pos_cb(self, msg, idx):
        """Local NED -> world ENU for each swarm drone."""
        self.swarm_pos[idx] = local_ned_to_world_enu(msg.x, msg.y, f'px4_{idx}')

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

    def send_command(self, cmd, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = cmd
        msg.param1, msg.param2 = param1, param2
        msg.target_system    = 5
        msg.target_component = 1
        msg.source_system    = 255
        self.pub_cmd.publish(msg)

    # ── Main control loop ──────────────────────────────────────────────────────

    def control_loop(self):
        dpos_2d       = np.column_stack([self.swarm_pos[i] for i in range(4)])
        swarm_centroid = np.mean(dpos_2d, axis=1)

        locked = any(
            np.linalg.norm(self.epos_2d - dpos_2d[:, i]) < self.p.rho_det
            for i in range(4)
        )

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

        # ── Publish mode ───────────────────────────────────────────────────────
        mode_msg = OffboardControlMode()
        mode_msg.position, mode_msg.velocity = False, True
        self.pub_mode.publish(mode_msg)

        # ── Publish setpoint (ENU velocity -> PX4 NED) ────────────────────────
        ned_vx, ned_vy = vel_enu_to_ned(vel_enu)

        traj_msg = TrajectorySetpoint()
        traj_msg.position = [float('nan'), float('nan'), -10.0]
        traj_msg.velocity = [ned_vx, ned_vy, float('nan')]
        self.pub_traj.publish(traj_msg)

        if self.counter == 50:
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        if self.counter == 60:
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

        self.counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = EnemyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
