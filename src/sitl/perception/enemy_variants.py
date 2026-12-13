#### enemy_variants.py
"""
Shared base for the additional enemy types (code_enemy_go1/3/4.py).

ADDED 2026-09-24 (user: "this enemy is just one type of enemy we should
not base our neutralisation on this enemy" -> make go1, go3 and go4).
code_enemy_go2.py is the original, SPEC §2-frozen enemy and is NOT
modified: each variant subclasses its EnemyNode and replaces only the
decision of WHAT velocity to fly (behaviour()). Everything else -- the
kill/idle path, flight-phase gate, slew limit, NED conversion, arming,
the periodic '[Enemy] mode=...' status line -- is the same code, copied
from code_enemy_go2.control_loop below. Keep the two in sync if either
changes.

Common to all variants, so only the behaviour differs:
  - same speed cap (enemy_v_max, §2-frozen), same arena bounds,
  - same reaction radius (enemy_rho_det = 15 m) and release radius
    (25 m) wherever a variant reacts at all,
  - same wander law as go2 when not reacting (waypoint-vicinity targets
    at 3 m/s, seeded by ENEMY_SEED).

Also records each swarm drone's VELOCITY (VehicleLocalPosition carries
vx/vy), which go2 ignores -- go4 reads the closest drone's heading.
"""
import numpy as np
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

import code_enemy_go2 as base
from code_enemy_go2 import saturate, E_MIN, E_MAX, N_MIN, N_MAX
from gps_imu_sim import vel_ned_to_enu, vel_enu_to_ned


class EnemyVariant(base.EnemyNode):
    KIND = 'variant'

    def __init__(self):
        self.swarm_vel = {}
        super().__init__()
        self.swarm_vel = {i: np.zeros(2) for i in range(self.n)}
        self.get_logger().info(f'[Enemy] behaviour={self.KIND}')

    def swarm_pos_cb(self, msg, idx):
        super().swarm_pos_cb(msg, idx)
        if msg.v_xy_valid and np.isfinite(msg.vx) and np.isfinite(msg.vy):
            self.swarm_vel[idx] = vel_ned_to_enu(msg.vx, msg.vy)

    # ── helpers shared by variants ──────────────────────────────────────
    def boundary_push(self, margin=8.0):
        b = np.zeros(2)
        if self.epos_2d[0] < E_MIN + margin: b[0] += self.p.v_max
        if self.epos_2d[0] > E_MAX - margin: b[0] -= self.p.v_max
        if self.epos_2d[1] < N_MIN + margin: b[1] += self.p.v_max
        if self.epos_2d[1] > N_MAX - margin: b[1] -= self.p.v_max
        return b

    def wander(self, swarm_centroid):
        """go2's WANDER branch, verbatim in effect."""
        if self.was_locked:
            self.patrol_target = self.pick_patrol_target(swarm_centroid)
            self.ticks_since_target = 0
            self.was_locked = False
            self.get_logger().info(
                f'[Enemy] Escaped — new patrol target ENU '
                f'({self.patrol_target[0]:.1f}, {self.patrol_target[1]:.1f})')
        reached = np.linalg.norm(self.epos_2d - self.patrol_target) < 3.0
        stuck = self.ticks_since_target > self.p.max_patrol_ticks
        if reached or stuck:
            reason = 'reached' if reached else 'timeout'
            self.patrol_target = self.pick_patrol_target(swarm_centroid)
            self.ticks_since_target = 0
            self.get_logger().info(
                f'[Enemy] New patrol target ({reason}) ENU '
                f'({self.patrol_target[0]:.1f}, {self.patrol_target[1]:.1f})')
        self.ticks_since_target += 1
        return saturate(1.0 * (self.patrol_target - self.epos_2d), 3.0)

    def update_locked(self, dpos_2d):
        """go2's Schmitt trigger: react inside rho_det, release beyond 25 m."""
        d = np.linalg.norm(dpos_2d - self.epos_2d[:, None], axis=0)
        if self._locked_state:
            self._locked_state = not bool(np.all(d > self.p.rho_det_exit))
        else:
            self._locked_state = bool(np.any(d < self.p.rho_det))
        return self._locked_state

    def behaviour(self, dpos_2d, swarm_centroid):
        raise NotImplementedError

    # ── control loop: code_enemy_go2.control_loop with behaviour() ──────
    def control_loop(self):
        if self._neutralized:
            mode_msg = OffboardControlMode()
            mode_msg.position, mode_msg.velocity = False, True
            self.pub_mode.publish(mode_msg)
            traj_msg = TrajectorySetpoint()
            traj_msg.position = [float('nan')] * 3
            traj_msg.velocity = [0.0, 0.0, 0.0]
            traj_msg.yaw = float('nan')
            traj_msg.yawspeed = 0.0
            self.pub_traj.publish(traj_msg)
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
            self.timer.cancel()
            return

        dpos_2d = np.column_stack([self.swarm_pos[i] for i in range(self.n)])
        swarm_centroid = np.mean(dpos_2d, axis=1)
        vel_enu = saturate(self.behaviour(dpos_2d, swarm_centroid), self.p.v_max)

        self._log_throttle += 1
        if self._log_throttle >= 50:
            self._log_throttle = 0
            self.get_logger().info(
                f'[Enemy] mode={self._mode} | '
                f'ENU pos=({self.epos_2d[0]:.1f}, {self.epos_2d[1]:.1f}) | '
                f'target=({self.patrol_target[0]:.1f}, {self.patrol_target[1]:.1f}) | '
                f'vel_enu=({vel_enu[0]:.2f}, {vel_enu[1]:.2f}) | '
                f'swarm_c=({swarm_centroid[0]:.1f}, {swarm_centroid[1]:.1f})')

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

        mode_msg = OffboardControlMode()
        mode_msg.position, mode_msg.velocity = False, True
        self.pub_mode.publish(mode_msg)

        dv = vel_enu - self._prev_vel
        dv_norm = np.linalg.norm(dv)
        max_dv = self.p.a_max * self.p.e_acc
        if dv_norm > max_dv and dv_norm > 1e-9:
            dv = dv / dv_norm * max_dv
        vel_enu = self._prev_vel + dv
        self._prev_vel = vel_enu.copy()

        ned_vx, ned_vy = vel_enu_to_ned(vel_enu)
        alt_err = self.p.takeoff_alt - self._alt
        climb_up = float(np.clip(self.p.k_alt * alt_err, -self.p.v_z_max, self.p.v_z_max))
        traj_msg = TrajectorySetpoint()
        traj_msg.position = [float('nan')] * 3
        traj_msg.velocity = [ned_vx, ned_vy, -climb_up]
        traj_msg.yaw = 0.0
        traj_msg.yawspeed = 0.0
        self.pub_traj.publish(traj_msg)

        if 50 <= self.counter <= 250 and self.counter % 20 == 0:
            self._arm_attempts += 1
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

        self.counter += 1


def run(cls, args=None):
    import rclpy
    rclpy.init(args=args)
    node = cls()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
