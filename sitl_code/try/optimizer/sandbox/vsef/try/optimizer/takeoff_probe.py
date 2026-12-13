"""
Single-vehicle takeoff probe -- isolates HOW a vehicle leaves the ground.

Written 2026-09-21 to chase the post-takeoff flip (WORKLOG §15-16). Every
vehicle reports "Ready for takeoff" while sitting on the ground, then
flips (FD_FAIL_R: roll > 60 deg for 0.3 s) within ~1 s of lifting off
under our offboard commands. PX4's own takeoff does not. This probe
separates the variables one at a time on a single vehicle, recording
attitude at full rate -- the swarm recorder only logs position at 10 Hz,
which is far too coarse to see a flip happen.

Modes (--mode):
  native     PX4 flies itself: arm + VEHICLE_CMD_NAV_TAKEOFF. The control.
  offboard   Our exact setpoint from ground: OffboardControlMode(velocity)
             + TrajectorySetpoint(pos NaN, vel [0,0,-climb], yaw, yawspeed)
             at 10 Hz, SET_MODE offboard + ARM retried like the nodes do.
  handover   native takeoff to altitude, THEN switch to the same offboard
             velocity setpoint. Separates "offboard is broken" from
             "offboard-from-the-ground is broken".

Output: CSV with one row per vehicle_attitude sample (+ latest position),
and a one-line verdict: max |roll|, max |pitch|, max altitude, final state.

Passive except for the commands the chosen mode needs. Never touches the
swarm/enemy nodes.
"""

import argparse
import csv
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleAttitude,
                          VehicleCommand, VehicleLandDetected, VehicleLocalPosition)


def quat_to_rpy(q):
    """PX4 quaternion [w, x, y, z] (FRD body -> NED) to roll, pitch, yaw in degrees."""
    w, x, y, z = (float(v) for v in q)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class Probe(Node):
    def __init__(self, a):
        super().__init__('takeoff_probe')
        self.a = a
        ns = f'/{a.ns}/fmu'
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        # _v1: PX4 v1.17 publishes the versioned name only (F-2).
        self.create_subscription(VehicleLocalPosition, f'{ns}/out/vehicle_local_position_v1',
                                 self.pos_cb, qos)
        self.create_subscription(VehicleAttitude, f'{ns}/out/vehicle_attitude',
                                 self.att_cb, qos)
        self.create_subscription(VehicleLandDetected, f'{ns}/out/vehicle_land_detected',
                                 self.land_cb, qos)
        self.pub_mode = self.create_publisher(OffboardControlMode, f'{ns}/in/offboard_control_mode', 10)
        self.pub_traj = self.create_publisher(TrajectorySetpoint, f'{ns}/in/trajectory_setpoint', 10)
        self.pub_cmd = self.create_publisher(VehicleCommand, f'{ns}/in/vehicle_command', 10)

        self.t0 = time.monotonic()
        self.pos = None
        self.landed = None
        self.handed_over = False
        self.max_roll = self.max_pitch = 0.0
        self.max_alt = -1e9
        self.min_alt = 1e9
        self.first_flip_t = None

        self.fh = open(a.out, 'w', newline='')
        self.w = csv.writer(self.fh)
        self.w.writerow(['t', 'roll', 'pitch', 'yaw', 'alt', 'vz_up', 'vx', 'vy',
                         'z_valid', 'xy_valid', 'landed', 'offboard_streaming'])
        self.create_timer(0.1, self.tick)   # same 10 Hz as the nodes
        self.counter = 0

    # ── telemetry ──────────────────────────────────────────────────────────
    def pos_cb(self, m):
        self.pos = m

    def land_cb(self, m):
        self.landed = bool(m.landed)

    def att_cb(self, m):
        t = time.monotonic() - self.t0
        r, p, y = quat_to_rpy(m.q)
        pm = self.pos
        alt = -float(pm.z) if pm is not None else float('nan')
        row = [f'{t:.3f}', f'{r:.2f}', f'{p:.2f}', f'{y:.1f}',
               f'{alt:.3f}',
               f'{-float(pm.vz):.3f}' if pm else '',
               f'{float(pm.vx):.3f}' if pm else '',
               f'{float(pm.vy):.3f}' if pm else '',
               int(pm.z_valid) if pm else '', int(pm.xy_valid) if pm else '',
               '' if self.landed is None else int(self.landed),
               int(self._streaming())]
        self.w.writerow(row)
        self.max_roll = max(self.max_roll, abs(r))
        self.max_pitch = max(self.max_pitch, abs(p))
        if pm is not None and pm.z_valid and math.isfinite(alt):
            self.max_alt = max(self.max_alt, alt)
            self.min_alt = min(self.min_alt, alt)
        if self.first_flip_t is None and (abs(r) > 60 or abs(p) > 60):
            self.first_flip_t = t

    # ── commands ───────────────────────────────────────────────────────────
    def cmd(self, command, p1=0.0, p2=0.0, p7=float('nan')):
        m = VehicleCommand()
        m.command = command
        m.param1, m.param2, m.param7 = float(p1), float(p2), float(p7)
        m.param5 = m.param6 = float('nan')
        m.param4 = float('nan')
        m.target_system = self.a.sysid
        m.target_component = 1
        m.source_system = 255
        m.source_component = 1
        m.from_external = True
        self.pub_cmd.publish(m)

    def _streaming(self):
        mode = self.a.mode
        return mode == 'offboard' or (mode == 'handover' and self.handed_over)

    def publish_offboard(self):
        mm = OffboardControlMode()
        mm.position, mm.velocity = False, True
        self.pub_mode.publish(mm)
        alt = -float(self.pos.z) if (self.pos is not None and self.pos.z_valid) else 0.0
        climb = max(-self.a.vz_max, min(self.a.vz_max, self.a.k_alt * (self.a.alt - alt)))
        tm = TrajectorySetpoint()
        tm.position = [float('nan')] * 3
        tm.velocity = [0.0, 0.0, -climb]
        if self.a.nan_accel:
            tm.acceleration = [float('nan')] * 3
            tm.jerk = [float('nan')] * 3
        tm.yaw = float('nan') if self.a.yaw == 'nan' else float(self.a.yaw)
        tm.yawspeed = 0.0
        self.pub_traj.publish(tm)

    def tick(self):
        t = time.monotonic() - self.t0
        mode = self.a.mode
        # Offboard needs the stream running BEFORE the mode switch is accepted.
        if mode == 'offboard' or (mode == 'handover' and t >= self.a.handover_t):
            if mode == 'handover' and not self.handed_over:
                self.get_logger().info(f'handover to offboard at t={t:.1f}')
            self.publish_offboard()
            if mode == 'handover' and not self.handed_over:
                self.handed_over = True

        # Same bounded open-loop retry shape as the nodes (every 2 s).
        if mode == 'offboard' and self.a.arm_t <= t <= self.a.arm_t + 20 and self.counter % 20 == 0:
            self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        if mode in ('native', 'handover'):
            if self.a.arm_t <= t <= self.a.arm_t + 20 and self.counter % 20 == 0 and not self.handed_over:
                self.cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                # NAV_TAKEOFF param7 is AMSL; NaN lets PX4 use MIS_TAKEOFF_ALT.
                self.cmd(VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF)
            if mode == 'handover' and self.handed_over and self.counter % 20 == 0 \
                    and t <= self.a.handover_t + 10:
                self.cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.counter += 1

        if t >= self.a.duration:
            self.finish()

    def finish(self):
        self.fh.close()
        flip = f'{self.first_flip_t:.2f}s' if self.first_flip_t is not None else 'never'
        print(f'VERDICT mode={self.a.mode} yaw={self.a.yaw} nan_accel={self.a.nan_accel} '
              f'max|roll|={self.max_roll:.1f} max|pitch|={self.max_pitch:.1f} '
              f'alt[min,max]=[{self.min_alt:.2f},{self.max_alt:.2f}] first_flip={flip} '
              f'landed_at_end={self.landed}', flush=True)
        raise SystemExit(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['native', 'offboard', 'handover'], required=True)
    ap.add_argument('--ns', default='px4_0')
    ap.add_argument('--sysid', type=int, default=1, help='MAVLink system id = instance + 1')
    ap.add_argument('--out', required=True)
    ap.add_argument('--duration', type=float, default=40.0)
    ap.add_argument('--arm-t', type=float, default=3.0)
    ap.add_argument('--handover-t', type=float, default=20.0)
    ap.add_argument('--alt', type=float, default=10.0)
    ap.add_argument('--k-alt', type=float, default=1.0)
    ap.add_argument('--vz-max', type=float, default=3.0)
    ap.add_argument('--yaw', default='nan', help="'nan' or radians")
    ap.add_argument('--nan-accel', action='store_true',
                    help='send NaN acceleration/jerk instead of the msg default zeros')
    a = ap.parse_args()
    rclpy.init()
    node = Probe(a)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
