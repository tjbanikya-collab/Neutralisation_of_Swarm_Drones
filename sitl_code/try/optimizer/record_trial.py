"""
Per-tick telemetry recorder. Subscribes to every vehicle's PX4 state and
writes one CSV per trial.

Built first to investigate the "beyblading" (continuous yaw spin) seen on
both the swarm and the enemy. Yaw rate is the quantity of interest there,
and nothing in the existing logs captures it -- the swarm node logs its
own yaw *commands* but never what the airframe actually did, so a spin
driven by PX4 rather than by our commands is invisible in them.

This is a passive observer: it subscribes only, publishes nothing, and
commands nothing, so it cannot perturb the trial it is measuring.

Columns:
    t            seconds since the recorder started
    vehicle      px4_0 .. px4_N
    x, y, z      PX4 local NED position (metres)
    vx, vy, vz   PX4 local NED velocity (m/s)
    heading      PX4 heading, radians from North, clockwise positive
    yaw_enu      heading converted to the ENU convention the algorithm uses
    yaw_rate     finite-differenced yaw_enu (rad/s), wrapped -- the
                 beyblading measure

Also writes setpoints.csv next to it (CHANGE 2026-09-22, Phase 3): every
TrajectorySetpoint the control nodes send each PX4, as it arrives --
    wall, vehicle, vx, vy, vz, yawspeed
(PX4 NED, m/s and rad/s; wall = epoch seconds, the log/ground-truth
clock). Nothing else records what the swarm actually COMMANDED -- the
yaw-saturation and derailment metrics (SPEC §5) need exactly that.
Still passive: a subscriber on /fmu/in/ receives the node's messages over
DDS alongside the XRCE agent; PX4 never sees it.

Usage:
    python3 optimizer/record_trial.py --out runs/foo/telemetry.csv --rate 10
"""

import argparse
import csv
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import swarm_config                                             # noqa: E402
from gps_imu_sim import heading_ned_to_yaw_enu, wrap_angle       # noqa: E402


class Recorder(Node):
    def __init__(self, out_path, rate_hz):
        super().__init__('trial_recorder')
        self.cfg = swarm_config.load()
        self.n = self.cfg.num_drones
        self.vehicles = [f'px4_{i}' for i in range(self.n + 1)]   # +1 enemy

        self.state = {v: None for v in self.vehicles}
        self.prev_yaw = {v: None for v in self.vehicles}
        self.prev_t = {v: None for v in self.vehicles}

        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        self.fh = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.fh)
        # Validity flags are recorded, NOT filtered here. The recorder
        # stays a faithful record of what PX4 actually said; filtering is
        # the analyser's job, so a question like "how often was the
        # estimate invalid?" remains answerable from the same file.
        #
        # This was learned the hard way: without these columns, PX4's
        # garbage values for an invalid fix (seen: -47,529 m altitude)
        # are indistinguishable from real measurements, and every summary
        # statistic computed over them is wrong. Several conclusions on
        # 2026-09-14 were drawn from exactly that and had to be retracted.
        self.writer.writerow(['t', 'vehicle', 'x', 'y', 'z',
                              'vx', 'vy', 'vz', 'heading', 'yaw_enu',
                              'yaw_rate', 'xy_valid', 'z_valid',
                              'v_xy_valid', 'heading_ok', 'wall_jump'])

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        for v in self.vehicles:
            self.create_subscription(
                VehicleLocalPosition,
                f'/{v}/fmu/out/vehicle_local_position_v1',   # _v1: versioned wire name
                lambda msg, vv=v: self._cb(msg, vv),
                qos)

        # Commanded setpoints (see module docstring), written on arrival.
        sp_path = os.path.join(os.path.dirname(os.path.abspath(out_path)), 'setpoints.csv')
        self.sp_fh = open(sp_path, 'w', newline='')
        self.sp_writer = csv.writer(self.sp_fh)
        self.sp_writer.writerow(['wall', 'vehicle', 'vx', 'vy', 'vz', 'yawspeed'])
        self.sp_rows = 0
        for v in self.vehicles:
            self.create_subscription(
                TrajectorySetpoint, f'/{v}/fmu/in/trajectory_setpoint',
                lambda msg, vv=v: self._sp_cb(msg, vv), qos)

        self.t0 = time.monotonic()
        self.wall0 = time.time()
        self._warned_jump = False
        self.rows = 0
        self.create_timer(1.0 / rate_hz, self._sample)
        self.get_logger().info(
            f'recording {len(self.vehicles)} vehicles at {rate_hz} Hz -> {out_path}')

    def _cb(self, msg, vehicle):
        self.state[vehicle] = msg

    def _sp_cb(self, msg, vehicle):
        v = msg.velocity
        self.sp_writer.writerow([f'{time.time():.3f}', vehicle, f'{v[0]:.3f}', f'{v[1]:.3f}',
                                 f'{v[2]:.3f}', f'{msg.yawspeed:.4f}'])
        self.sp_rows += 1
        if self.sp_rows % 500 == 0:
            self.sp_fh.flush()

    def _sample(self):
        # time.monotonic, not time.time: an NTP step during a trial
        # rewrites wall-clock and corrupts the whole time axis. One run on
        # 2026-09-14 jumped 19 hours mid-trial and had to be discarded.
        # A monotonic clock cannot be stepped. `wall_jump` still flags it
        # so a trial affected by a system-clock change is identifiable
        # rather than silently odd.
        t = time.monotonic() - self.t0
        wall_now = time.time()
        expected = self.wall0 + t
        wall_jump = 1 if abs(wall_now - expected) > 5.0 else 0
        if wall_jump and not self._warned_jump:
            self._warned_jump = True
            self.get_logger().error(
                f'SYSTEM CLOCK JUMPED {wall_now - expected:.0f}s mid-trial '
                f'(NTP step?) — wall-clock-derived results are suspect')

        for v in self.vehicles:
            m = self.state[v]
            if m is None:
                continue
            yaw = heading_ned_to_yaw_enu(m.heading)

            # Only difference consecutive VALID headings. Differencing
            # across an invalid sample manufactures a huge spurious rate
            # -- which is what the "beyblading" numbers were partly made
            # of before these flags existed.
            heading_ok = bool(getattr(m, 'heading_good_for_control', True)) \
                and np.isfinite(m.heading)
            if not heading_ok:
                self.prev_yaw[v] = None

            yaw_rate = ''
            if heading_ok and self.prev_yaw[v] is not None:
                dt = t - self.prev_t[v]
                if dt > 1e-6:
                    # Wrap the difference, not the angles -- an unwrapped
                    # pi -> -pi crossing reads as a ~600 rad/s spike and
                    # would fake exactly the signal we're looking for.
                    yaw_rate = wrap_angle(yaw - self.prev_yaw[v]) / dt
            if heading_ok:
                self.prev_yaw[v], self.prev_t[v] = yaw, t

            self.writer.writerow([
                f'{t:.3f}', v,
                f'{m.x:.3f}', f'{m.y:.3f}', f'{m.z:.3f}',
                f'{m.vx:.3f}', f'{m.vy:.3f}', f'{m.vz:.3f}',
                f'{m.heading:.4f}', f'{yaw:.4f}',
                f'{yaw_rate:.4f}' if yaw_rate != '' else '',
                int(m.xy_valid), int(m.z_valid), int(m.v_xy_valid),
                int(getattr(m, 'heading_good_for_control', True)),
                wall_jump,
            ])
            self.rows += 1
        if self.rows % 500 == 0:
            self.fh.flush()

    def close(self):
        self.fh.flush()
        self.fh.close()
        self.sp_fh.flush()
        self.sp_fh.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--rate', type=float, default=10.0)
    args = ap.parse_args()

    rclpy.init()
    node = Recorder(args.out, args.rate)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
