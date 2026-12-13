"""
Ground-truth recorder: every vehicle's TRUE pose, straight from Gazebo.

Added 2026-09-21. The trial recorder (record_trial.py) logs what PX4's
estimator believes, in each vehicle's own local frame. Converting that to
a shared world frame assumes each estimator's origin sits exactly on its
spawn point. For most metrics that's fine; for the ones measured in
decimetres -- minimum inter-drone separation (is 0.7 m a near miss or a
0.5 m estimator offset?) and the kill check (rho_kill = 2.5 m) -- it
isn't good enough to decide, and the first calibration campaigns needed
exactly that decision. Gazebo knows; this asks it.

Subscribes to /world/<world>/pose/info (the same Pose_V topic PX4's own
gz_bridge reads), keeps only the vehicle models (x500_<i>), and writes at
--rate Hz:

    wall, sim, model, x_east, y_north, z_up, qw, qx, qy, qz

Gazebo's world frame is ENU, so x = East and y = North directly. `wall`
is epoch seconds, the same clock as the ROS log timestamps, so events in
the node logs line up with rows here. Passive: publishes nothing.

    python3 optimizer/record_groundtruth.py --out gt.csv [--world default] [--rate 10]
"""

import argparse
import csv
import re
import signal
import sys
import threading
import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

VEHICLE = re.compile(r'^x500_\d+$')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--world', default='default')
    ap.add_argument('--rate', type=float, default=10.0)
    a = ap.parse_args()

    fh = open(a.out, 'w', newline='')
    w = csv.writer(fh)
    w.writerow(['wall', 'sim', 'model', 'x_east', 'y_north', 'z_up', 'qw', 'qx', 'qy', 'qz'])
    lock = threading.Lock()
    period = 1.0 / a.rate
    state = {'last': 0.0, 'rows': 0}

    def cb(msg):
        now = time.time()
        if now - state['last'] < period:
            return
        state['last'] = now
        sim = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with lock:
            for p in msg.pose:
                if VEHICLE.match(p.name):
                    w.writerow([f'{now:.3f}', f'{sim:.3f}', p.name,
                                f'{p.position.x:.3f}', f'{p.position.y:.3f}', f'{p.position.z:.3f}',
                                f'{p.orientation.w:.4f}', f'{p.orientation.x:.4f}',
                                f'{p.orientation.y:.4f}', f'{p.orientation.z:.4f}'])
                    state['rows'] += 1

    node = Node()
    topic = f'/world/{a.world}/pose/info'
    if not node.subscribe(Pose_V, topic, cb):
        print(f'FATAL: could not subscribe to {topic}', file=sys.stderr)
        return 1
    print(f'recording ground truth from {topic} at {a.rate} Hz -> {a.out}', flush=True)

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    while not stop.is_set():
        stop.wait(1.0)
        with lock:
            fh.flush()
    with lock:
        fh.close()
    print(f'ground truth: {state["rows"]} rows', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
