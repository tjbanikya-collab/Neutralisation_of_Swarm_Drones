#!/usr/bin/env python3
"""
live_view.py -- real-time 3-D view of the simulation in RViz2, for recording.

WHAT IT SHOWS IS THE SIMULATION ITSELF: every vehicle's TRUE pose
(position AND attitude) streamed straight from Gazebo's physics
(/world/<world>/pose/info -- the same topic PX4's gz bridge reads and the
optimizer's record_groundtruth.py logs). Nothing is re-simulated or
predicted; if an airframe tilts, flips or tumbles in Gazebo, it does so here.
Passive: it commands nothing and publishes only visualization topics.

Drawn on top, so the action is easy to follow on video:
  - each x500 drawn with its real mesh, scaled up (default x5) so it stays
    visible from far away; swarm blue, enemy red
  - a trail behind every vehicle (last --trail seconds)
  - the patrol route and its waypoints
  - the kill radius (rho_kill) around the enemy, and a line from the enemy
    to the nearest swarm drone with the distance
  - the enemy's AWARENESS ring: the range at which it notices the swarm
    (15 m for go1-go4, 40 m for the video enemy go5), and its state
    (go5: INTRUDE / EVADE / TIRED)
  - a banner with the swarm's current mode and the event log, read live
    from the swarm node's own log messages (/rosout):
    PATROL / ENGAGING / RETURNED TO PATROL (cause) / ENEMY NEUTRALIZED
The camera (live_view.rviz) follows a point between the swarm and the enemy.

    python3 live_view.py [--scale 5] [--trail 15] [--world default]
    rviz2 -d live_view.rviz          (or ./live_view.sh, which starts both)
"""
import argparse
import math
import os
import re
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import Log
from geometry_msgs.msg import Point, TransformStamped
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import swarm_config                                     # noqa: E402
from patrol_behaviour import SWARM_CHECKPOINTS          # noqa: E402

MESH = 'file://' + os.path.expanduser(
    '~/PX4-Autopilot/Tools/simulation/gz/models/x500_base/meshes/NXP-HGD-CF.dae')
VEHICLE = re.compile(r'^x500_(\d+)$')
BLUE = (0.10, 0.45, 0.95)
RED = (0.90, 0.10, 0.10)


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2)


def qrot(q, v):
    """Rotate vector v (body frame) by unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def set_pose(m, p, q):
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
    m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = map(float, q)


def rgba(c, a=1.0):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(a))


class LiveView(Node):
    def __init__(self, a):
        super().__init__('live_view')
        self.a = a
        cfg = swarm_config.load()
        self.n = cfg.num_drones
        self.enemy = cfg.num_drones                     # x500_<N> is the enemy
        self.rho_kill = swarm_config.FROZEN['rho_kill']
        self.alt = cfg.takeoff_alt
        self.pub = self.create_publisher(MarkerArray, '/live_view/markers', 10)
        self.tf = TransformBroadcaster(self)
        # /rosout is transient-local: subscribing the same way also delivers the
        # messages logged before this viewer started (e.g. "Swarm node up").
        self.create_subscription(Log, '/rosout', self.on_log, QoSProfile(
            depth=1000, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE))
        self.lock = threading.Lock()
        self.poses = {}                                 # i -> (p[3], q[w,x,y,z])
        self.trails = {}                                # i -> [(t, p)]
        self.mode, self.mode_color = 'WAITING FOR TAKEOFF', (0.3, 0.3, 0.3)
        self.events = []
        self.enemy_aware_r = swarm_config.FROZEN['enemy_rho_det']   # go1-go4
        self.enemy_state = ''
        self.t0 = None
        self.view = None
        self.static_sent = 0
        self.gz = GzNode()
        topic = f'/world/{a.world}/pose/info'
        if not self.gz.subscribe(Pose_V, topic, self.on_pose):
            self.get_logger().error(f'could not subscribe to {topic}')
        self.create_timer(1.0 / a.rate, self.tick)
        self.get_logger().info(f'live view: N={self.n} + enemy x500_{self.enemy}, '
                               f'Gazebo ground truth from {topic}, drone scale x{a.scale}')

    # ---------------------------------------------------------------- inputs
    def on_pose(self, msg):
        now = time.time()
        with self.lock:
            for p in msg.pose:
                m = VEHICLE.match(p.name)
                if not m:
                    continue
                i = int(m.group(1))
                pos = np.array([p.position.x, p.position.y, p.position.z])
                q = (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                self.poses[i] = (pos, q)
                tr = self.trails.setdefault(i, [])
                if not tr or np.linalg.norm(tr[-1][1] - pos) > 0.3:
                    tr.append((now, pos))
                while tr and now - tr[0][0] > self.a.trail:
                    tr.pop(0)

    def on_log(self, msg):
        if msg.name == 'enemy_node':
            if 'behaviour=go5' in msg.msg:
                self.enemy_aware_r = 40.0
            m = re.search(r'state -> (\w+)', msg.msg)
            if m:
                self.enemy_state = m.group(1)
            return
        if msg.name != 'swarm_node':
            return
        t = msg.msg
        st = msg.stamp.sec + msg.stamp.nanosec * 1e-9    # when it was logged
        if 'Swarm node up' in t or self.t0 is None:
            self.t0 = st                                  # times = s after the swarm node started
        if 'Swarm node up' in t:
            return
        if 'airborne' in t and 'released' in t and self.mode.startswith('WAITING'):
            self.set_mode('PATROL', (0.1, 0.6, 0.2), 'takeoff complete -> patrol', st)
        elif 'Engaging enemy' in t:
            self.set_mode('ENGAGING ENEMY', (0.95, 0.55, 0.0), 'ENGAGE', st)
        elif 'Disengaged' in t:
            c = re.search(r'cause=([\w,]+)', t)
            cause = c.group(1) if c else '?'
            self.set_mode(f'RETURNED TO PATROL ({cause})', (0.1, 0.5, 0.9), f'RETURN to patrol ({cause})', st)
        elif 'NEUTRALIZED' in t:
            self.set_mode('ENEMY NEUTRALIZED', (0.85, 0.0, 0.0), 'ENEMY NEUTRALIZED', st)

    def set_mode(self, mode, color, event, stamp):
        self.mode, self.mode_color = mode, color
        el = stamp - self.t0 if self.t0 else 0.0
        self.events.append(f'{el:5.1f} s  {event}')
        self.events = self.events[-3:]

    # ---------------------------------------------------------------- output
    def marker(self, ns, mid, mtype, frame='world'):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def tick(self):
        with self.lock:
            poses = {i: (p.copy(), q) for i, (p, q) in self.poses.items()}
            trails = {i: [p for _, p in tr] for i, tr in self.trails.items()}
        if not poses:
            return
        stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()
        tfs = []
        s = self.a.scale
        for i, (p, q) in poses.items():
            enemy = i == self.enemy
            col = RED if enemy else BLUE
            frame = f'x500_{i}'
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'world', frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p)
            t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z = map(float, q)
            tfs.append(t)
            # body mesh (sdf visual: yaw pi, z .025), posed with the airframe's TRUE attitude
            m = self.marker('body', i, Marker.MESH_RESOURCE)
            m.mesh_resource = MESH
            set_pose(m, p + qrot(q, (0, 0, 0.025 * s)), qmul(q, (0.0, 0.0, 0.0, 1.0)))
            m.scale.x = m.scale.y = m.scale.z = float(s)
            m.color = rgba(col)
            ma.markers.append(m)
            for k, (dx, dy) in enumerate(((0.174, 0.174), (-0.174, 0.174), (0.174, -0.174), (-0.174, -0.174))):
                r = self.marker('rotor', i * 4 + k, Marker.CYLINDER)
                set_pose(r, p + qrot(q, (dx * s, dy * s, 0.07 * s)), q)
                r.scale.x = r.scale.y = 0.26 * s
                r.scale.z = 0.01 * s
                r.color = rgba(col, 0.45)
                ma.markers.append(r)
            lab = self.marker('label', i, Marker.TEXT_VIEW_FACING)
            lab.pose.position.x, lab.pose.position.y, lab.pose.position.z = p[0], p[1], p[2] + 1.0 * s
            lab.scale.z = 0.3 * s
            lab.text = (f'ENEMY {self.enemy_state}'.strip() if enemy else f'px4_{i}')
            lab.color = rgba(col)
            ma.markers.append(lab)
            tr = trails.get(i, [])
            if len(tr) >= 2:
                ln = self.marker('trail', i, Marker.LINE_STRIP)
                ln.scale.x = 0.05 * s
                ln.color = rgba(col, 0.6)
                ln.points = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2])) for v in tr]
                ma.markers.append(ln)

        swarm = [p for i, (p, _) in poses.items() if i != self.enemy]
        cen = np.mean(swarm, axis=0) if swarm else np.zeros(3)
        ep = poses.get(self.enemy, (None,))[0]
        target = cen.copy()
        if ep is not None:
            ks = self.marker('kill_radius', 0, Marker.SPHERE)
            ks.pose.position.x, ks.pose.position.y, ks.pose.position.z = map(float, ep)
            ks.scale.x = ks.scale.y = ks.scale.z = 2 * self.rho_kill
            ks.color = rgba(RED, 0.15)
            ma.markers.append(ks)
            ring = self.marker('enemy_awareness', 0, Marker.LINE_STRIP)
            ring.scale.x = 0.25
            ring.color = rgba(RED, 0.45)
            r = self.enemy_aware_r
            ring.points = [Point(x=float(ep[0] + r * math.cos(a)), y=float(ep[1] + r * math.sin(a)), z=float(ep[2]))
                           for a in np.linspace(0, 2 * math.pi, 73)]
            ma.markers.append(ring)
            if swarm:
                d = [np.linalg.norm(p - ep) for p in swarm]
                near = swarm[int(np.argmin(d))]
                ln = self.marker('nearest', 0, Marker.LINE_STRIP)
                ln.scale.x = 0.05 * s
                ln.color = rgba((0.2, 0.2, 0.2), 0.6)
                ln.points = [Point(x=float(near[0]), y=float(near[1]), z=float(near[2])),
                             Point(x=float(ep[0]), y=float(ep[1]), z=float(ep[2]))]
                ma.markers.append(ln)
                tx = self.marker('nearest_txt', 0, Marker.TEXT_VIEW_FACING)
                mid = (near + ep) / 2
                tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = mid[0], mid[1], mid[2] + 0.8 * s
                tx.scale.z = 0.3 * s
                tx.text = f'{min(d):.1f} m'
                tx.color = rgba((0.15, 0.15, 0.15))
                ma.markers.append(tx)
                if min(d) < self.a.frame_both:          # keep both in view while they are close
                    target = (cen + ep) / 2
        # smoothed camera target
        self.view = target if self.view is None else self.view + 0.08 * (target - self.view)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, 'world', 'view_center'
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, self.view)
        t.transform.rotation.w = 1.0
        tfs.append(t)
        self.tf.sendTransform(tfs)

        # banner: mode + events, floating above the camera target
        el = time.time() - self.t0 if self.t0 else 0.0
        b = self.marker('banner', 0, Marker.TEXT_VIEW_FACING)
        b.pose.position.x, b.pose.position.y, b.pose.position.z = self.view[0], self.view[1], self.view[2] + 22.0
        b.scale.z = 3.5
        b.text = f'{self.mode}    t = {el:.0f} s'
        b.color = rgba(self.mode_color)
        ma.markers.append(b)
        if self.events:
            e = self.marker('events', 0, Marker.TEXT_VIEW_FACING)
            e.pose.position.x, e.pose.position.y, e.pose.position.z = self.view[0], self.view[1], self.view[2] + 16.5
            e.scale.z = 1.6
            e.text = '\n'.join(self.events)
            e.color = rgba((0.15, 0.15, 0.15))
            ma.markers.append(e)

        if self.static_sent < 3 or int(time.time()) % 5 == 0:   # route: re-send occasionally (late RViz start)
            self.static_sent += 1
            rt = self.marker('route', 0, Marker.LINE_STRIP)
            rt.scale.x = 0.25
            rt.color = rgba((0.3, 0.3, 0.3), 0.5)
            wps = SWARM_CHECKPOINTS.T
            rt.points = [Point(x=float(w[0]), y=float(w[1]), z=float(self.alt)) for w in list(wps) + [wps[0]]]
            ma.markers.append(rt)
            for k, w in enumerate(wps):
                wp = self.marker('waypoints', k, Marker.CYLINDER)
                wp.pose.position.x, wp.pose.position.y, wp.pose.position.z = float(w[0]), float(w[1]), self.alt / 2
                wp.scale.x = wp.scale.y = 1.5
                wp.scale.z = float(self.alt)
                wp.color = rgba((0.3, 0.3, 0.3), 0.25)
                ma.markers.append(wp)
        self.pub.publish(ma)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scale', type=float, default=5.0, help='drone drawing scale (1 = true size)')
    ap.add_argument('--trail', type=float, default=15.0, help='trail length [s]')
    ap.add_argument('--world', default='default')
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--frame-both', type=float, default=100.0,
                    help='camera centres between swarm and enemy when closer than this [m]')
    a = ap.parse_args()
    rclpy.init()
    node = LiveView(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:                                   # publish racing shutdown at Ctrl-C
        if rclpy.ok():
            raise


if __name__ == '__main__':
    main()
