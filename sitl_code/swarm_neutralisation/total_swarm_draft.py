import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
import itertools

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition

# --- TACTICAL MATH CONSTANTS ---
class Params:
    NUM_DRONES = 4
    DT = 0.1
    v_max = 5.0
    a_max = 0.4
    rho_det = 15.0
    rho_kill = 2.5
    rho_safe = 3.0
    formation_d = 5.0

SWARM_CHECKPOINTS = np.array([
    [-45.0,  10.0,  50.0,  60.0,  20.0, -20.0, -50.0],
    [ 20.0,  45.0,  30.0, -10.0, -40.0, -35.0,  -5.0]
])
NUM_WPS = SWARM_CHECKPOINTS.shape[1]

# --- TACTICAL MATH FUNCTIONS ---
def saturate(v, limit):
    nm = np.linalg.norm(v)
    if nm > limit and nm > 1e-5: return (v / nm) * limit
    return v.copy()

def get_line_projection(p, a, b):
    ap = p - a
    ab = b - a
    ab_nm = np.linalg.norm(ab)
    if ab_nm < 1e-5: return a.copy(), 0.0
    t = max(0.0, min(1.0, np.dot(ap, ab) / (ab_nm ** 2)))
    proj = a + t * ab
    return proj, np.linalg.norm(p - proj)

def swarm_form(dpos_2d, active_wps):     #risk to formation
    max_dist = 0.0
    for i in range(dpos_2d.shape[1]):
        wp_idx = active_wps[i]
        next_wp = (wp_idx + 1) % NUM_WPS
        _, dist = get_line_projection(dpos_2d[:, i], SWARM_CHECKPOINTS[:, wp_idx], SWARM_CHECKPOINTS[:, next_wp])
        max_dist = max(max_dist, dist)
    if max_dist <= 15.0: return 0.0
    if max_dist >= 50.0: return 1.0
    return (max_dist - 15.0) / 35.0

def f_intercept(pos_i, vel_i, epos, evel, a_max):   #interception
    dist_vec = epos - pos_i
    dist_mag = np.linalg.norm(dist_vec)
    if dist_mag < 1e-5: return np.zeros(2)
    rel_v = max(np.linalg.norm(vel_i - evel), 0.1)
    target_pt = epos + evel * min(dist_mag / rel_v, 1.5)
    nav_vec = target_pt - pos_i
    return saturate(a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), a_max)

def f2_comms(pos_i, pos_anchor, pos_attackers, a_max):  #ensure comm remains
    if len(pos_attackers) == 0: return np.zeros(2)
    ideal_midpoint = (pos_anchor + np.mean(pos_attackers, axis=0)) / 2.0
    dir_mid = ideal_midpoint - pos_i
    dm = np.linalg.norm(dir_mid)
    return np.zeros(2) if dm < 1e-5 else a_max * (dir_mid / dm)

def calculate_dynamic_formation(dpos_2d, roles, p):           #decentralise level
    anchor_idx, transit_idx = np.where(roles == 3)[0], np.where(roles == 0)[0]
    if len(anchor_idx) > 0: ref_pos = dpos_2d[:, anchor_idx[0]]
    elif len(transit_idx) > 0: ref_pos = np.mean(dpos_2d[:, transit_idx], axis=1)
    else: ref_pos = np.mean(dpos_2d, axis=1)

    min_dist, best_wp, proj_ref = float('inf'), 0, ref_pos
    for w in range(NUM_WPS):
        proj, dist = get_line_projection(ref_pos, SWARM_CHECKPOINTS[:, w], SWARM_CHECKPOINTS[:, (w + 1) % NUM_WPS])
        if dist < min_dist: min_dist, best_wp, proj_ref = dist, w, proj

    xa, xb = SWARM_CHECKPOINTS[:, best_wp], SWARM_CHECKPOINTS[:, (best_wp + 1) % NUM_WPS]
    t_dir = (xb - xa) / max(np.linalg.norm(xb - xa), 1e-5)
    n_dir = np.array([-t_dir[1], t_dir[0]]) 

    F_c = proj_ref + t_dir * 5.0
    slots = np.zeros((2, p.NUM_DRONES))
    slots[:, 0], slots[:, 1] = F_c + t_dir * p.formation_d, F_c - t_dir * p.formation_d
    slots[:, 2], slots[:, 3] = F_c + n_dir * p.formation_d, F_c - n_dir * p.formation_d

    best_cost, best_perm = float('inf'), list(range(p.NUM_DRONES))
    for perm in itertools.permutations(range(p.NUM_DRONES)):
        cost = sum(np.linalg.norm(dpos_2d[:, i] - slots[:, perm[i]]) for i in range(p.NUM_DRONES))
        if cost < best_cost: best_cost, best_perm = cost, perm

    return slots, best_perm

def swarm_tactical_coordinator(dpos_2d, dvel_2d, epos_2d, evel_2d, active_wps, enemy_active, p):
    accel_cmds, roles = np.zeros((2, p.NUM_DRONES)), np.zeros(p.NUM_DRONES, dtype=int)
    risk_trail = swarm_form(dpos_2d, active_wps)
    detect_count = sum(1 for i in range(p.NUM_DRONES) if np.linalg.norm(dpos_2d[:, i] - epos_2d) < p.rho_det) if enemy_active else 0

    if not enemy_active or detect_count == 0 or risk_trail >= 0.85: roles[:] = 0
    elif 0.5 <= risk_trail < 0.85: roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3 
    else: roles[:] = 1 

    slots, best_perm = calculate_dynamic_formation(dpos_2d, roles, p)

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
            accel_cmds[:, i] = saturate(p.a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), p.a_max)
        elif roles[i] == 1:
            accel_cmds[:, i] = f_intercept(dpos_2d[:, i], dvel_2d[:, i], epos_2d, evel_2d, p.a_max)
        elif roles[i] == 2:
            anchor_idx, atk_idx = np.where(roles == 3)[0], np.where(roles == 1)[0]
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                accel_cmds[:, i] = f2_comms(dpos_2d[:, i], dpos_2d[:, anchor_idx[0]], [dpos_2d[:, a] for a in atk_idx], p.a_max)
            else:
                nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
                accel_cmds[:, i] = saturate(p.a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), p.a_max)

    for i in range(p.NUM_DRONES):
        a_rep = np.zeros(2)
        for j in range(p.NUM_DRONES):
            if i == j: continue
            dv, dm = dpos_2d[:, i] - dpos_2d[:, j], np.linalg.norm(dpos_2d[:, i] - dpos_2d[:, j])
            if 0 < dm < p.rho_safe: a_rep += (dv / dm) * (p.rho_safe - dm) / p.rho_safe
        accel_cmds[:, i] = saturate(accel_cmds[:, i] + (a_rep * p.a_max * 1.5), p.a_max)

    return accel_cmds

# --- ROS 2 NODE ---
class SwarmNode(Node):
    def __init__(self):
        super().__init__('swarm_node')
        self.p = Params()
        self.drones = [f'px4_{i}' for i in range(self.p.NUM_DRONES)]
        self.drone_states = {d: {'pos': np.zeros(2), 'vel': np.zeros(2)} for d in self.drones}
        
        self.epos_2d, self.evel_2d = np.zeros(2), np.zeros(2)
        self.enemy_active = True
        self.active_wps = np.zeros(self.p.NUM_DRONES, dtype=int)
        
        self.pubs = {}
        qos_profile = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)

        # Subscribers for Swarm (0 to 3)
        for drone in self.drones:
            self.create_subscription(VehicleLocalPosition, f'/{drone}/fmu/out/vehicle_local_position', lambda msg, d=drone: self.pos_cb(msg, d), qos_profile)
            self.pubs[drone] = {
                'mode': self.create_publisher(OffboardControlMode, f'/{drone}/fmu/in/offboard_control_mode', 10),
                'traj': self.create_publisher(TrajectorySetpoint, f'/{drone}/fmu/in/trajectory_setpoint', 10),
                'cmd': self.create_publisher(VehicleCommand, f'/{drone}/fmu/in/vehicle_command', 10)
            }

        # Subscriber for Enemy (px4_4)
        self.create_subscription(VehicleLocalPosition, '/px4_4/fmu/out/vehicle_local_position', self.enemy_cb, qos_profile)

        self.timer = self.create_timer(self.p.DT, self.control_loop)
        self.counter = 0

    def pos_cb(self, msg, drone):
        self.drone_states[drone]['pos'] = np.array([msg.x, msg.y])
        self.drone_states[drone]['vel'] = np.array([msg.vx, msg.vy])

    def enemy_cb(self, msg):
        self.epos_2d = np.array([msg.x, msg.y])
        self.evel_2d = np.array([msg.vx, msg.vy])

    def send_command(self, drone, cmd, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = cmd
        msg.param1, msg.param2 = param1, param2
        msg.target_system = int(drone.split('_')[1]) + 1 # Maps px4_0 -> 1, px4_1 -> 2...
        msg.target_component = 1
        msg.source_system = 255
        self.pubs[drone]['cmd'].publish(msg)

    def control_loop(self):
        dpos_2d, dvel_2d = np.zeros((2, self.p.NUM_DRONES)), np.zeros((2, self.p.NUM_DRONES))
        
        for i, drone in enumerate(self.drones):
            dpos_2d[:, i], dvel_2d[:, i] = self.drone_states[drone]['pos'], self.drone_states[drone]['vel']
            idx = self.active_wps[i]
            if np.linalg.norm(dpos_2d[:, i] - SWARM_CHECKPOINTS[:, (idx + 1) % NUM_WPS]) < 6.0:
                self.active_wps[i] = (idx + 1) % NUM_WPS

        if self.enemy_active:
            for i in range(self.p.NUM_DRONES):
                if np.linalg.norm(dpos_2d[:, i] - self.epos_2d) <= self.p.rho_kill:
                    self.enemy_active = False
                    self.get_logger().info("ENEMY NEUTRALIZED!")
                    break

        accel_cmds = swarm_tactical_coordinator(dpos_2d, dvel_2d, self.epos_2d, self.evel_2d, self.active_wps, self.enemy_active, self.p)

        for i, drone in enumerate(self.drones):
            mode_msg = OffboardControlMode()
            mode_msg.position, mode_msg.velocity = False, True
            self.pubs[drone]['mode'].publish(mode_msg)

            desired_vel = saturate(dvel_2d[:, i] + (accel_cmds[:, i] * self.p.DT), self.p.v_max)
            
            traj_msg = TrajectorySetpoint()
            traj_msg.position = [float('nan'), float('nan'), -10.0]
            traj_msg.velocity = [float(desired_vel[0]), float(desired_vel[1]), float('nan')]
            self.pubs[drone]['traj'].publish(traj_msg)

            if self.counter == 50:
                self.get_logger().info(f"Arming {drone}...")
                self.send_command(drone, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            if self.counter == 60:
                self.get_logger().info(f"Switching {drone} to Offboard Mode...")
                self.send_command(drone, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)

        self.counter += 1

def main(args=None):
    rclpy.init(args=args)
    node = SwarmNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
