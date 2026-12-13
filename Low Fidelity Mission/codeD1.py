import numpy as np
import matplotlib.pyplot as plt
import math
import random
import itertools

# =========================================================
# SECTION 1: PARAMETERS & CONFIGURATION
# =========================================================
class Params:
    NUM_DRONES = 4
    DT = 0.05
    T_MAX = 1000.0
    SHOW_ANIM = True
    ANIM_SKIP = 5

    # Swarm Navigational Constraints
    lambda_d = 0.35
    a_max = 0.4      
    v_max = 5.00     # Max lateral velocity

    # Enemy Dynamics; current assumption is that the enemy has the same capability as ours
    ae_max = a_max    
    ve_max = v_max   

    # Operational Parameters
    rho_det = 15.0     # Sensor Detection Radius
    rho_kill = 2.5     # Neutralization distance
    rho_safe = 3.0     # Friendly separation buffer zone
    formation_d = 5.0  # Spacing for the 'Plus' formation
    
    # ---------------------------------------------------------
    # SECTION 1.5: QUADCOPTER 3D DYNAMICS
    # ---------------------------------------------------------
    m = 1.0           # Mass (kg)
    g = 9.81          # Gravity (m/s^2)
    L = 0.25          # Arm length from center to rotor (m)
    
    # Motor/Propeller constants
    k_thrust = 3e-6   # Thrust proportionality constant (T = k * w^2)
    b_drag = 1e-7     # Drag torque proportionality constant (tau = b * w^2)
    kd_linear = 0.25  # Linear fluid drag coefficient (F_D = -k_d * v)
    
    # FIXED: Increased gamma_max to allow sufficient overhead for hovering AND maneuvering
    gamma_max = 5.0e6 
    
    # FIXED: Re-calculated Inertia Matrix elements for a 1.0kg, 0.25m arm quadcopter
    Ixx = 0.031
    Iyy = 0.031
    Izz = 0.062

# 7 Asymmetrical, Uneven Closed-Loop Waypoints
SWARM_CHECKPOINTS = np.array([
    [-45.0,  10.0,  50.0,  60.0,  20.0, -20.0, -50.0],
    [ 20.0,  45.0,  30.0, -10.0, -40.0, -35.0,  -5.0]
])
NUM_WPS = SWARM_CHECKPOINTS.shape[1]

class IntruderMemory:
    def __init__(self):
        self.detected_latch = False
        self.patrol_target = None
        self.safe_ticks = 0

# =========================================================
# SECTION 2: 3D QUADCOPTER PHYSICS & CONTROL
# =========================================================
def quadcopter_controller(accel_2d, pos, vel, theta, omega, p: Params):
    """
    Translates desired 2D planar accelerations from the Swarm Coordinator
    into 4 distinct motor speed commands (gamma) using a PD Attitude Controller.
    """
    # 1. Altitude Control (Hold 10m height)
    target_z = 10.0
    az_des = 2.0 * (target_z - pos[2]) - 1.5 * vel[2]
    
    # 2. Total Desired Acceleration & Force in Inertial Frame
    a_des = np.array([accel_2d[0], accel_2d[1], az_des])
    F_des = p.m * a_des + np.array([0, 0, p.m * p.g])
    
    T_cmd = np.linalg.norm(F_des)
    z_B = np.array([0, 0, 1]) if T_cmd < 1e-5 else F_des / T_cmd
    
    # 3. Inverse Kinematics (Extract desired roll and pitch)
    phi_des = np.arcsin(np.clip(-z_B[1], -0.99, 0.99))
    theta_des = np.arctan2(z_B[0], z_B[2])
    psi_des = 0.0
    
    # 4. Attitude PD Controller (Tuned for critical damping based on new Inertia)
    Kp_ang, Kd_ang = 3.0, 0.6
    Kp_yaw, Kd_yaw = 6.0, 1.2
    
    tau_phi = Kp_ang * (phi_des - theta[0]) - Kd_ang * omega[0]
    tau_theta = Kp_ang * (theta_des - theta[1]) - Kd_ang * omega[1]
    tau_psi = Kp_yaw * (psi_des - theta[2]) - Kd_yaw * omega[2]
    
    # 5. Control Allocation (Motor Mixer via PDF constraints)
    t_base = T_cmd / (4 * p.k_thrust)
    t_p = tau_phi / (2 * p.L * p.k_thrust)
    t_t = tau_theta / (2 * p.L * p.k_thrust)
    t_y = tau_psi / (4 * p.b_drag)
    
    gamma = np.zeros(4)
    gamma[0] = t_base + t_p + t_y
    gamma[1] = t_base + t_t - t_y
    gamma[2] = t_base - t_p + t_y
    gamma[3] = t_base - t_t - t_y
    
    return np.clip(gamma, 0, p.gamma_max)

def quadcopter_physics(pos, vel, theta, omega, gamma, p: Params):
    """
    Applies the motor commands to solve Euler's rotational equations and 
    Newtonian physics to step the 3D Quadcopter state forward.
    """
    T_total = p.k_thrust * np.sum(gamma)
    tau_phi = p.L * p.k_thrust * (gamma[0] - gamma[2])
    tau_theta = p.L * p.k_thrust * (gamma[1] - gamma[3])
    tau_psi = p.b_drag * (gamma[0] - gamma[1] + gamma[2] - gamma[3])
    tau_B = np.array([tau_phi, tau_theta, tau_psi])
    
    # 1. Rotational Dynamics
    I = np.diag([p.Ixx, p.Iyy, p.Izz])
    I_inv = np.linalg.inv(I)
    omega_dot = I_inv @ (tau_B - np.cross(omega, I @ omega))
    omega_next = omega + omega_dot * p.DT
    
    phi, th, psi = theta
    W_inv = np.array([
        [1, np.sin(phi)*np.tan(th), np.cos(phi)*np.tan(th)],
        [0, np.cos(phi),           -np.sin(phi)],
        [0, np.sin(phi)/np.cos(th), np.cos(phi)/np.cos(th)]
    ])
    theta_dot = W_inv @ omega_next
    theta_next = theta + theta_dot * p.DT
    
    # 2. Rotation Matrix
    c_phi, s_phi = np.cos(phi), np.sin(phi)
    c_th, s_th = np.cos(th), np.sin(th)
    c_psi, s_psi = np.cos(psi), np.sin(psi)
    R = np.array([
        [c_psi*c_th, c_psi*s_th*s_phi - s_psi*c_phi, c_psi*s_th*c_phi + s_psi*s_phi],
        [s_psi*c_th, s_psi*s_th*s_phi + c_psi*c_phi, s_psi*s_th*c_phi - c_psi*s_phi],
        [-s_th,      c_th*s_phi,                     c_th*c_phi]
    ])
    
    # 3. Linear Dynamics with Drag
    F_D = -p.kd_linear * vel
    accel = np.array([0, 0, -p.g]) + (R @ np.array([0, 0, T_total])) / p.m + F_D / p.m
    
    vel_next = vel + accel * p.DT
    pos_next = pos + vel_next * p.DT
    
    spd_2d = np.linalg.norm(vel_next[0:2])
    if spd_2d > p.v_max:
        vel_next[0:2] = (vel_next[0:2] / spd_2d) * p.v_max
        
    return pos_next, vel_next, theta_next, omega_next

# =========================================================
# SECTION 3: ROBUST GEOMETRIC UTILITIES & TACTICS
# =========================================================
def saturate(v, limit):
    nm = np.linalg.norm(v)
    if nm > limit and nm > 1e-5: 
        return (v / nm) * limit
    return v.copy()

def get_line_projection(p, a, b):
    ap = p - a
    ab = b - a
    ab_nm = np.linalg.norm(ab)
    if ab_nm < 1e-5: return a.copy(), 0.0
    t = np.dot(ap, ab) / (ab_nm ** 2)
    t = max(0.0, min(1.0, t))
    proj = a + t * ab
    dist = np.linalg.norm(p - proj)
    return proj, dist

def swarm_form(dpos_2d, active_wps):
    max_dist = 0.0
    for i in range(dpos_2d.shape[1]):
        wp_idx = active_wps[i]
        next_wp = (wp_idx + 1) % NUM_WPS
        xa = SWARM_CHECKPOINTS[:, wp_idx]
        xb = SWARM_CHECKPOINTS[:, next_wp]
        _, dist = get_line_projection(dpos_2d[:, i], xa, xb)
        max_dist = max(max_dist, dist)
            
    if max_dist <= 15.0: return 0.0
    if max_dist >= 50.0: return 1.0
    return (max_dist - 15.0) / 35.0

def f_intercept(pos_i, vel_i, epos, evel, a_max):
    dist_vec = epos - pos_i
    dist_mag = np.linalg.norm(dist_vec)
    if dist_mag < 1e-5: return np.zeros(2)
    
    rel_v = max(np.linalg.norm(vel_i - evel), 0.1)
    t_close = min(dist_mag / rel_v, 1.5)
    
    target_pt = epos + evel * t_close
    nav_vec = target_pt - pos_i
    return saturate(a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), a_max)

def f2_comms(pos_i, pos_anchor, pos_attackers, a_max):
    if len(pos_attackers) == 0: return np.zeros(2)
    avg_atk_pos = np.mean(pos_attackers, axis=0)
    ideal_midpoint = (pos_anchor + avg_atk_pos) / 2.0
    dir_mid = ideal_midpoint - pos_i
    dm = np.linalg.norm(dir_mid)
    return np.zeros(2) if dm < 1e-5 else a_max * (dir_mid / dm)

def calculate_dynamic_formation(dpos_2d, roles, p: Params):
    anchor_idx = np.where(roles == 3)[0]
    transit_idx = np.where(roles == 0)[0]
    
    if len(anchor_idx) > 0:
        ref_pos = dpos_2d[:, anchor_idx[0]]
    elif len(transit_idx) > 0:
        ref_pos = np.mean(dpos_2d[:, transit_idx], axis=1)
    else:
        ref_pos = np.mean(dpos_2d, axis=1)

    min_dist = float('inf')
    best_wp = 0
    proj_ref = ref_pos
    for w in range(NUM_WPS):
        xa = SWARM_CHECKPOINTS[:, w]
        xb = SWARM_CHECKPOINTS[:, (w + 1) % NUM_WPS]
        proj, dist = get_line_projection(ref_pos, xa, xb)
        if dist < min_dist:
            min_dist = dist
            best_wp = w
            proj_ref = proj

    xa = SWARM_CHECKPOINTS[:, best_wp]
    xb = SWARM_CHECKPOINTS[:, (best_wp + 1) % NUM_WPS]
    t_vec = xb - xa
    t_dir = t_vec / max(np.linalg.norm(t_vec), 1e-5)
    n_dir = np.array([-t_dir[1], t_dir[0]]) 

    F_c = proj_ref + t_dir * 5.0
    slots = np.zeros((2, 4))
    d = p.formation_d
    slots[:, 0] = F_c + t_dir * d # Front
    slots[:, 1] = F_c - t_dir * d # Back
    slots[:, 2] = F_c + n_dir * d # Left
    slots[:, 3] = F_c - n_dir * d # Right

    best_cost = float('inf')
    best_perm = None
    for perm in itertools.permutations(range(p.NUM_DRONES)):
        cost = 0
        for i in range(p.NUM_DRONES):
            cost += np.linalg.norm(dpos_2d[:, i] - slots[:, perm[i]])
        if cost < best_cost:
            best_cost = cost
            best_perm = perm

    return slots, best_perm

# =========================================================
# SECTION 4: DECENTRALIZED SWARM COORDINATOR
# =========================================================
def swarm_tactical_coordinator(dpos_2d, dvel_2d, epos_2d, evel_2d, active_wps, enemy_active, p: Params):
    accel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int)
    
    risk_trail = swarm_form(dpos_2d, active_wps)
    
    detect_count = 0
    if enemy_active:
        for i in range(p.NUM_DRONES):
            if np.linalg.norm(dpos_2d[:, i] - epos_2d) < p.rho_det:
                detect_count += 1
            
    enemy_locked = detect_count > 0

    if not enemy_active or not enemy_locked or risk_trail >= 0.85:
        roles[:] = 0
    elif 0.5 <= risk_trail < 0.85:
        roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3 
    else:
        roles[:] = 1 

    slots, best_perm = calculate_dynamic_formation(dpos_2d, roles, p)

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            target_slot = slots[:, best_perm[i]]
            nav_vec = target_slot - dpos_2d[:, i]
            accel_cmds[:, i] = saturate(p.a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), p.a_max)
        elif roles[i] == 1:
            accel_cmds[:, i] = f_intercept(dpos_2d[:, i], dvel_2d[:, i], epos_2d, evel_2d, p.a_max)
        elif roles[i] == 2:
            anchor_idx = np.where(roles == 3)[0]
            atk_idx = np.where(roles == 1)[0]
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                pos_anchor = dpos_2d[:, anchor_idx[0]]
                pos_atks = [dpos_2d[:, a] for a in atk_idx]
                accel_cmds[:, i] = f2_comms(dpos_2d[:, i], pos_anchor, pos_atks, p.a_max)
            else:
                target_slot = slots[:, best_perm[i]]
                nav_vec = target_slot - dpos_2d[:, i]
                accel_cmds[:, i] = saturate(p.a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), p.a_max)

    for i in range(p.NUM_DRONES):
        a_rep = np.zeros(2)
        for j in range(p.NUM_DRONES):
            if i == j: continue
            dv = dpos_2d[:, i] - dpos_2d[:, j]
            dm = np.linalg.norm(dv)
            if 0 < dm < p.rho_safe:
                a_rep += (dv / dm) * (p.rho_safe - dm) / p.rho_safe
        accel_cmds[:, i] = saturate(accel_cmds[:, i] + (a_rep * p.a_max * 1.5), p.a_max)

    return accel_cmds, roles, risk_trail, slots

# =========================================================
# SECTION 5: INTRUDER BRAIN
# =========================================================
def intruder_brain(t, epos, evel, dpos_2d, enemy_active, p: Params, mem: IntruderMemory):
    if not enemy_active:
        return np.zeros(2), "NEUTRALIZED"

    locked_drones = sum(1 for i in range(p.NUM_DRONES) if np.linalg.norm(epos - dpos_2d[:, i]) < p.rho_det)
    
    if locked_drones >= 1:
        mem.detected_latch = True
        mem.safe_ticks = 0
    else:
        mem.safe_ticks += 1
        if mem.safe_ticks > (3.0 / p.DT):
            mem.detected_latch = False

    if mem.detected_latch:
        swarm_center = np.mean(dpos_2d, axis=1)
        flee_vec = epos - swarm_center
        
        a_repel = np.zeros(2)
        for i in range(p.NUM_DRONES):
            d_vec = epos - dpos_2d[:, i]
            d_mag = np.linalg.norm(d_vec)
            if 0 < d_mag < 15.0:
                a_repel += (d_vec / d_mag) * math.exp(-d_mag / 4.0)
                
        a_enemy = p.ae_max * (flee_vec / max(np.linalg.norm(flee_vec), 1e-5)) + a_repel
        state = "FLEEING"
    else:
        PATROL_CENTER = np.array([-5.0, 5.0])  
        PATROL_RADIUS = 60.0                  

        if mem.patrol_target is None or np.linalg.norm(epos - mem.patrol_target) < 3.0:
            ang = random.uniform(0, 2 * math.pi)
            rad = random.uniform(0, PATROL_RADIUS)
            mem.patrol_target = PATROL_CENTER + np.array([rad * math.cos(ang), rad * math.sin(ang)])
            
        nav = mem.patrol_target - epos
        a_enemy = 0.65 * p.ae_max * (nav / max(np.linalg.norm(nav), 1e-5))
        state = "PATROLLING"
        
    return saturate(a_enemy, p.ae_max), state

# =========================================================
# SECTION 6: KINEMATIC INTEGRATOR PIPELINE
# =========================================================
def main():
    p = Params()
    random.seed()
    
    # 3D State Initialization for Swarm
    start_x, start_y = SWARM_CHECKPOINTS[0, 0], SWARM_CHECKPOINTS[1, 0]
    
    dpos = np.zeros((3, p.NUM_DRONES))
    dpos[0, :] = [start_x-3, start_x+3, start_x-2, start_x+2]
    dpos[1, :] = [start_y-3, start_y-2, start_y+3, start_y+2]
    dpos[2, :] = 10.0  # Initial altitude
    
    dvel = np.zeros((3, p.NUM_DRONES))
    dtheta = np.zeros((3, p.NUM_DRONES))  # Roll, Pitch, Yaw
    domega = np.zeros((3, p.NUM_DRONES))  # Angular body velocities
    
    active_wps = np.zeros(p.NUM_DRONES, dtype=int)
    
    epos_2d = np.array([-20.0, 10.0])
    evel_2d = np.zeros(2)
    enemy_active = True
    mem = IntruderMemory()
    
    steps = int(p.T_MAX / p.DT)
    
    if p.SHOW_ANIM:
        plt.ion()
        fig, ax = plt.subplots(figsize=(11, 8))
        colors = ['#00E5FF', '#39FF14', '#FF007F', '#FFD700']

    for k in range(steps):
        t = k * p.DT
        
        # Slices for 2D logic
        dpos_2d = dpos[0:2, :]
        dvel_2d = dvel[0:2, :]
        
        for i in range(p.NUM_DRONES):
            idx = active_wps[i]
            target_wp = SWARM_CHECKPOINTS[:, (idx + 1) % NUM_WPS]
            if np.linalg.norm(dpos_2d[:, i] - target_wp) < 6.0:
                active_wps[i] = (idx + 1) % NUM_WPS

        if enemy_active:
            for i in range(p.NUM_DRONES):
                if np.linalg.norm(dpos_2d[:, i] - epos_2d) <= p.rho_kill:
                    enemy_active = False
                    evel_2d = np.zeros(2)
                    break

        # Calculate Logic
        a_enemy, e_state = intruder_brain(t, epos_2d, evel_2d, dpos_2d, enemy_active, p, mem)
        accel_cmds, roles, r_trail, slots = swarm_tactical_coordinator(dpos_2d, dvel_2d, epos_2d, evel_2d, active_wps, enemy_active, p)
        
        # Enemy Kinematics (Point mass)
        evel_2d = saturate(evel_2d + (a_enemy - p.lambda_d * evel_2d) * p.DT, p.ve_max)
        epos_2d += evel_2d * p.DT
        
        # 3D Drone Plant Integration
        for i in range(p.NUM_DRONES):
            # 1. Controller calculates motor signals
            gamma = quadcopter_controller(accel_cmds[:, i], dpos[:, i], dvel[:, i], dtheta[:, i], domega[:, i], p)
            
            # 2. Physics engine updates states based on motor signals
            pos_nxt, vel_nxt, th_nxt, om_nxt = quadcopter_physics(dpos[:, i], dvel[:, i], dtheta[:, i], domega[:, i], gamma, p)
            
            dpos[:, i] = pos_nxt
            dvel[:, i] = vel_nxt
            dtheta[:, i] = th_nxt
            domega[:, i] = om_nxt

        # Rendering
        if p.SHOW_ANIM and (k % p.ANIM_SKIP == 0):
            ax.clear()
            ax.set_facecolor('#050510')
            fig.patch.set_facecolor('black')
            ax.set_aspect('equal')
            ax.set_xlim([-70, 80])
            ax.set_ylim([-60, 70])
            ax.grid(True, color='#151525', linestyle=':')
            
            # Draw Path
            closed_x = np.append(SWARM_CHECKPOINTS[0, :], SWARM_CHECKPOINTS[0, 0])
            closed_y = np.append(SWARM_CHECKPOINTS[1, :], SWARM_CHECKPOINTS[1, 0])
            ax.plot(closed_x, closed_y, 'w--', alpha=0.25, label="Flight Path")
            
            for w in range(NUM_WPS):
                ax.plot(SWARM_CHECKPOINTS[0, w], SWARM_CHECKPOINTS[1, w], 'ro', alpha=0.4, markersize=5)
                ax.text(SWARM_CHECKPOINTS[0, w]+1, SWARM_CHECKPOINTS[1, w]+1, f"WP {w}", color='gray', fontsize=8)
            
            # Draw Enemy
            if enemy_active:
                e_color = '#FF2222' if e_state == "FLEEING" else '#00FFCC'
                ax.plot(epos_2d[0], epos_2d[1], marker='X', color=e_color, markersize=9)
            else:
                e_color = '#555555'
                ax.plot(epos_2d[0], epos_2d[1], marker='X', color=e_color, markersize=12, alpha=0.5)
            
            ax.text(epos_2d[0]+1.5, epos_2d[1]+1, f"ENEMY [{e_state}]", color=e_color, fontsize=8, fontweight='bold')
            
            if enemy_active and mem.patrol_target is not None and e_state == "PATROLLING":
                ax.plot(mem.patrol_target[0], mem.patrol_target[1], 'rx', alpha=0.3, markersize=4)
                circ = plt.Circle((-5.0, 5.0), 60.0, color='#00FFCC', fill=False, linestyle=':', alpha=0.10)
                ax.add_patch(circ)

            # Draw Virtual Formation Slots
            for s in range(4):
                ax.plot(slots[0, s], slots[1, s], 'x', color='gray', alpha=0.5, markersize=6)
            
            # Draw Drones
            r_names = ['Transit', 'HUNT', 'Comms', 'Anchor']
            for i in range(p.NUM_DRONES):
                c = colors[i]
                
                if roles[i] == 1:
                    ax.plot(dpos[0, i], dpos[1, i], marker='^', color=c, markersize=9, markeredgecolor='w')
                else:
                    ax.plot(dpos[0, i], dpos[1, i], marker='o', color=c, markersize=7, markeredgecolor='w')
                    
                ax.text(dpos[0, i]+1.2, dpos[1, i]+1.2, f"D{i}:{r_names[roles[i]]}\nZ:{dpos[2,i]:.1f}m", color=c, fontsize=8)
                
                if np.linalg.norm(dvel[0:2, i]) > 0.2:
                    ax.quiver(dpos[0, i], dpos[1, i], dvel[0, i], dvel[1, i], color=c, scale=25, width=0.003, alpha=0.7)
                
            status_color = '#39FF14' if not enemy_active else 'white'
            ax.set_title(f"Time: {t:.1f}s | Path Deviation Risk: {r_trail*100:.0f}%", color=status_color, fontsize=11, fontweight='bold')
            plt.draw()
            plt.pause(0.001)

    if p.SHOW_ANIM:
        plt.ioff()
        plt.show()

if __name__ == "__main__":
    main()
