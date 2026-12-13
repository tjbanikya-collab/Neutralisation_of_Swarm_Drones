import numpy as np
import matplotlib.pyplot as plt
import math

# =========================================================
# SECTION 1: PARAMETERS & CONFIGURATION (get_sim_params.m)
# =========================================================
class Params:
    NUM_DRONES = 4
    DT = 0.05
    T_MAX = 80.0
    SHOW_ANIM = True
    ANIM_SKIP = 4

    # Drone Dynamics
    lambda_d = 0.30
    a_max = 0.40
    v_max = 1.20

    # Enemy Dynamics
    ae_max = 0.60
    ve_max = 1.80

    # Mission Geometry
    rho_atk = 5.0
    rho_det = 10.0
    rho_safe = 3.0

    # Watch / Orbit
    orbit_r = rho_atk * 0.85
    orbit_spd = v_max * 0.5

    # Risk Contour Params
    Rr = 1.5
    Rgx = 1.8
    Rgy = 1.8

    # Intruder Brain
    evade_attract_w = 1.0
    evade_repel_w = 3.5
    evade_falloff = 1.8
    wp_tol = 3.0

    # Swarm Coordinator
    w_sep = 0.55
    w_ali = 0.20
    w_coh = 0.25
    lambda_p = 0.35
    d_approach = rho_det * 1.4
    d_watch = rho_det
    d_attack = rho_atk * 1.3

# =========================================================
# SECTION 2: HELPER MATH FUNCTIONS
# =========================================================
def saturate(v, limit):
    nm = np.linalg.norm(v)
    if nm > limit:
        return (v / nm) * limit
    return v.copy()

# =========================================================
# SECTION 3: SWARM COORDINATOR (swarm_coordinator_fcn.m)
# =========================================================
def f_watch(pos_i, vel_i, epos, evel, cw, orbit_r, orbit_spd, a_max):
    r_vec = pos_i - epos
    r_mag = np.linalg.norm(r_vec)
    if r_mag < 1e-3: return np.zeros(2)
    er = r_vec / r_mag
    et = cw * np.array([-er[1], er[0]])

    radial_err = r_mag - orbit_r
    a_radial = -radial_err * 0.15 * er

    ar_needed = (orbit_spd**2) / max(r_mag, 0.1)
    if ar_needed < a_max:
        theta = math.acos(min(ar_needed/a_max, 1.0))
        R = np.array([[math.cos(cw*theta), -math.sin(cw*theta)],
                      [math.sin(cw*theta),  math.cos(cw*theta)]])
        a_circ = a_max * (R @ er)
    else:
        a_circ = a_max * er

    return saturate(a_circ + a_radial, a_max)

def f_separation(pos_i, other_pos, a_max, rho_safe):
    n = other_pos.shape[1]
    if n == 0: return np.zeros(2)
    inv_d = np.zeros(n)
    dirs = np.zeros((2, n))
    for j in range(n):
        dv = pos_i - other_pos[:, j]
        dm = max(np.linalg.norm(dv), 1e-3)
        inv_d[j] = 1.0 / dm
        dirs[:, j] = dv / dm
    s = np.sum(inv_d)
    if s < 1e-9: return np.zeros(2)
    return a_max * np.sum(dirs * (inv_d / s), axis=1)

def f_alignment(vel_i, other_vel, a_max):
    n = other_vel.shape[1]
    if n == 0: return np.zeros(2)
    v_avg = np.mean(other_vel, axis=1)
    nm = np.linalg.norm(v_avg)
    if nm < 1e-6: return np.zeros(2)
    return a_max * (v_avg / nm)

def f_cohesion(pos_i, other_pos, a_max):
    n = other_pos.shape[1]
    if n == 0: return np.zeros(2)
    p_avg = np.mean(other_pos, axis=1)
    d = p_avg - pos_i
    dm = np.linalg.norm(d)
    if dm < 1e-6: return np.zeros(2)
    return a_max * 0.5 * (d / dm)

def f_risk_contour(pos_i, vel_i, other_pos, other_vel, a_max, Rr, Rgx, Rgy):
    n = other_pos.shape[1]
    Cx, Cy = 0.0, 0.0
    for j in range(n):
        dv = vel_i - other_vel[:, j]
        dv_m = np.linalg.norm(dv)
        if dv_m > 1e-3:
            Rpx = other_pos[0, j] + Rgx * dv[0] * dv_m
            Rpy = other_pos[1, j] + Rgx * dv[1] * dv_m
            theta_r = math.atan2(dv[1], dv[0])
        else:
            Rpx, Rpy = other_pos[0, j], other_pos[1, j]
            theta_r = 0.0
        
        Rw = max(Rr + Rgx * abs(dv[0]) * (dv_m**2), Rr)
        Rh = max(Rr + Rgy * abs(dv[1]) * (dv_m**2), Rr)
        
        dx = pos_i[0] - Rpx
        dy = pos_i[1] - Rpy
        dx_r = dx * math.cos(theta_r) + dy * math.sin(theta_r)
        dy_r = -dx * math.sin(theta_r) + dy * math.cos(theta_r)
        
        ev = (dx_r/Rw)**2 + (dy_r/Rh)**2
        if ev < 1.0:
            ov = 1.0 - ev
            ax_ = pos_i[0] - Rpx
            ay_ = pos_i[1] - Rpy
            am_ = max(np.linalg.norm([ax_, ay_]), 1e-3)
            Cx += (ax_ / am_) * ov
            Cy += (ay_ / am_) * ov

    theta_y = math.atan2(vel_i[1], vel_i[0]) if np.linalg.norm(vel_i) > 1e-3 else 0.0
    Cr = -math.cos(theta_y)*Cx - math.sin(theta_y)*Cy
    Cp = -math.sin(theta_y)*Cx + math.cos(theta_y)*Cy
    return saturate(np.array([Cr, Cp]) * a_max * 0.8, a_max)

def check_overshoot(pos_i, vel_i, epos, evel):
    rp = epos - pos_i
    closing = np.dot(vel_i - evel, rp / max(np.linalg.norm(rp), 1e-3))
    return closing < -0.1

def swarm_coordinator_fcn(epos, evel, dpos, dvel, p: Params):
    accel_cmds = np.zeros((2, p.NUM_DRONES))
    actions = np.zeros(p.NUM_DRONES, dtype=int)
    active_drones = list(range(p.NUM_DRONES))

    for i in active_drones:
        other = [j for j in active_drones if j != i]
        other_pos = dpos[:, other]
        other_vel = dvel[:, other]
        dist_e = np.linalg.norm(epos - dpos[:, i])

        a_sep = f_separation(dpos[:, i], other_pos, p.a_max, p.rho_safe)
        a_ali = f_alignment(dvel[:, i], other_vel, p.a_max)
        a_coh = f_cohesion(dpos[:, i], other_pos, p.a_max)
        a_flock = p.w_sep * a_sep + p.w_ali * a_ali + p.w_coh * a_coh

        a_avoid = f_risk_contour(dpos[:, i], dvel[:, i], other_pos, other_vel, p.a_max, p.Rr, p.Rgx, p.Rgy)

        # Priority: hard separation
        sep_needed = False
        sep_vec = np.zeros(2)
        for j in other:
            dv = dpos[:, i] - dpos[:, j]
            dm = np.linalg.norm(dv)
            if dm < p.rho_safe and dm > 1e-3:
                sep_vec += (dv / dm) * (p.rho_safe - dm) / p.rho_safe
                sep_needed = True
        
        if sep_needed and np.linalg.norm(sep_vec) > 0.4:
            actions[i] = 6
            accel_cmds[:, i] = saturate(sep_vec / np.linalg.norm(sep_vec) * p.a_max, p.a_max)
            continue

        # Action selection
        if dist_e > p.d_approach:
            actions[i] = 1 # Approach
            a_main = p.a_max * (epos - dpos[:, i]) / dist_e
            a_out = 0.85 * a_main + 0.15 * a_flock
        elif dist_e <= p.d_attack:
            if check_overshoot(dpos[:, i], dvel[:, i], epos, evel):
                actions[i] = 5 # Retreat
                dir_v = dpos[:, i] - epos
                a_main = 0.6 * p.a_max * dir_v / max(np.linalg.norm(dir_v), 1e-3)
            else:
                actions[i] = 4 # Attack
                epos_pred = epos + p.lambda_p * np.linalg.norm(dpos[:, i] - epos) * evel
                dir_v = epos_pred - dpos[:, i]
                a_main = p.a_max * dir_v / max(np.linalg.norm(dir_v), 1e-3)
            a_out = 0.8 * a_main + 0.2 * a_flock
        else:
            cw_sign = 1 if i % 2 != 0 else -1 # Watch
            actions[i] = 2 if i % 2 == 0 else 3
            a_main = f_watch(dpos[:, i], dvel[:, i], epos, evel, cw_sign, p.orbit_r, p.orbit_spd, p.a_max)
            a_out = 0.70 * a_main + 0.30 * a_flock

        # Blend with avoidance
        avoid_mag = np.linalg.norm(a_avoid)
        if avoid_mag > p.a_max * 0.3:
            alpha = min(1.0, avoid_mag / p.a_max)
            a_out = (1 - alpha) * a_out + alpha * a_avoid
        else:
            a_out = a_out + 0.4 * a_avoid

        accel_cmds[:, i] = saturate(a_out, p.a_max)

    return accel_cmds, actions

# =========================================================
# SECTION 4: INTRUDER BRAIN (intruder_brain_fcn.m)
# =========================================================
class IntruderMemory:
    def __init__(self):
        self.detected_latch = False
        self.current_wp = 0

WAYPOINTS = np.array([
    [20.0, 0.0, -15.0, -15.0, -30.0],
    [0.0,  8.0,   8.0,  -5.0,   0.0]
])

def intruder_brain_fcn(t, epos, evel, dpos, p: Params, mem: IntruderMemory):
    NUM_WP = WAYPOINTS.shape[1]
    
    min_drone_dist = float('inf')
    for i in range(p.NUM_DRONES):
        d = np.linalg.norm(epos - dpos[:, i])
        if d < min_drone_dist:
            min_drone_dist = d
            
    if min_drone_dist < p.rho_det:
        mem.detected_latch = True

    if not mem.detected_latch:
        state = 0 # Mission
        wp_idx = mem.current_wp
        target = WAYPOINTS[:, mem.current_wp]
        
        if np.linalg.norm(epos - target) < p.wp_tol and mem.current_wp < NUM_WP - 1:
            mem.current_wp += 1
            target = WAYPOINTS[:, mem.current_wp]
            
        dir_v = target - epos
        dm = np.linalg.norm(dir_v)
        a_enemy = np.zeros(2) if dm < 1e-3 else p.ae_max * dir_v / dm
    else:
        state = 2 # Evading
        wp_idx = mem.current_wp
        goal = WAYPOINTS[:, -1]
        dir_goal = goal - epos
        dg = np.linalg.norm(dir_goal)
        a_attract = np.zeros(2) if dg < 1e-3 else p.ae_max * dir_goal / dg
        
        a_repel = np.zeros(2)
        for i in range(p.NUM_DRONES):
            d_vec = epos - dpos[:, i]
            d_mag = np.linalg.norm(d_vec)
            if 1e-3 < d_mag < p.evade_falloff * p.rho_det:
                mag = p.ae_max * math.exp(-d_mag / (0.4 * p.rho_det))
                a_repel += mag * (d_vec / d_mag)
                
        repel_mag = np.linalg.norm(a_repel)
        a_repel_norm = a_repel / repel_mag if repel_mag > 1e-3 else np.zeros(2)
        
        blend = min(1.0, repel_mag / p.ae_max)
        a_raw = (1 - blend) * a_attract + blend * (p.evade_repel_w * a_repel_norm * p.ae_max)
        a_enemy = saturate(a_raw, p.ae_max)
        
    return a_enemy, state, wp_idx

# =========================================================
# SECTION 5: DYNAMICS (intruder_dynamics_fcn & drone_dynamics_fcn)
# =========================================================
def intruder_dynamics_fcn(a_enemy, epos, evel, p: Params):
    a = saturate(a_enemy, p.ae_max)
    evel_new = evel + (a - p.lambda_d * evel) * p.DT # Using same drag model
    spd = np.linalg.norm(evel_new)
    if spd > p.ve_max:
        evel_new = (evel_new / spd) * p.ve_max
    epos_new = epos + evel_new * p.DT
    return epos_new, evel_new

def drone_dynamics_fcn(accel_cmds, dpos, dvel, p: Params):
    dpos_new = np.zeros_like(dpos)
    dvel_new = np.zeros_like(dvel)
    
    for i in range(p.NUM_DRONES):
        a_i = saturate(accel_cmds[:, i], p.a_max)
        dv = dvel[:, i] + (a_i - p.lambda_d * dvel[:, i]) * p.DT
        spd = np.linalg.norm(dv)
        if spd > p.v_max:
            dv = (dv / spd) * p.v_max
            
        dvel_new[:, i] = dv
        dpos_new[:, i] = dpos[:, i] + dv * p.DT
        
    return dpos_new, dvel_new

def success_check_fcn(dpos, epos, p: Params):
    dist = np.linalg.norm(dpos - epos.reshape(2, 1), axis=0)
    suc = bool(np.all(dist <= p.rho_atk))
    return suc, dist

# =========================================================
# SECTION 6: MAIN LOOP AND VISUALIZATION
# =========================================================
def main():
    p = Params()
    print(f"=== Swarm Cornering Python Runner ===")
    print(f"NUM_DRONES = {p.NUM_DRONES} | DT = {p.DT} s | T_MAX = {p.T_MAX} s\n")

    # Initialization
    epos = np.array([40.0, 0.0])
    evel = np.array([0.0, 0.0])
    
    # 2x4 matrix just like MATLAB
    dpos = np.array([[-20.0, -20.0, -20.0, -25.0],
                     [  8.0,   0.0,  -8.0,   0.0]])
    dvel = np.zeros((2, 4))
    
    mem = IntruderMemory()
    steps = int(p.T_MAX / p.DT)
    
    success = False
    success_t = float('nan')

    # Setup matplotlib for live plotting
    if p.SHOW_ANIM:
        plt.ion()
        fig, ax = plt.subplots(figsize=(10, 7))
        colors = ['#33CCFF', '#33FF66', '#FFCC33', '#FF6633']

    for k in range(steps):
        t = k * p.DT

        # 1. Intruder Brain
        a_enemy, e_state, wp_idx = intruder_brain_fcn(t, epos, evel, dpos, p, mem)
        
        # 2. Intruder Dynamics
        epos, evel = intruder_dynamics_fcn(a_enemy, epos, evel, p)
        
        # 3. Swarm Coordinator
        accel_cmds, actions = swarm_coordinator_fcn(epos, evel, dpos, dvel, p)
        
        # 4. Drone Dynamics
        dpos, dvel = drone_dynamics_fcn(accel_cmds, dpos, dvel, p)
        
        # 5. Success Check
        suc, dist = success_check_fcn(dpos, epos, p)
        
        if suc and not success:
            success = True
            success_t = t
            print(f"[✓ SUCCESS] All {p.NUM_DRONES} drones cornered intruder at t = {t:.2f} s")

        # 6. Visualization
        if p.SHOW_ANIM and (k % p.ANIM_SKIP == 0 or k == 0):
            ax.clear()
            ax.set_facecolor('#0A0A19')
            fig.patch.set_facecolor('black')
            ax.tick_params(colors='white')
            for spine in ax.spines.values():
                spine.set_edgecolor('white')
            ax.set_aspect('equal')
            ax.grid(True, color='#333333')
            ax.set_xlim([-45, 60])
            ax.set_ylim([-30, 30])
            
            # Draw attack radius
            circ_atk = plt.Circle(epos, p.rho_atk, color='red', fill=True, alpha=0.1, ec='#FF4D4D')
            ax.add_patch(circ_atk)
            
            # Draw detection radius
            circ_det = plt.Circle(epos, p.rho_det, color='#CC4D4D', fill=False, ls='--')
            ax.add_patch(circ_det)
            
            # Draw Intruder
            ax.plot(epos[0], epos[1], marker='^', color='#FF3333', markersize=10, markeredgecolor='w')
            state_str = ['MISSION', 'DETECTED', 'EVADING'][e_state]
            ax.text(epos[0] + 0.5, epos[1] + 2, f'INTRUDER [{state_str}]', color='#FF8080', fontsize=8, fontweight='bold')
            
            # Draw Waypoints
            ax.plot(WAYPOINTS[0, :], WAYPOINTS[1, :], 'kx--', alpha=0.5, color='gray')
            
            # Draw Drones
            anames = ['None', 'Appr', 'W-CW', 'W-CCW', 'Atk', 'Ret', 'Sep', 'Ali', 'Coh']
            for i in range(p.NUM_DRONES):
                c = colors[i]
                circ_drone = plt.Circle(dpos[:, i], 1.5, color=c, fill=True, alpha=0.2, ec=c)
                ax.add_patch(circ_drone)
                ax.plot(dpos[0, i], dpos[1, i], marker='o', color=c, markersize=8, markeredgecolor='w')
                
                if np.linalg.norm(dvel[:, i]) > 0.05:
                    ax.quiver(dpos[0, i], dpos[1, i], dvel[0, i], dvel[1, i], color=c, scale=15, width=0.005)
                
                lbl = anames[actions[i]] if 0 <= actions[i] < len(anames) else ''
                ax.text(dpos[0, i]+1, dpos[1, i]+1.2, f'D{i}|{lbl}\nd={dist[i]:.1f}m', color=c, fontsize=8)

            sstr = '  [✓ CORNERED]' if success else ''
            ax.set_title(f't={t:.1f}s{sstr} | IntruderState: {state_str}', color='white', fontsize=12)
            
            plt.draw()
            plt.pause(0.001)

        if success and t > success_t + 5:
            break
            
    if not success:
        print(f"[INFO] Simulation ended at {p.T_MAX:.1f} s — cornering not achieved.")
    else:
        print("Simulation complete.")
    
    if p.SHOW_ANIM:
        plt.ioff()
        plt.show()

if __name__ == "__main__":
    main()
