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

    # Drone Dynamics - Tuned for aggressive hunting
    lambda_d = 0.35
    a_max =0.3     # only during high chase
    v_max = 5.00     

    # Enemy Dynamics for now it will be slower than swarm but ideally it should be at the same speed as our swarm
    ae_max = 0.2
    ve_max = 4.00    

    # Operational Parameters
    rho_det = 10.0     # sensor radius
    rho_kill = 2.5     # Neutralization distance
    rho_safe = 3.0     # Friendly separation buffer zone
    formation_d = 5.0  # Spacing for the 'Plus' formation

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
# SECTION 2: ROBUST GEOMETRIC UTILITIES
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

# =========================================================
# SECTION 3: CORE BEHAVIORAL FUNCTIONS
# =========================================================
def swarm_form(dpos, active_wps):
    """Calculates deviation risk. Now allows massive 50m deviations for hunting."""
    max_dist = 0.0
    for i in range(dpos.shape[1]):
        wp_idx = active_wps[i]
        next_wp = (wp_idx + 1) % NUM_WPS
        xa = SWARM_CHECKPOINTS[:, wp_idx]
        xb = SWARM_CHECKPOINTS[:, next_wp]
        _, dist = get_line_projection(dpos[:, i], xa, xb)
        max_dist = max(max_dist, dist)
            
    if max_dist <= 15.0: return 0.0   # 15m free-roam zone
    if max_dist >= 50.0: return 1.0   # 50m absolute leash limit
    return (max_dist - 15.0) / 35.0

def f_intercept(pos_i, vel_i, epos, evel, a_max):
    """Predictive pure-pursuit logic to hunt and ram the target."""
    dist_vec = epos - pos_i
    dist_mag = np.linalg.norm(dist_vec)
    if dist_mag < 1e-5: return np.zeros(2)
    
    # Calculate interception lead time based on relative velocity closure
    rel_v = max(np.linalg.norm(vel_i - evel), 0.1)
    t_close = dist_mag / rel_v
    t_close = min(t_close, 1.5) # Cap prediction to 1.5 seconds ahead
    
    target_pt = epos + evel * t_close
    nav_vec = target_pt - pos_i
    return saturate(a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), a_max)

def f2_comms(pos_i, pos_anchor, pos_attackers, a_max):
    """Maintains a network relay between the anchor and the hunters."""
    if len(pos_attackers) == 0: return np.zeros(2)
    avg_atk_pos = np.mean(pos_attackers, axis=0)
    ideal_midpoint = (pos_anchor + avg_atk_pos) / 2.0
    dir_mid = ideal_midpoint - pos_i
    dm = np.linalg.norm(dir_mid)
    return np.zeros(2) if dm < 1e-5 else a_max * (dir_mid / dm)

# =========================================================
# SECTION 4: TACTICAL & FORMATION COORDINATION
# =========================================================
def calculate_dynamic_formation(dpos, roles, p: Params):
    # 1. Consensus on Reference Center (Prioritize Transit/Anchor drones)
    anchor_idx = np.where(roles == 3)[0]
    transit_idx = np.where(roles == 0)[0]
    
    if len(anchor_idx) > 0:
        ref_pos = dpos[:, anchor_idx[0]]
    elif len(transit_idx) > 0:
        ref_pos = np.mean(dpos[:, transit_idx], axis=1)
    else:
        ref_pos = np.mean(dpos, axis=1)

    # 2. Map to nearest path segment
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

    # 3. Create directional Plus (+) templates
    xa = SWARM_CHECKPOINTS[:, best_wp]
    xb = SWARM_CHECKPOINTS[:, (best_wp + 1) % NUM_WPS]
    t_vec = xb - xa
    t_dir = t_vec / max(np.linalg.norm(t_vec), 1e-5)
    n_dir = np.array([-t_dir[1], t_dir[0]]) 

    F_c = proj_ref + t_dir * 5.0 # Center carrot

    slots = np.zeros((2, 4))
    d = p.formation_d
    slots[:, 0] = F_c + t_dir * d # Front
    slots[:, 1] = F_c - t_dir * d # Back
    slots[:, 2] = F_c + n_dir * d # Left
    slots[:, 3] = F_c - n_dir * d # Right

    # 4. Optimal Hungarian-style Assignment (O(N!))
    # Drones automatically adapt to the slots most logical based on current scatter.
    # If 2 drones hunt, the remaining 2 naturally absorb the Front/Back core slots!
    best_cost = float('inf')
    best_perm = None
    for perm in itertools.permutations(range(p.NUM_DRONES)):
        cost = 0
        for i in range(p.NUM_DRONES):
            cost += np.linalg.norm(dpos[:, i] - slots[:, perm[i]])
        if cost < best_cost:
            best_cost = cost
            best_perm = perm

    return slots, best_perm

def swarm_tactical_coordinator(dpos, dvel, epos, evel, active_wps, enemy_active, p: Params):
    accel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int)  # 0:Transit, 1:Hunt, 2:Comms, 3:Anchor
    
    risk_trail = swarm_form(dpos, active_wps)
    
    detect_count = 0
    if enemy_active:
        for i in range(p.NUM_DRONES):
            if np.linalg.norm(dpos[:, i] - epos) < p.rho_det:
                detect_count += 1
            
    enemy_locked = detect_count > 0

    # 1. State Machine Role Assignment
    if not enemy_active or not enemy_locked or risk_trail >= 0.85:
        roles[:] = 0 # Futile, Dead, or over-extended -> Fall back to patrol
    elif 0.5 <= risk_trail < 0.85:
        # Stretch limit: 2 Hunt, 1 relays Comms, 1 anchors the formation to the flight path
        roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3 
    else:
        # Safe distance from path: FULL SWARM HUNT
        roles[:] = 1 

    # 2. Dynamic Formation Computation
    slots, best_perm = calculate_dynamic_formation(dpos, roles, p)

    # 3. Kinematic Executions
    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            # Transit & Anchor lock to assigned slots
            target_slot = slots[:, best_perm[i]]
            nav_vec = target_slot - dpos[:, i]
            accel_cmds[:, i] = saturate(p.a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), p.a_max)
            
        elif roles[i] == 1:
            # INTERCEPT AND DESTROY
            accel_cmds[:, i] = f_intercept(dpos[:, i], dvel[:, i], epos, evel, p.a_max)
            
        elif roles[i] == 2:
            anchor_idx = np.where(roles == 3)[0]
            atk_idx = np.where(roles == 1)[0]
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                pos_anchor = dpos[:, anchor_idx[0]]
                pos_atks = [dpos[:, a] for a in atk_idx]
                accel_cmds[:, i] = f2_comms(dpos[:, i], pos_anchor, pos_atks, p.a_max)
            else:
                target_slot = slots[:, best_perm[i]]
                nav_vec = target_slot - dpos[:, i]
                accel_cmds[:, i] = saturate(p.a_max * (nav_vec / max(np.linalg.norm(nav_vec), 1e-5)), p.a_max)

    # 4. Flocking Avoidance Overlay
    for i in range(p.NUM_DRONES):
        a_rep = np.zeros(2)
        for j in range(p.NUM_DRONES):
            if i == j: continue
            dv = dpos[:, i] - dpos[:, j]
            dm = np.linalg.norm(dv)
            if 0 < dm < p.rho_safe:
                a_rep += (dv / dm) * (p.rho_safe - dm) / p.rho_safe
        accel_cmds[:, i] = saturate(accel_cmds[:, i] + (a_rep * p.a_max * 1.5), p.a_max)

    return accel_cmds, roles, risk_trail, slots

# =========================================================
# SECTION 5: RANDOMIZED ENEMY PATROL ENGINE
# =========================================================
def intruder_brain(t, epos, evel, dpos, enemy_active, p: Params, mem: IntruderMemory):
    if not enemy_active:
        return np.zeros(2), "NEUTRALIZED"

    locked_drones = sum(1 for i in range(p.NUM_DRONES) if np.linalg.norm(epos - dpos[:, i]) < p.rho_det)
    
    if locked_drones >= 1:
        mem.detected_latch = True
        mem.safe_ticks = 0
    else:
        mem.safe_ticks += 1
        if mem.safe_ticks > (3.0 / p.DT):
            mem.detected_latch = False

    if mem.detected_latch:
        swarm_center = np.mean(dpos, axis=1)
        flee_vec = epos - swarm_center
        
        a_repel = np.zeros(2)
        for i in range(p.NUM_DRONES):
            d_vec = epos - dpos[:, i]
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
    
    start_x, start_y = SWARM_CHECKPOINTS[0, 0], SWARM_CHECKPOINTS[1, 0]
    dpos = np.array([[start_x-3, start_x+3, start_x-2, start_x+2],
                     [start_y-3, start_y-2, start_y+3, start_y+2]])
    dvel = np.zeros((2, 4))
    active_wps = np.zeros(p.NUM_DRONES, dtype=int)
    
    epos = np.array([-20.0, 10.0])
    evel = np.zeros(2)
    enemy_active = True
    mem = IntruderMemory()
    
    steps = int(p.T_MAX / p.DT)
    
    if p.SHOW_ANIM:
        plt.ion()
        fig, ax = plt.subplots(figsize=(11, 8))
        colors = ['#00E5FF', '#39FF14', '#FF007F', '#FFD700']

    for k in range(steps):
        t = k * p.DT
        
        # Check waypoint progression
        for i in range(p.NUM_DRONES):
            idx = active_wps[i]
            target_wp = SWARM_CHECKPOINTS[:, (idx + 1) % NUM_WPS]
            if np.linalg.norm(dpos[:, i] - target_wp) < 6.0:
                active_wps[i] = (idx + 1) % NUM_WPS

        # Check Kill Condition
        if enemy_active:
            for i in range(p.NUM_DRONES):
                if np.linalg.norm(dpos[:, i] - epos) <= p.rho_kill:
                    enemy_active = False
                    evel = np.zeros(2)
                    break

        # Run Brains
        a_enemy, e_state = intruder_brain(t, epos, evel, dpos, enemy_active, p, mem)
        accel_cmds, roles, r_trail, slots = swarm_tactical_coordinator(dpos, dvel, epos, evel, active_wps, enemy_active, p)
        
        # Integrate Physics
        evel = saturate(evel + (a_enemy - p.lambda_d * evel) * p.DT, p.ve_max)
        epos += evel * p.DT
        
        for i in range(p.NUM_DRONES):
            dvel[:, i] = saturate(dvel[:, i] + (accel_cmds[:, i] - p.lambda_d * dvel[:, i]) * p.DT, p.v_max)
            dpos[:, i] += dvel[:, i] * p.DT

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
                ax.plot(epos[0], epos[1], marker='X', color=e_color, markersize=9)
            else:
                e_color = '#555555'
                ax.plot(epos[0], epos[1], marker='X', color=e_color, markersize=12, alpha=0.5)
            
            ax.text(epos[0]+1.5, epos[1]+1, f"ENEMY [{e_state}]", color=e_color, fontsize=8, fontweight='bold')
            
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
                
                # Make hunters visually distinct
                if roles[i] == 1:
                    ax.plot(dpos[0, i], dpos[1, i], marker='^', color=c, markersize=9, markeredgecolor='w')
                else:
                    ax.plot(dpos[0, i], dpos[1, i], marker='o', color=c, markersize=7, markeredgecolor='w')
                    
                ax.text(dpos[0, i]+1.2, dpos[1, i]+1.2, f"D{i}:{r_names[roles[i]]}", color=c, fontsize=8)
                
                if np.linalg.norm(dvel[:, i]) > 0.2:
                    ax.quiver(dpos[0, i], dpos[1, i], dvel[0, i], dvel[1, i], color=c, scale=25, width=0.003, alpha=0.7)
                
            status_color = '#39FF14' if not enemy_active else 'white'
            ax.set_title(f"Time: {t:.1f}s | Path Leash Used: {r_trail*100:.0f}%", color=status_color, fontsize=11, fontweight='bold')
            plt.draw()
            plt.pause(0.001)

    if p.SHOW_ANIM:
        plt.ioff()
        plt.show()

if __name__ == "__main__":
    main()
