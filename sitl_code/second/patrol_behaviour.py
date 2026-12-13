import numpy as np
import itertools


SWARM_CHECKPOINTS = np.array([
    [-45.0,  10.0,  50.0,  60.0,  20.0, -20.0, -50.0],
    [ 20.0,  45.0,  30.0, -10.0, -40.0, -35.0,  -5.0]
])
NUM_WPS = SWARM_CHECKPOINTS.shape[1]

def saturate(v, limit):
    nm = np.linalg.norm(v)
    if nm > limit and nm > 1e-5: return (v / nm) * limit
    return v.copy()

def get_line_projection(p_pt, a, b):
    ap = p_pt - a
    ab = b - a
    ab_nm = np.linalg.norm(ab)
    if ab_nm < 1e-5: return a.copy(), 0.0
    t = max(0.0, min(1.0, np.dot(ap, ab) / (ab_nm ** 2)))
    proj = a + t * ab
    return proj, np.linalg.norm(p_pt - proj)

# Change the argument from active_wps to current_wp_idx
def calculate_dynamic_formation(dpos_2d, roles, current_wp_idx, p):
    anchor_idx = np.where(roles == 3)[0]
    transit_idx = np.where(roles == 0)[0]

    if len(anchor_idx) > 0:
        ref_pos = dpos_2d[:, anchor_idx[0]]
    elif len(transit_idx) > 0:
        ref_pos = np.mean(dpos_2d[:, transit_idx], axis=1)
    else:
        ref_pos = np.mean(dpos_2d, axis=1)

    #CHANGE: Direct assignment, no more averaging or rounding errors
    best_wp = current_wp_idx % NUM_WPS
    next_wp = (best_wp + 1) % NUM_WPS


    xa = SWARM_CHECKPOINTS[:, best_wp]
    xb = SWARM_CHECKPOINTS[:, (best_wp + 1) % NUM_WPS]
    t_vec = xb - xa
    t_dir = (xb - xa) / max(np.linalg.norm(xb - xa), 1e-5)
    n_dir = np.array([-t_dir[1], t_dir[0]])

    proj_ref, _ = get_line_projection(ref_pos, xa, xb)

    dist_to_next_wp = np.linalg.norm(xb - proj_ref)
    lookahead = max(dist_to_next_wp * 0.75, 5.0)   #75% of the way to next wp
    lookahead = min(lookahead, dist_to_next_wp)      #never overshoot past wp
    F_c = proj_ref + t_dir * lookahead

    slots = np.zeros((2, p.NUM_DRONES))

    slots[:, 0] = F_c + t_dir * p.formation_d
    slots[:, 1] = F_c - t_dir * p.formation_d
    slots[:, 2] = F_c + n_dir * p.formation_d
    slots[:, 3] = F_c - n_dir * p.formation_d

    best_cost = float('inf')
    best_perm = list(range(p.NUM_DRONES))
    for perm in itertools.permutations(range(p.NUM_DRONES)):
        cost = sum(np.linalg.norm(dpos_2d[:, i] - slots[:, perm[i]]) for i in range(p.NUM_DRONES))
        if cost < best_cost: 
            best_cost, best_perm = cost, perm

    return slots, best_perm

# Change the argument from active_wps to current_wp_idx
def execute_patrol(dpos_2d, current_wp_idx, p):
    vel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int) 
    
    # CHANGE: Pass current_wp_idx forward
    slots, best_perm = calculate_dynamic_formation(dpos_2d, roles, current_wp_idx, p)
    
    for i in range(p.NUM_DRONES):
        nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
        vel_cmds[:, i] = saturate(1.5 * nav_vec, p.v_max) 
        
    return vel_cmds
