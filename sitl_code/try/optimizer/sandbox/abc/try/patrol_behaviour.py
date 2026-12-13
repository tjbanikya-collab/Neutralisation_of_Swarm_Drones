import numpy as np
from scipy.optimize import linear_sum_assignment

from swarm_config import formation_radius

# PROPOSED 2026-09-21 (F-17): the last drone->slot assignment, for the
# hysteresis in calculate_dynamic_formation. Module state because the
# function is called from two places (patrol and neutralization) that
# share one swarm; reset whenever the drone count changes.
_ASSIGN = {'n': None, 'perm': None}


SWARM_CHECKPOINTS = np.array([
    [-45.0,  10.0,  50.0,  60.0,  20.0, -20.0, -50.0],
    [ 20.0,  45.0,  30.0, -10.0, -40.0, -35.0,  -5.0]
])
NUM_WPS = SWARM_CHECKPOINTS.shape[1]

def saturate(v, limit):
    # NaN comparisons are always False, so a NaN component used to sail
    # straight through unclamped (nm > limit evaluates False) and get
    # published as a PX4 velocity setpoint. Zero it instead of forwarding it.
    if not np.all(np.isfinite(v)):
        return np.zeros_like(v)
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
    # PROPOSED 2026-09-21 (F-17): cap it, so the ring sits near the swarm
    # and actually constrains relative positions (inf = old behaviour).
    lookahead = min(lookahead, getattr(p, 'formation_lookahead_max', float('inf')))
    lookahead = min(lookahead, dist_to_next_wp)      #never overshoot past wp
    F_c = proj_ref + t_dir * lookahead

    # Regular n-gon formation centred on F_c.
    # Vertex 0 is aligned with the forward (t_dir) direction so the
    # formation naturally faces the next waypoint regardless of n.
    # PROPOSED 2026-09-21 (F-17): radius grows with N so adjacent slots
    # stay >= formation_min_spacing apart (0 = old fixed formation_d ring).
    R = formation_radius(p.NUM_DRONES, p.formation_d,
                         getattr(p, 'formation_min_spacing', 0.0))
    slots = np.zeros((2, p.NUM_DRONES))
    fwd_angle = np.arctan2(t_dir[1], t_dir[0])
    for _s in range(p.NUM_DRONES):
        theta = fwd_angle + 2.0 * np.pi * _s / p.NUM_DRONES
        slots[:, _s] = F_c + R * np.array([np.cos(theta), np.sin(theta)])

    # Drone -> formation-slot assignment, minimizing total travel distance.
    # Hungarian algorithm rather than brute-force permutations: exact
    # optimum, polynomial instead of factorial. See optimizer/SPEC.md
    # §1.1(b) -- at N=8 the old search was 40,320 permutations per call,
    # twice per tick, inside a 100 ms budget.
    cost = np.linalg.norm(
        dpos_2d[:, :, None] - slots[:, None, :], axis=0)   # (drone, slot)
    drone_ind, slot_ind = linear_sum_assignment(cost)

    best_perm = np.empty(p.NUM_DRONES, dtype=int)
    best_perm[drone_ind] = slot_ind

    # PROPOSED 2026-09-21 (F-17): assignment hysteresis. Keep the previous
    # assignment unless the new optimum is formation_hysteresis cheaper.
    # Near-ties otherwise flip two converging drones' slots tick to tick,
    # crossing their paths (measured: 3 flips in 1.5 s, then contact).
    # A genuine re-layout -- a waypoint turn rotating the ring -- still
    # clears the margin and reassigns. 0 = old behaviour (pure optimum).
    h = getattr(p, 'formation_hysteresis', 0.0)
    if h > 0.0:
        prev = _ASSIGN['perm']
        if _ASSIGN['n'] == p.NUM_DRONES and prev is not None:
            idx = np.arange(p.NUM_DRONES)
            if cost[idx, best_perm].sum() > (1.0 - h) * cost[idx, prev].sum():
                best_perm = prev.copy()
        _ASSIGN['n'], _ASSIGN['perm'] = p.NUM_DRONES, best_perm.copy()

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
