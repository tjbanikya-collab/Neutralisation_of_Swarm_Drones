import numpy as np
from scipy.optimize import linear_sum_assignment

from swarm_config import formation_radius

# CHANGE 2026-09-21 (F-17, approved by user): the last drone->slot assignment, for the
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
    # CHANGE 2026-09-21 (F-17, approved by user): cap it, so the ring sits near the swarm
    # and actually constrains relative positions (inf = old behaviour).
    lookahead = min(lookahead, getattr(p, 'formation_lookahead_max', float('inf')))
    lookahead = min(lookahead, dist_to_next_wp)      #never overshoot past wp
    F_c = proj_ref + t_dir * lookahead

    # Regular n-gon formation centred on F_c.
    # Vertex 0 is aligned with the forward (t_dir) direction so the
    # formation naturally faces the next waypoint regardless of n.
    # CHANGE 2026-09-21 (F-17, approved by user): radius grows with N so adjacent slots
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

    # CHANGE 2026-09-21 (F-17, approved by user): assignment hysteresis. Keep the previous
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

# CHANGE 2026-09-21 (F-17, approved by user): virtual-structure patrol state -- the fixed
# drone->offset assignment and when patrol last ran (a gap means the swarm
# is re-entering patrol, e.g. after an engagement, and must re-assign).
_VS = {'n': None, 'perm': None, 'last': None}


def reset_patrol_assignment():
    """
    CHANGE 2026-10-01 (F-21, approved by user): force the next patrol tick to
    re-solve the slot assignment. Called by the swarm node when a drone's
    flight-phase gate opens (mission release). The assignment used to be
    solved on the very first control tick -- on the ground, before every
    drone's position had arrived (placeholders at (0, 0)) -- and then held
    through the climb, so at release drones flew straight to WRONG slots and
    crossed (WORKLOG §38: wrong slots at release in 1/2/9/17/43 % of trials
    at N=3/4/5/6/8; all 27 patrol-start contacts were in such trials).
    Re-solving at release uses real positions, which is the identity.
    """
    _VS['last'] = None


def _patrol_virtual_structure(dpos_2d, current_wp_idx, p):
    """
    CHANGE 2026-09-21 (F-17, approved by user): patrol as a VIRTUAL STRUCTURE.

    The old law sends every drone to its own slot on a ring centred up to
    30 m ahead (and 30 m off-track at start), re-solving the slot
    assignment every tick. Nothing in that law keeps two drones' paths
    from crossing -- measured: tandem drones converging at turns, slot
    assignments flipping on near-ties, and (with hysteresis) a crossing
    assignment held until contact. Spacing alone cannot fix it.

    Here the formation is a rigid ring centred on the swarm's OWN
    centroid c, with radius formation_radius(N) (neighbours >=
    formation_min_spacing apart) and a world-fixed orientation -- the
    same layout the swarm spawns in, so at release the assignment is the
    identity and nobody moves. Each drone commands

        v_i = v_lead + formation_k * (c + o_perm(i) - p_i)

    where v_lead is ONE velocity shared by the whole swarm (toward the
    same patrol goal point the slot law used), capped at
    formation_speed_frac * v_max so every drone keeps headroom to hold
    its offset. Because the ring is symmetric (sum of offsets = 0) the
    formation terms cancel in the centroid: c moves with v_lead alone,
    and in the frame moving with it each drone flies STRAIGHT at its own
    offset. The assignment minimises total distance, and minimum-sum
    straight-line matchings never cross -- so re-forming (after takeoff
    or an engagement) is crossing-free by construction, and in steady
    state neighbours simply hold their gap. The assignment is solved
    once on entering patrol and then held.
    """
    import time
    n = p.NUM_DRONES
    c = dpos_2d.mean(axis=1)

    best_wp = current_wp_idx % NUM_WPS
    xa = SWARM_CHECKPOINTS[:, best_wp]
    xb = SWARM_CHECKPOINTS[:, (best_wp + 1) % NUM_WPS]
    t_dir = (xb - xa) / max(np.linalg.norm(xb - xa), 1e-5)
    proj, _ = get_line_projection(c, xa, xb)
    dist_to_next = np.linalg.norm(xb - proj)
    lookahead = min(max(dist_to_next * 0.75, 5.0), dist_to_next)
    goal = proj + t_dir * lookahead
    v_lead = saturate(1.5 * (goal - c), p.v_max * getattr(p, 'formation_speed_frac', 0.8))

    R = formation_radius(n, p.formation_d, getattr(p, 'formation_min_spacing', 0.0))
    ang = 2.0 * np.pi * np.arange(n) / n
    offsets = np.vstack([R * np.cos(ang), R * np.sin(ang)])       # (2, n), world-fixed

    now = time.monotonic()
    reentry = _VS['last'] is None or now - _VS['last'] > 0.5 or _VS['n'] != n
    _VS['last'] = now
    if reentry:
        slots = c[:, None] + offsets
        cost = np.linalg.norm(dpos_2d[:, :, None] - slots[:, None, :], axis=0)
        d_ind, s_ind = linear_sum_assignment(cost)
        perm = np.empty(n, dtype=int)
        perm[d_ind] = s_ind
        _VS['n'], _VS['perm'] = n, perm
    perm = _VS['perm']

    k = getattr(p, 'formation_k', 1.0)
    vel_cmds = np.zeros((2, n))
    for i in range(n):
        v = v_lead + k * (c + offsets[:, perm[i]] - dpos_2d[:, i])
        vel_cmds[:, i] = saturate(v, p.v_max)
    return vel_cmds


# Change the argument from active_wps to current_wp_idx
def execute_patrol(dpos_2d, current_wp_idx, p):
    if getattr(p, 'patrol_mode', 'slots') == 'virtual_structure':
        return _patrol_virtual_structure(dpos_2d, current_wp_idx, p)
    vel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int) 
    
    # CHANGE: Pass current_wp_idx forward
    slots, best_perm = calculate_dynamic_formation(dpos_2d, roles, current_wp_idx, p)
    
    for i in range(p.NUM_DRONES):
        nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
        vel_cmds[:, i] = saturate(1.5 * nav_vec, p.v_max) 
        
    return vel_cmds
