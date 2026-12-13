### Neutralisation_Behaviour

import numpy as np
import patrol_behaviour
import itertools

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint,
                           VehicleCommand, VehicleLocalPosition)
from geometry_msgs.msg import PoseArray

import Deviated_Pursuit 
import PP_FF

# Captured the instant an engagement starts, cleared once back on patrol.
_pre_attack_wp = None
_pre_attack_pos = None


def reset_pre_attack(): 
    global _pre_attack_wp, _pre_attack_pos
    _pre_attack_wp, _pre_attack_pos = None, None


def get_pre_attack_state(): 
    return _pre_attack_wp, _pre_attack_pos


def swarm_form(dpos_2d, current_wp_idx):
# should the number change for the combo of camera and lidar we are using?
    max_dist = 0.0
    if _pre_attack_pos is not None:
        for i in range(dpos_2d.shape[1]):
            dist = np.linalg.norm(dpos_2d[:, i] - _pre_attack_pos[:, i])
            max_dist = max(max_dist, dist)
    else:
        next_wp = (current_wp_idx + 1) % patrol_behaviour.NUM_WPS
        for i in range(dpos_2d.shape[1]):
            _, dist = patrol_behaviour.get_line_projection(
                dpos_2d[:, i],
                patrol_behaviour.SWARM_CHECKPOINTS[:, current_wp_idx],
                patrol_behaviour.SWARM_CHECKPOINTS[:, next_wp]
            )
            max_dist = max(max_dist, dist)

    if max_dist <= 15.0: return 0.0
    if max_dist >= 60.0: return 1.0
    return (max_dist - 15.0) / 45.0
    
    
def decision_movement():
#something to decide either pp_ff or dp for the movement


def interception_dp
#pull the info from subcode of deviated pursuit
#interception orders

def interception_pp
#pull the info from subcode of pure pursuit with fakes and feints
#interception orders


def execute_neutralization(dpos_2d, dvel_2d, epos_2d, evel_2d, risk_trail, p, current_wp_idx):
    vel_cmds = np.zeros((2, p.NUM_DRONES))
    roles = np.zeros(p.NUM_DRONES, dtype=int) # this function is only for deciding the role of the individual drones in the swarm

    if 0.5 <= risk_trail < 0.85:
        roles[0], roles[1], roles[2], roles[3] = 1, 1, 2, 3 # we need to change this to have a decentralised layer to have the swarm decide which drone gets which role
    else:
        roles[:] = 1

    #slots, best_perm = patrol_behaviour.calculate_dynamic_formation(dpos_2d, roles, current_wp_idx, p)

    #atk_idx = np.where(roles == 1)[0]
    #cutoff_pts = assign_cutoff_bearings(atk_idx, dpos_2d, epos_2d, evel_2d, cutoff_radius=p.rho_det * 0.6)

    for i in range(p.NUM_DRONES):
        if roles[i] == 0 or roles[i] == 3:
            nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
            vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
        elif roles[i] == 1:
            vel_cmds[:, i] = f_intercept_deviated(
                dpos_2d[:, i], cutoff_pts[i], epos_2d, p.v_max)
        elif roles[i] == 2:
            anchor_idx, atk_idx = np.where(roles == 3)[0], np.where(roles == 1)[0]
            if len(anchor_idx) > 0 and len(atk_idx) > 0:
                ideal_midpoint = (dpos_2d[:, anchor_idx[0]] + np.mean(dpos_2d[:, atk_idx], axis=1)) / 2.0
                nav_vec = ideal_midpoint - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
            else:
                nav_vec = slots[:, best_perm[i]] - dpos_2d[:, i]
                vel_cmds[:, i] = patrol_behaviour.saturate(1.5 * nav_vec, p.v_max)
                
    return vel_cmds
    
    
def futility_cal():
    #### futility > 0.7 -> avoid intruder rather than neutralising them: fuitility = weight1 * distance from swarm centre + weight2 * difference of direction between the intruder and swarm + weight3 * something with planar thing for 3d (currently 2d so weight3 =0)


