### Camera Cueing


import numpy as np
from gps_imu_sim import wrap_angle

def bearing_to_target(pos_i: np.ndarray, target_pos: np.ndarray) -> float:

    delta = target_pos - pos_i
    return np.arctan2(delta[1], delta[0])


def required_yaw(pos_j: np.ndarray, target_pos: np.ndarray,
                  cam_boresight_offset: float) -> float:

    theta_j = bearing_to_target(pos_j, target_pos)
    return wrap_angle(theta_j - cam_boresight_offset)


def yaw_error(yaw_current: float, yaw_cmd: float) -> float:

    return wrap_angle(yaw_cmd - yaw_current)


def acquisition_time(yaw_current: float, yaw_cmd: float, omega_max: float) -> tuple[float, float]:

    d_psi = yaw_error(yaw_current, yaw_cmd)
    t_acq = abs(d_psi) / max(omega_max, 1e-5)
    return d_psi, t_acq


def line_of_sight_blocked(pos_j: np.ndarray, target_pos: np.ndarray,
                           other_positions: list[np.ndarray],
                           corridor_width: float = 1.5) -> bool:

    los = target_pos - pos_j
    los_len = np.linalg.norm(los)
    if los_len < 1e-5:
        return False
    los_dir = los / los_len
    for p_other in other_positions:
        v = p_other - pos_j
        proj = np.dot(v, los_dir)
        if 0.0 < proj < los_len:
            perp_dist = np.linalg.norm(v - proj * los_dir)
            if perp_dist < corridor_width:
                return True
    return False


def selection_cost(d_psi: float, dist_to_target: float, occluded: bool,
                    w1: float = 1.0, w2: float = 0.1, w3: float = 5.0) -> float:

    return w1 * abs(d_psi) + w2 * dist_to_target + w3 * float(occluded)


def select_cueing_drones(dpos_2d: np.ndarray, yaws, target_pos: np.ndarray,
                          cam_boresights, omega_max: float,
                          n_select: int = 1) -> dict[int, float]:

    n = dpos_2d.shape[1]
    scored = []
    for j in range(n):
        yaw_cmd = required_yaw(dpos_2d[:, j], target_pos, cam_boresights[j])
        d_psi, _ = acquisition_time(yaws[j], yaw_cmd, omega_max)
        others = [dpos_2d[:, k] for k in range(n) if k != j]
        occluded = line_of_sight_blocked(dpos_2d[:, j], target_pos, others)
        dist = np.linalg.norm(target_pos - dpos_2d[:, j])
        scored.append((selection_cost(d_psi, dist, occluded), j, yaw_cmd))

    scored.sort(key=lambda c: c[0])
    chosen = scored[:max(0, min(n_select, n))]
    return {j: yaw_cmd for _, j, yaw_cmd in chosen}


def coverage_gap_deg(n_cameras: int, fov_deg: float) -> float:

    return max(0.0, 360.0 / n_cameras - fov_deg)


def triangulate_bearings(pos_i: np.ndarray, theta_i: float,
                          pos_j: np.ndarray, theta_j: float):

    d_i = np.array([np.cos(theta_i), np.sin(theta_i)])
    d_j = np.array([np.cos(theta_j), np.sin(theta_j)])
    cross_ij = d_i[0] * d_j[1] - d_i[1] * d_j[0]
    if abs(cross_ij) < 1e-6:
        return None
    diff = pos_j - pos_i
    cross_diff_dj = diff[0] * d_j[1] - diff[1] * d_j[0]
    t = cross_diff_dj / cross_ij
    return pos_i + t * d_i


def yaw_rate_command(yaw_current: float, yaw_desired: float,
                      k_psi: float, omega_max: float) -> float:

    d_psi = wrap_angle(yaw_desired - yaw_current)
    rate = k_psi * d_psi
    return float(np.clip(rate, -omega_max, omega_max))