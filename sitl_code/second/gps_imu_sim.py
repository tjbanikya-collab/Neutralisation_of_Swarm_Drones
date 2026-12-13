import numpy as np

DRONE_SPAWN_ENU: dict[str, tuple[float, float]] = {
    'px4_0': (0.0,  0.0),
    'px4_1': (2.0,  0.0),
    'px4_2': (0.0,  2.0),
    'px4_3': (2.0,  2.0),
    'px4_4': (40.0, 40.0),   # enemy
}


def wrap_angle(angle: float) -> float:
    """Wrap an angle (radians) into (-pi, pi]."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def local_ned_to_world_enu(msg_x: float, msg_y: float, drone_name: str) -> np.ndarray:
    spawn_east, spawn_north = DRONE_SPAWN_ENU[drone_name]
    world_east  = msg_y + spawn_east    # NED y  = East
    world_north = msg_x + spawn_north   # NED x  = North
    return np.array([world_east, world_north])


def vel_ned_to_enu(vx: float, vy: float) -> np.ndarray:
    return np.array([vy, vx])   # East=vy, North=vx


def vel_enu_to_ned(vel_enu: np.ndarray) -> tuple[float, float]:
    return float(vel_enu[1]), float(vel_enu[0])   # swap: North->vx, East->vy


def heading_ned_to_yaw_enu(heading_ned: float) -> float:
    """
    PX4 VehicleLocalPosition.heading is measured from North, clockwise
    positive (aviation convention). Every bearing/yaw calculation added for
    the camera-cueing work (camera_cueing.py) uses the ENU math convention
    already established elsewhere in this file: atan2(y, x) with x=East,
    y=North, counter-clockwise positive. Without this conversion, yaw-rate
    commands built from the two conventions directly would silently point
    cameras at the wrong bearing (mirrored/offset), so route every drone's
    reported heading through this before using it as "current yaw".
    """
    return wrap_angle(np.pi / 2.0 - heading_ned)


def lidar_hit_to_world_enu(drone_pos_enu: np.ndarray, drone_yaw_enu: float,
                            mount_yaw_offset: float, azimuth_enc: float,
                            range_m: float) -> np.ndarray:
    """
    Convert one TF03 range return (rotating-mount pseudo-3D scan, see
    documentation Ch. 3.1) into a world-ENU point.

    drone_pos_enu    : (2,) this drone's own world-ENU position
    drone_yaw_enu     : this drone's current yaw, ENU convention (use
                        heading_ned_to_yaw_enu on the raw VehicleLocalPosition
                        heading first)
    mount_yaw_offset  : fixed offset of the LiDAR's azimuth-zero relative to
                        drone body-forward (rad)
    azimuth_enc       : spin-encoder angle at the instant of this return,
                        in the sensor's own rotating frame (rad)
    range_m           : TF03 range reading for this return (m)

    TBD: extend with a tilt/elevation term once the two-axis (fast-spin +
    slow-nod) mechanism and its encoder are wired up -- this stays a 2D
    horizontal-plane transform for now, matching the rest of the
    swarm/enemy model.
    """
    theta = drone_yaw_enu + mount_yaw_offset + azimuth_enc
    return drone_pos_enu + range_m * np.array([np.cos(theta), np.sin(theta)])


DRONE_SPAWN_NP: dict[str, np.ndarray] = {
    name: np.array([e, n]) for name, (e, n) in DRONE_SPAWN_ENU.items()
}
