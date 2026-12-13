import numpy as np

DRONE_SPAWN_ENU: dict[str, tuple[float, float]] = {
    'px4_0': (0.0,  0.0),
    'px4_1': (2.0,  0.0),
    'px4_2': (0.0,  2.0),
    'px4_3': (2.0,  2.0),
    'px4_4': (40.0, 40.0),   # enemy
}


def local_ned_to_world_enu(msg_x: float, msg_y: float, drone_name: str) -> np.ndarray:
    spawn_east, spawn_north = DRONE_SPAWN_ENU[drone_name]
    world_east  = msg_y + spawn_east    # NED y  = East
    world_north = msg_x + spawn_north   # NED x  = North
    return np.array([world_east, world_north])


def vel_ned_to_enu(vx: float, vy: float) -> np.ndarray:
    return np.array([vy, vx])   # East=vy, North=vx


def vel_enu_to_ned(vel_enu: np.ndarray) -> tuple[float, float]:
    return float(vel_enu[1]), float(vel_enu[0])   # swap: North→vx, East→vy

DRONE_SPAWN_NP: dict[str, np.ndarray] = {
    name: np.array([e, n]) for name, (e, n) in DRONE_SPAWN_ENU.items()
}
