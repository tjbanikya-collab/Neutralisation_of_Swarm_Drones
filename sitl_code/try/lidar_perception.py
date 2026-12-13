###LiDAR

import numpy as np


def is_friend(candidate_pos: np.ndarray, friendly_positions, tol: float = 1.5) -> bool:
    for fp in friendly_positions:
        if np.linalg.norm(candidate_pos - fp) < tol:
            return True
    return False


class EnemyTracker:
    """
    Constant-velocity alpha-beta filter with predict/correct separated so
    the control loop can dead-reckon every tick (predict) and only apply a
    correction when a new detection actually arrives (correct) -- standard
    predictor-corrector structure, kept simple rather than a full Kalman
    filter for now.

    Defaults favour smoothness (moderate alpha, lower beta) since TF03
    rotation-scan updates are expected to arrive sparser than the 10 Hz
    control loop; retune once real scan timing is measured on hardware.
    """

    def __init__(self, alpha: float = 0.6, beta: float = 0.15,
                 max_coast_time: float = 1.0):
        self.alpha = alpha
        self.beta = beta
        self.max_coast_time = max_coast_time  # seconds to keep dead-reckoning
        self.pos = None
        self.vel = np.zeros(2)
        self.time_since_update = 0.0
        self.initialized = False

    def reset(self):
        self.pos = None
        self.vel = np.zeros(2)
        self.time_since_update = 0.0
        self.initialized = False

    def predict(self, dt: float):
        """Advance the estimate with no new measurement (dead-reckon)."""
        if not self.initialized:
            return
        self.pos = self.pos + self.vel * dt
        self.time_since_update += dt

    def correct(self, measured_pos: np.ndarray, dt: float):
        """Fuse a new raw detection (already in world ENU)."""
        if not self.initialized:
            self.pos = measured_pos.copy()
            self.vel = np.zeros(2)
            self.initialized = True
        else:
            residual = measured_pos - self.pos
            self.pos = self.pos + self.alpha * residual
            self.vel = self.vel + (self.beta / max(dt, 1e-3)) * residual
        self.time_since_update = 0.0

    def is_stale(self) -> bool:
        return self.time_since_update > self.max_coast_time

    def get_state(self):
        """Returns (pos, vel, confidence). pos is None if never initialized."""
        if not self.initialized:
            return None, np.zeros(2), 0.0
        confidence = max(0.0, 1.0 - self.time_since_update / self.max_coast_time)
        return self.pos, self.vel, confidence
