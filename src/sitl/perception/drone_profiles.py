### drone_profiles.py
"""
Per-drone profile consumed by role_allocation.py's fitness-based role
assignment.

This swarm is homogeneous multicopters for this project, so every
profile below is identical and `role_preference` is uniform across every
role -- it does not currently change which drone gets picked for what;
only the geometric-fitness term in role_allocation._role_cost does that
today. The interface is still profile-shaped (rather than hardcoding a
uniform cost directly into role_allocation) so that adding a
heterogeneous airframe later only means adding new numbers here, not a
new cost function or a second refactor of the allocator.

Heterogeneity itself (e.g. a fixed-wing type) was deliberately deferred:
it isn't just a preference weight, it also breaks kinematic assumptions
baked into saturate()/camera_cueing (no minimum speed, no turn-radius
limit) that would need their own design pass. Not needed for this
project's current scope.
"""

from dataclasses import dataclass, field


@dataclass
class DroneProfile:
    drone_type: str = 'multicopter'
#Preference weight in [0, 1] per role; 1.0 = fully suited to the role, 0.0 = should never be assigned it. Uniform for every role today since the swarm is homogeneous.
    role_preference: dict = field(default_factory=lambda: {
        'anchor':   1.0,
        'attacker': 1.0,
        'support':  1.0,
        'transit':  1.0,
    })


def default_profiles(n_drones):
    """One identical multicopter profile per drone."""
    return [DroneProfile() for _ in range(n_drones)]
