"""
SPEC.md §1.1(b) / §6.1 gate.

The brute-force `itertools.permutations` assignment searches in
`role_allocation.assign_roles` and
`patrol_behaviour.calculate_dynamic_formation` were replaced with the
Hungarian algorithm (`scipy.optimize.linear_sum_assignment`). This test
proves the replacement is an exact optimum, not an approximation, by
comparing it against the original brute-force search it replaced.

**This must pass before the optimizer is allowed to run.**

What is compared is the total assignment COST, not the specific
permutation. Both problems have exactly-tied optima (anchor and support
score identically; symmetric formation slots are equidistant from a
symmetric drone cluster), so two solvers can return different, equally
optimal assignments. Requiring identical permutations would be testing
tie-break order, not optimality.

Run:  python3 test_assignment_matches_bruteforce.py
"""

import itertools
import sys

import numpy as np

import patrol_behaviour
import role_allocation
import drone_profiles


TOL = 1e-9


class _Params:
    """Minimal stand-in for code_swarm_go2.Params."""
    def __init__(self, n):
        self.NUM_DRONES = n
        self.formation_d = 5.0


# ── Reference implementations: the exact code that was replaced ──────────

def _bruteforce_role_cost(dpos_2d, epos_2d, risk_trail, profiles, p):
    n = p.NUM_DRONES
    team = role_allocation._team_composition(risk_trail, n)
    best_cost = float('inf')
    for perm in itertools.permutations(range(n)):
        cost = sum(
            role_allocation._role_cost(
                team[slot], perm[slot], dpos_2d, epos_2d, profiles)
            for slot in range(n)
        )
        best_cost = min(best_cost, cost)
    return best_cost


def _bruteforce_formation_cost(dpos_2d, slots, n):
    best_cost = float('inf')
    for perm in itertools.permutations(range(n)):
        cost = sum(
            np.linalg.norm(dpos_2d[:, i] - slots[:, perm[i]]) for i in range(n)
        )
        best_cost = min(best_cost, cost)
    return best_cost


# ── Cost of what the production (Hungarian) code actually returned ───────

def _cost_of_roles(roles, dpos_2d, epos_2d, risk_trail, profiles, p):
    """Re-score the production assignment under the same cost model.

    assign_roles returns role CODES per drone, so rebuild the
    (slot -> drone) pairing by matching each team slot to a drone
    carrying that role code.
    """
    n = p.NUM_DRONES
    team = role_allocation._team_composition(risk_trail, n)
    remaining = list(range(n))
    total = 0.0
    for slot in range(n):
        want = role_allocation._ROLE_CODE[team[slot]]
        for d in remaining:
            if roles[d] == want:
                total += role_allocation._role_cost(
                    team[slot], d, dpos_2d, epos_2d, profiles)
                remaining.remove(d)
                break
        else:
            raise AssertionError(
                f'no drone left carrying role code {want} for slot {slot}; '
                f'roles={roles}, team={team}')
    return total


def _cost_of_perm(best_perm, dpos_2d, slots, n):
    return sum(np.linalg.norm(dpos_2d[:, i] - slots[:, best_perm[i]])
               for i in range(n))


# ── The tests ────────────────────────────────────────────────────────────

def run_trials(n, n_trials, rng):
    p = _Params(n)
    profiles = drone_profiles.default_profiles(n)
    role_fails, form_fails = [], []

    for trial in range(n_trials):
        # Spread drones and enemy over a patrol-route-scale arena.
        dpos_2d = rng.uniform(-80.0, 80.0, size=(2, n))
        epos_2d = rng.uniform(-80.0, 80.0, size=2)
        # Sweep risk_trail across both _team_composition branches
        # (< 0.5 -> all-attackers, 0.5-0.85 -> capped attackers + support).
        risk_trail = rng.uniform(0.0, 0.85)
        wp_idx = int(rng.integers(0, patrol_behaviour.NUM_WPS))

        # --- assign_roles ---
        roles = role_allocation.assign_roles(
            dpos_2d, epos_2d, risk_trail, profiles, p)
        got = _cost_of_roles(roles, dpos_2d, epos_2d, risk_trail, profiles, p)
        want = _bruteforce_role_cost(
            dpos_2d, epos_2d, risk_trail, profiles, p)
        if abs(got - want) > TOL:
            role_fails.append((trial, got, want))

        # --- calculate_dynamic_formation ---
        slots, best_perm = patrol_behaviour.calculate_dynamic_formation(
            dpos_2d, roles, wp_idx, p)
        got_f = _cost_of_perm(best_perm, dpos_2d, slots, n)
        want_f = _bruteforce_formation_cost(dpos_2d, slots, n)
        if abs(got_f - want_f) > TOL:
            form_fails.append((trial, got_f, want_f))

        # best_perm must be a genuine permutation, or drones silently
        # share a formation slot and collide.
        if sorted(best_perm) != list(range(n)):
            form_fails.append((trial, 'not a permutation', list(best_perm)))

    return role_fails, form_fails


def main():
    rng = np.random.default_rng(20260914)
    n_trials = 250          # SPEC §1.1(b) requires at least 200
    overall_ok = True

    for n in (4, 5):        # SPEC §1.1(b) requires N=5 and a second check at N=4
        role_fails, form_fails = run_trials(n, n_trials, rng)
        ok = not role_fails and not form_fails
        overall_ok &= ok
        status = 'PASS' if ok else 'FAIL'
        print(f'[{status}] N={n}: {n_trials} randomized trials')
        print(f'         assign_roles              : '
              f'{n_trials - len(role_fails)}/{n_trials} cost-identical')
        print(f'         calculate_dynamic_formation: '
              f'{n_trials - len(form_fails)}/{n_trials} cost-identical')
        for trial, got, want in role_fails[:5]:
            print(f'         role  trial {trial}: got {got!r} want {want!r}')
        for trial, got, want in form_fails[:5]:
            print(f'         form  trial {trial}: got {got!r} want {want!r}')

    print()
    if overall_ok:
        print('OK — Hungarian assignment reproduces brute-force optimum exactly.')
        return 0
    print('FAILED — do not run the optimizer until this passes (SPEC §6.1).')
    return 1


if __name__ == '__main__':
    sys.exit(main())
