"""
SPEC.md §1.1(b) evidence: per-call cost of the two assignment solvers
across the N range we intend to sweep, brute force vs Hungarian.

Both solvers are called once per control tick (assign_roles only while
engaging, calculate_dynamic_formation always), so the combined figure is
what has to fit inside the 10 Hz control loop's 100 ms budget alongside
everything else. SPEC treats >50% of that budget as a limit to report.

Run:  python3 optimizer/bench_assignment.py
"""

import itertools
import math
import sys
import timeit

import numpy as np

sys.path.insert(0, '..')
sys.path.insert(0, '.')

import patrol_behaviour            # noqa: E402
import role_allocation             # noqa: E402
import drone_profiles              # noqa: E402

BUDGET_MS = 100.0                  # DT = 0.1 s, §2-frozen
N_RANGE = (3, 4, 5, 6, 8, 10)


class _Params:
    def __init__(self, n):
        self.NUM_DRONES = n
        self.formation_d = 5.0


def _bruteforce_roles(dpos_2d, epos_2d, risk_trail, profiles, p):
    n = p.NUM_DRONES
    team = role_allocation._team_composition(risk_trail, n)
    best = float('inf')
    for perm in itertools.permutations(range(n)):
        c = sum(role_allocation._role_cost(
            team[s], perm[s], dpos_2d, epos_2d, profiles) for s in range(n))
        best = min(best, c)
    return best


def _bruteforce_formation(dpos_2d, slots, n):
    best = float('inf')
    for perm in itertools.permutations(range(n)):
        c = sum(np.linalg.norm(dpos_2d[:, i] - slots[:, perm[i]])
                for i in range(n))
        best = min(best, c)
    return best


def bench(n, repeats):
    rng = np.random.default_rng(1234)
    p = _Params(n)
    profiles = drone_profiles.default_profiles(n)
    dpos_2d = rng.uniform(-80.0, 80.0, size=(2, n))
    epos_2d = rng.uniform(-80.0, 80.0, size=2)
    risk_trail = 0.3
    roles = role_allocation.assign_roles(
        dpos_2d, epos_2d, risk_trail, profiles, p)
    slots, _ = patrol_behaviour.calculate_dynamic_formation(
        dpos_2d, roles, 0, p)

    def t(fn):
        return timeit.timeit(fn, number=repeats) / repeats * 1e3   # ms

    return {
        'hung_roles': t(lambda: role_allocation.assign_roles(
            dpos_2d, epos_2d, risk_trail, profiles, p)),
        'hung_form':  t(lambda: patrol_behaviour.calculate_dynamic_formation(
            dpos_2d, roles, 0, p)),
        'bf_roles':   t(lambda: _bruteforce_roles(
            dpos_2d, epos_2d, risk_trail, profiles, p)),
        'bf_form':    t(lambda: _bruteforce_formation(dpos_2d, slots, n)),
    }


def main():
    print(f'Per-call solver cost (ms). Control-loop budget {BUDGET_MS:.0f} ms/tick.\n')
    print(f'{"N":>3} {"perms":>9} | {"brute total":>12} {"% budget":>9} | '
          f'{"hungarian":>10} {"% budget":>9} | {"speedup":>8}')
    print('-' * 78)

    for n in N_RANGE:
        repeats = 200 if n <= 6 else (20 if n == 8 else 3)
        r = bench(n, repeats)
        bf = r['bf_roles'] + r['bf_form']
        hg = r['hung_roles'] + r['hung_form']
        perms = math.factorial(n)
        flag = '  <-- OVER 50% BUDGET' if bf > 0.5 * BUDGET_MS else ''
        print(f'{n:>3} {perms:>9,} | {bf:>12.3f} {bf / BUDGET_MS * 100:>8.1f}% | '
              f'{hg:>10.3f} {hg / BUDGET_MS * 100:>8.2f}% | {bf / hg:>7.1f}x'
              f'{flag}')


if __name__ == '__main__':
    main()
