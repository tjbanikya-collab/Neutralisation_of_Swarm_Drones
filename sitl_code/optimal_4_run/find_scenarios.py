#!/usr/bin/env python3
"""
List every trial the optimizer flew with EXACTLY this folder's parameter
values (optimal_params.yaml), with what happened in it -- this is how the
recording scenarios in scenarios.yaml were picked.

    python3 find_scenarios.py                    # all matching trials
    python3 find_scenarios.py --enemy 2          # only enemy_2
    python3 find_scenarios.py --timeline         # + engage/return/kill times

A "scenario" = enemy type + enemy spawn (bearing on the 110 m ring) + enemy
seed. Trials with the same scenario flown more than once show how
repeatable it is (the sim is not fully deterministic: DDS/scheduler timing
still varies). Pick one whose outcome repeats, add it to scenarios.yaml.

Columns: kill = time of neutralization [s after the nodes start] (- = none
within the 90 s trial; trials ended 5 s after a kill), eng = engagements,
ret = returns to patrol (disengagements), minsep = closest drone pair [m].
"""
import argparse
import glob
import json
import os
import re
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_RUNS = os.path.join(HERE, '..', 'try', 'optimizer', 'runs', 'campaigns')


def timeline(log):
    out, t0 = [], None
    for line in open(log, errors='replace'):
        m = re.search(r'\[(\d+\.\d+)\]', line)
        if not m:
            continue
        t = float(m.group(1))
        t0 = t0 or t
        if 'Engaging enemy' in line:
            out.append(f'engage {t - t0:.0f}')
        elif 'Disengaged' in line:
            c = re.search(r'cause=(\w+)', line)
            out.append(f'return {t - t0:.0f}' + (f' ({c.group(1)})' if c else ''))
        elif 'NEUTRALIZED' in line:
            out.append(f'KILL {t - t0:.0f}')
    return ', '.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--runs', default=DEFAULT_RUNS, help='optimizer runs/campaigns folder')
    ap.add_argument('--enemy', type=int)
    ap.add_argument('--timeline', action='store_true')
    a = ap.parse_args()
    opt = yaml.safe_load(open(os.path.join(HERE, 'optimal_params.yaml')))
    n = opt['num_drones']
    tuned = yaml.safe_load(open(os.path.join(HERE, 'tuned_values.yaml')))
    if not os.path.isdir(a.runs):
        sys.exit(f'no optimizer runs at {a.runs} (use --runs)')
    rows = []
    for tr in glob.glob(os.path.join(a.runs, '**', 'trial_result.json'), recursive=True):
        d = os.path.dirname(tr)
        try:
            spec = json.load(open(os.path.join(d, 'trial_spec.json')))
            res = json.load(open(tr))
        except (OSError, ValueError):
            continue
        p = spec.get('params', {})
        if spec.get('n') != n or set(p) != set(tuned) or \
                any(abs(float(p[k]) - float(tuned[k])) > 1e-9 for k in tuned):
            continue
        if a.enemy and spec.get('enemy') != a.enemy:
            continue
        ev = res.get('events', {})
        rows.append((spec.get('enemy'), spec.get('scenario'), spec.get('seed'), res.get('status'),
                     ev.get('kill'), ev.get('engagements'), ev.get('disengagements'),
                     (res.get('min_separation') or {}).get('m'), spec.get('enemy_spawn'),
                     os.path.relpath(d, a.runs),
                     timeline(os.path.join(d, 'swarm_node.log')) if a.timeline else ''))
    rows.sort(key=lambda r: (r[0], r[1], r[2]))
    print(f'N={n}: {len(rows)} trials flown with exactly these values\n')
    print(f'{"enemy":5} {"scenario":13} {"seed":4} {"status":11} {"kill":>5} {"eng":>3} {"ret":>3} {"minsep":>6}  spawn')
    for r in rows:
        kill = f'{r[4]:.0f}' if r[4] else '-'
        print(f'go{r[0]:<3} {r[1]:13} {r[2]:<4} {r[3]:11} {kill:>5} {r[5]:>3} {r[6]:>3} {r[7]:>6}  {r[8]}')
        if a.timeline:
            print(f'      {r[10]}\n      [{r[9]}]')


if __name__ == '__main__':
    main()
