"""
Campaign runner: a queue of real-stack trials over K isolated stacks.

Added 2026-09-21. This is what the optimizer (Phase 4) will call: hand it
a batch of trials -- each a scenario, a seed, a swarm size and a
parameter vector theta -- and it runs them on K parallel, namespace-
isolated stacks (run_isolated.sh) and returns one verdict per trial.

What it guarantees, and why each matters over a multi-day campaign:

  * Every config is VALIDATED before anything starts (make_config.py ->
    swarm_config.load): a typo'd or SPEC §2-frozen key fails the whole
    campaign in the first second, not trial 400.
  * Starts are STAGGERED (default 20 s): simultaneous node start-ups
    caused the only loop stall seen in parallel runs (WORKLOG §17).
  * Outcomes are CLASSIFIED (trial_summary.py). OK and FLIGHT_FAIL are
    real results and are never retried -- retrying a flight failure
    until it passes would hide exactly what the optimizer must see.
    INVALID_SIM / INCOMPLETE / TIMEOUT are the simulator's fault and are
    retried up to --retries times.
  * RESUMABLE: every attempt is appended to manifest.jsonl as it ends;
    re-running the same spec skips trials already final. A crash or a
    reboot costs at most the trials in flight.
  * Hung trials are killed by TIMEOUT: signalling the one `unshare`
    process takes the whole namespace down (--kill-child).
  * Ctrl-C stops every running stack cleanly; interrupted trials are
    not final and rerun on resume.

Usage:
    python3 optimizer/campaign.py run  <spec.yaml> [--stacks K] [--dry-run]
    python3 optimizer/campaign.py show <campaign-dir>

Spec (YAML):
    name: calib_scenarios          # -> runs/campaigns/<name>/
    stacks: 4
    stagger_s: 20
    retries: 2
    vehicle_budget: 24             # max vehicles in flight across all stacks
    defaults: {n: 5, duration: 90, stop_on_kill: 5, params: {}}
    matrix:                        # cartesian product (all keys optional)
      scenario: [default, ring60_*]    # names or fnmatch patterns
      seed: [1, 2]
      enemy: [2, 3]                    # enemy type -> code_enemy_go<X>.py (default 2)
      params: [{}, {rho_engage: 70}]   # theta candidates
    trials:                        # and/or explicit entries
      - {id: my_trial, scenario: default, seed: 3, params: {k_yaw: 2.0}}

Python:
    from campaign import run_campaign
    results = run_campaign(trials, name='opt_gen_07', stacks=4)
"""

import argparse
import fnmatch
import hashlib
import itertools
import json
import os
import signal
import subprocess
import sys
import time
from collections import deque

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from make_config import write_config  # noqa: E402
from scenarios import load_scenarios  # noqa: E402
from trial_summary import summarize  # noqa: E402

CAMPAIGN_ROOT = os.path.join(HERE, 'runs', 'campaigns')
FINAL = {'OK', 'FLIGHT_FAIL'}
RETRYABLE = {'INVALID_SIM', 'INCOMPLETE', 'TIMEOUT'}
CORES_PER_STACK = 5          # measured, WORKLOG §16
# Concurrency is limited by VEHICLES in flight, not stacks: each vehicle
# is a PX4 process plus physics. 4 stacks x 6 vehicles (N=5) ran clean;
# 5 x 6 = 30 starved occasionally; 3-4 stacks of N=8 (9 vehicles each)
# sagged gz RTF to 0.37-0.94 and burned retries (f17_vsef, 2026-09-21).
VEHICLE_BUDGET = 24
BRINGUP_TEARDOWN_S = 300     # generous: bring-up ~40 s + teardown ~15 s + load


def _theta_label(params):
    if not params:
        return 'base'
    blob = json.dumps(params, sort_keys=True).encode()
    return 'th' + hashlib.sha1(blob).hexdigest()[:8]


def expand_spec(spec):
    """Spec dict -> list of fully specified trial dicts (validated later)."""
    d = spec.get('defaults', {})
    lib = load_scenarios()
    trials = []

    def resolve(names):
        out = []
        for pat in names:
            hits = [k for k in lib if fnmatch.fnmatch(k, pat)]
            if not hits:
                raise ValueError(f'scenario {pat!r} matches nothing in scenarios.yaml')
            out += [h for h in hits if h not in out]
        return out

    m = spec.get('matrix')
    if m:
        scen = resolve(m.get('scenario', ['default']))
        seeds = m.get('seed', [d.get('seed', 1)])
        thetas = m.get('params', [d.get('params', {})])
        enemies = m.get('enemy', [d.get('enemy', 2)])
        for s, sd, en, th in itertools.product(scen, seeds, enemies, thetas):
            trials.append({'scenario': s, 'seed': sd, 'enemy': en, 'params': th})
    for t in spec.get('trials', []):
        trials.append(dict(t))

    out = []
    for t in trials:
        full = {
            'n': t.get('n', d.get('n', 5)),
            'duration': t.get('duration', d.get('duration', 90)),
            'stop_on_kill': t.get('stop_on_kill', d.get('stop_on_kill')),
            'scenario': t.get('scenario', d.get('scenario', 'default')),
            'seed': t.get('seed', d.get('seed', 1)),
            'enemy': int(t.get('enemy', d.get('enemy', 2))),
            'params': {**d.get('params', {}), **t.get('params', {})},
        }
        if full['scenario'] not in lib:
            raise ValueError(f'unknown scenario {full["scenario"]!r}')
        full['enemy_spawn'] = lib[full['scenario']]['enemy_spawn']
        full['id'] = t.get('id') or (
            f'n{full["n"]}_{full["scenario"]}_s{full["seed"]}'
            + (f'_e{full["enemy"]}' if full['enemy'] != 2 else '')
            + f'_{_theta_label(full["params"])}')
        out.append(full)
    ids = [t['id'] for t in out]
    dup = {i for i in ids if ids.count(i) > 1}
    if dup:
        raise ValueError(f'duplicate trial ids: {sorted(dup)}')
    return out


def _compact(res):
    ev = res.get('events', {})
    return {
        'status': res.get('status'), 'reasons': res.get('reasons', []),
        'warnings': res.get('warnings', []),
        'kill_s': ev.get('kill'), 'first_engage_s': ev.get('first_engage'),
        'engage_to_kill_s': ev.get('engage_to_kill_s'),
        'engagements': ev.get('engagements'), 'disengagements': ev.get('disengagements'),
        'engage_geometry': res.get('engage_geometry'), 'kill_check': res.get('kill_check'),
        'loop_ms': res.get('loop_ms'), 'rtf_min': res.get('rtf_min'),
        'min_separation': res.get('min_separation'),
        'contacts': res.get('contacts'),
        'avoidance': res.get('avoidance'),
        'role_churn': res.get('role_churn'),
        'guard_hits': res.get('guard_hits'),
        # Phase 3 headline (2026-09-22); the full block is in trial_result.json
        # and cost.py scores it.
        'phase3': _phase3_headline(res.get('metrics')),
    }


def _phase3_headline(m):
    if not m or 'error' in m:
        return None
    enc, md = m.get('encirclement') or {}, m.get('modes') or {}
    cr = enc.get('crossing') or {}
    rc = m.get('recovery') or {}
    return {'centroid_offset': (enc.get('centroid_offset') or {}).get('mean'),
            'enclosed_frac': enc.get('enclosed_frac'),
            'crossing_offset': cr.get('centroid_offset'),
            'flaps': md.get('flaps'), 'fast_reengagements': md.get('fast_reengagements'),
            'exit_causes': md.get('exit_causes'),
            'abort_time_lost_s': (rc.get('abort_time_lost_s') or {}).get('mean'),
            'form_err_m': ((m.get('formation') or {}).get('form_err_m') or {}).get('mean')}


class Campaign:
    def __init__(self, name, trials, stacks=4, stagger_s=20, retries=2, root=CAMPAIGN_ROOT,
                 vehicle_budget=VEHICLE_BUDGET):
        self.name, self.trials = name, trials
        self.stacks, self.stagger_s, self.retries = stacks, stagger_s, retries
        self.vehicle_budget = vehicle_budget
        self.dir = os.path.join(root, name)
        self.manifest = os.path.join(self.dir, 'manifest.jsonl')
        self.running = {}          # slot -> dict(proc, trial, attempt, t0, deadline, dir)
        self.stop = False
        self.interrupted = {}      # trial id -> INTERRUPTED attempts before this run

    # ── bookkeeping ────────────────────────────────────────────────────────
    def _history(self):
        hist = {}
        if os.path.exists(self.manifest):
            with open(self.manifest) as fh:
                for line in fh:
                    rec = json.loads(line)
                    hist.setdefault(rec['id'], []).append(rec)
        return hist

    def _append(self, rec):
        with open(self.manifest, 'a') as fh:
            fh.write(json.dumps(rec) + '\n')

    def _log(self, msg):
        line = f'[{time.strftime("%H:%M:%S")}] {msg}'
        print(line, flush=True)
        with open(os.path.join(self.dir, 'campaign.log'), 'a') as fh:
            fh.write(line + '\n')

    # ── one trial ──────────────────────────────────────────────────────────
    def _prepare(self, t, attempt):
        tdir = os.path.join(self.dir, t['id'], f'a{attempt}')
        os.makedirs(tdir, exist_ok=True)
        cfg = os.path.join(tdir, 'swarm_config.yaml')
        write_config(cfg, {'num_drones': t['n'], 'enemy_spawn': t['enemy_spawn'], **t['params']})
        return tdir, cfg

    def _launch(self, slot, t, attempt):
        tdir, cfg = self._prepare(t, attempt)
        cmd = [os.path.join(HERE, 'run_isolated.sh'), str(slot), '-c', cfg, '-o', tdir,
               '-d', str(t['duration']), '--seed', str(t['seed']),
               '--enemy', str(t.get('enemy', 2))]
        if t.get('stop_on_kill') is not None:
            cmd += ['--stop-on-kill', str(t['stop_on_kill'])]
        with open(os.path.join(tdir, 'trial_spec.json'), 'w') as fh:
            json.dump({**t, 'attempt': attempt, 'slot': slot, 'cmd': cmd}, fh, indent=2)
        log = open(os.path.join(tdir, 'console.log'), 'w')
        # Own session: a terminal Ctrl-C reaches the runner, which then
        # stops each stack deliberately instead of racing the signal.
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
        now = time.time()
        self.running[slot] = {'proc': proc, 'trial': t, 'attempt': attempt, 't0': now,
                              'deadline': now + t['duration'] + BRINGUP_TEARDOWN_S,
                              'dir': tdir, 'log': log}
        self._log(f'start  slot {slot}  {t["id"]}  (attempt {attempt})')

    def _kill(self, r):
        """SIGKILL the unshare process; --kill-child then takes the namespace down.

        Not SIGTERM: in --fork mode unshare deliberately BLOCKS SIGINT and
        SIGTERM in the parent while it waits for its child, so a polite
        signal is silently ignored. SIGKILL on unshare fires the child's
        PR_SET_PDEATHSIG (SIGKILL) -> PID 1 of the namespace dies -> the
        kernel kills every process inside. No graceful teardown is needed:
        nothing of the stack lives outside its namespaces.
        """
        r['proc'].kill()
        r['proc'].wait()

    def _finish(self, slot, status_override=None):
        r = self.running.pop(slot)
        r['log'].close()
        t, attempt = r['trial'], r['attempt']
        rc = r['proc'].returncode
        res = summarize(r['dir'])
        with open(os.path.join(r['dir'], 'trial_result.json'), 'w') as fh:
            json.dump(res, fh, indent=2)
        status = status_override or res['status']
        if status_override:
            res['reasons'] = [status_override.lower()] + res.get('reasons', [])
        # CHANGE 2026-09-28 (approved by user): an INTERRUPTED attempt (Ctrl-C /
        # stop) is not a simulator fault, so it no longer uses up the retry
        # budget. Attempt numbers still count every attempt (unique a<k> dirs).
        used = attempt - self.interrupted.get(t['id'], 0)
        retry = status in RETRYABLE and used <= self.retries and not self.stop
        final = status in FINAL or (status in RETRYABLE and not retry and not self.stop)
        rec = {'id': t['id'], 'attempt': attempt, 'slot': slot, 'exit_code': rc,
               'status': status if status != 'INTERRUPTED' else 'INTERRUPTED',
               'final': final, 'wall_s': round(time.time() - r['t0'], 1),
               'dir': r['dir'], 'trial': t, 'summary': _compact({**res, 'status': status})}
        self._append(rec)
        tail = ''
        if res.get('events', {}).get('kill') is not None:
            kc = res.get('kill_check') or {}
            tail = f'  kill {res["events"]["kill"]}s @ {kc.get("dist_2d")} m'
        self._log(f'end    slot {slot}  {t["id"]}  {status}{" -> retry" if retry else ""}'
                  f'  ({rec["wall_s"]} s){tail}'
                  + (f'  [{"; ".join(res.get("reasons", [])[:2])}]' if status != 'OK' else ''))
        return t, attempt, retry

    # ── scheduler ──────────────────────────────────────────────────────────
    def run(self):
        os.makedirs(self.dir, exist_ok=True)
        # Fail fast: validate every trial's config before the first launch.
        for t in self.trials:
            write_config(os.path.join(self.dir, '.validate.yaml'),
                         {'num_drones': t['n'], 'enemy_spawn': t['enemy_spawn'], **t['params']})
        os.remove(os.path.join(self.dir, '.validate.yaml'))

        hist = self._history()
        pending = deque()
        for t in self.trials:
            recs = hist.get(t['id'], [])
            if any(r['final'] for r in recs):
                continue
            pending.append((t, len(recs) + 1))
            self.interrupted[t['id']] = sum(r.get('status') == 'INTERRUPTED' for r in recs)
        done_before = len(self.trials) - len(pending)
        cores = os.cpu_count() or 1
        if self.stacks * CORES_PER_STACK > cores:
            self._log(f'WARNING: {self.stacks} stacks x ~{CORES_PER_STACK} cores > {cores} '
                      f'hardware threads -- expect IMU starvation (INVALID_SIM)')
        self._log(f'campaign {self.name}: {len(self.trials)} trials, {done_before} already final, '
                  f'{len(pending)} to run on {self.stacks} stacks (stagger {self.stagger_s} s, '
                  f'vehicle budget {self.vehicle_budget})')

        def on_signal(signum, _frame):
            self.stop = True
            self._log(f'signal {signum}: stopping all stacks')
        old = {s: signal.signal(s, on_signal) for s in (signal.SIGINT, signal.SIGTERM)}

        last_start = 0.0
        try:
            while (pending and not self.stop) or self.running:
                if self.stop:
                    for slot in list(self.running):
                        self._kill(self.running[slot])
                        self._finish(slot, 'INTERRUPTED')
                    break
                for slot in list(self.running):
                    r = self.running[slot]
                    if r['proc'].poll() is None and time.time() > r['deadline']:
                        self._log(f'timeout slot {slot} {r["trial"]["id"]} -- killing its namespace')
                        self._kill(r)
                        t, a, retry = self._finish(slot, 'TIMEOUT')
                        if retry:
                            pending.append((t, a + 1))
                    elif r['proc'].poll() is not None:
                        t, a, retry = self._finish(slot)
                        if retry:
                            pending.append((t, a + 1))
                free = [s for s in range(1, self.stacks + 1) if s not in self.running]
                in_flight = sum(r['trial']['n'] + 1 for r in self.running.values())
                fits = bool(pending) and (not self.running or
                                          in_flight + pending[0][0]['n'] + 1 <= self.vehicle_budget)
                if free and pending and fits and time.time() - last_start >= self.stagger_s:
                    t, a = pending.popleft()
                    self._launch(free[0], t, a)
                    last_start = time.time()
                time.sleep(1)
        finally:
            for s, h in old.items():
                signal.signal(s, h)
        return self.results()

    def results(self):
        """Latest record per trial id, in trial order."""
        hist = self._history()
        out = []
        for t in self.trials:
            recs = hist.get(t['id'])
            if recs:
                out.append(recs[-1])
        with open(os.path.join(self.dir, 'results.json'), 'w') as fh:
            json.dump(out, fh, indent=2)
        return out


def run_campaign(trials, name, stacks=4, stagger_s=20, retries=2):
    """Python API for the optimizer. `trials` as produced by expand_spec()."""
    return Campaign(name, trials, stacks, stagger_s, retries).run()


def show(cdir):
    path = os.path.join(cdir, 'results.json')
    if not os.path.exists(path):
        # campaign still running or interrupted: rebuild from the manifest
        latest = {}
        with open(os.path.join(cdir, 'manifest.jsonl')) as fh:
            for line in fh:
                rec = json.loads(line)
                latest[rec['id']] = rec
        recs = list(latest.values())
    else:
        with open(path) as fh:
            recs = json.load(fh)
    print(f'{"trial":40s} {"status":12s} {"try":>3s} {"engage":>7s} {"kill":>6s} '
          f'{"kill d":>6s} {"rng":>5s} {"brg":>5s} {"aspect":>6s} {"min sep":>7s} {"wall":>6s}')
    for r in recs:
        s = r['summary']
        g = s.get('engage_geometry') or {}
        kc = s.get('kill_check') or {}
        ms = (s.get('min_separation') or {}).get('m')

        def f(v, fmt):
            return format(v, fmt) if isinstance(v, (int, float)) else '-'
        print(f'{r["id"]:40s} {r["status"]:12s} {r["attempt"]:>3d} '
              f'{f(s.get("first_engage_s"), ">7.1f")} {f(s.get("kill_s"), ">6.1f")} '
              f'{f(kc.get("dist_2d"), ">6.2f")} {f(g.get("range_m"), ">5.0f")} '
              f'{f(g.get("bearing_from_swarm_deg"), ">5.0f")} {f(g.get("aspect_deg"), ">6.0f")} '
              f'{f(ms, ">7.2f")} {f(r.get("wall_s"), ">6.0f")}')


def resummarize(cdir):
    """Re-run trial_summary on every trial's latest attempt; record changes.

    For when the SUMMARIZER improves after a campaign ran (e.g. a new
    benign shutdown pattern). The manifest stays append-only: a changed
    verdict is a NEW record with `reclassified_from`, never an edit.
    """
    man = os.path.join(cdir, 'manifest.jsonl')
    latest = {}
    with open(man) as fh:
        for line in fh:
            rec = json.loads(line)
            latest[rec['id']] = rec
    changed = 0
    for tid, rec in latest.items():
        if rec['status'] in ('INTERRUPTED', 'TIMEOUT'):
            continue
        res = summarize(rec['dir'])
        with open(os.path.join(rec['dir'], 'trial_result.json'), 'w') as fh:
            json.dump(res, fh, indent=2)
        if res['status'] != rec['status']:
            new = {**rec, 'status': res['status'], 'final': res['status'] in FINAL or rec['final'],
                   'reclassified_from': rec['status'],
                   'reclassified_at': time.strftime('%Y-%m-%d %H:%M:%S'),
                   'summary': _compact(res)}
            with open(man, 'a') as fh:
                fh.write(json.dumps(new) + '\n')
            print(f'{tid}: {rec["status"]} -> {res["status"]}')
            changed += 1
        elif _compact(res) != rec.get('summary'):
            # Same verdict, new/updated metrics (e.g. a metric added to
            # trial_summary after the campaign ran): still append-only.
            new = {**rec, 'summary': _compact(res),
                   'resummarized_at': time.strftime('%Y-%m-%d %H:%M:%S')}
            with open(man, 'a') as fh:
                fh.write(json.dumps(new) + '\n')
    print(f'{changed} verdict(s) changed')
    rp = os.path.join(cdir, 'results.json')
    if os.path.exists(rp):
        os.remove(rp)       # show() rebuilds from the manifest


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('run')
    r.add_argument('spec')
    r.add_argument('--stacks', type=int)
    r.add_argument('--dry-run', action='store_true')
    s = sub.add_parser('show')
    s.add_argument('dir')
    rs = sub.add_parser('resummarize')
    rs.add_argument('dir')
    a = ap.parse_args()

    if a.cmd == 'show':
        show(a.dir)
        return 0
    if a.cmd == 'resummarize':
        resummarize(a.dir)
        show(a.dir)
        return 0
    with open(a.spec) as fh:
        spec = yaml.safe_load(fh)
    trials = expand_spec(spec)
    stacks = a.stacks or spec.get('stacks', 4)
    if a.dry_run:
        for t in trials:
            print(f'{t["id"]:40s} spawn={t["enemy_spawn"]} seed={t["seed"]} '
                  f'n={t["n"]} params={t["params"]}')
        print(f'{len(trials)} trials, {stacks} stacks')
        return 0
    c = Campaign(spec['name'], trials, stacks, spec.get('stagger_s', 20), spec.get('retries', 2),
                 vehicle_budget=spec.get('vehicle_budget', VEHICLE_BUDGET))
    c.run()
    show(c.dir)
    return 0


if __name__ == '__main__':
    sys.exit(main())
