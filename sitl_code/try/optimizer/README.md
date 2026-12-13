# Outer-Loop Optimizer — start here

Entry point for this work. **If you are a new session with no context,
read this file, then `STATUS.md`, then `WORKLOG.md`, before touching
anything.**

**To run the per-N searches:** `RUNBOOK.md` (step by step).
**How the optimizer works (for the report):** `docs/explainer/optimizer_explainer.pdf`.

## What this project is

A 5-drone PX4/ROS 2 swarm (`../code_swarm_go2.py`) patrols a waypoint
loop and neutralizes one intruder drone (`../code_enemy_go2.py`) in
Gazebo SITL. This folder holds the **outer-loop optimizer**: a harness
that treats those nodes as a black box, runs real trials with varied
behaviour parameters, scores them on geometric metrics, and searches for
better parameter sets.

## Read these in order

| File | What it is |
|---|---|
| `SPEC.md` | **The requirement**, written by the user. Cite by section (§1.1(b), §2…). Authoritative on *what* to build. |
| `STATUS.md` | **What is done, in progress, and left.** Check this first to know where work stands. |
| `WORKLOG.md` | Narrative log: every bug, its real cause, the fix, and insights. Read to understand *why* the code looks the way it does. |
| `DECISIONS.md` | Formal findings (F-n), agreed decisions, and deviations from SPEC. |
| `RESULTS.md` | Final results, and the code changes required to reproduce them. |

`SPEC.md` and `CLAUDE_CODE_OPTIMIZER_PROMPT.md` are the same document —
the user's original prompt. Cite it as `SPEC.md`.

## Two rules that override everything

1. **Never change a §2-frozen mission spec** (`v_max`, `rho_kill`, `DT`,
   enemy behaviour, patrol route, arena bounds) to make a number look
   better. If a result depends on changing one, that is a finding to
   report. `swarm_config.py` enforces this — a trial config that tries to
   set one raises.
2. **Never report a result from a Python proxy.** A proxy may pre-filter
   candidate parameters only. Anything that informs an actual parameter
   change must come from the real ROS 2 + Gazebo + PX4 stack.

And one process rule the user has asked for explicitly: **confirm before
editing existing flight code.** New files under `optimizer/` are fine;
changes to `../code_*.py` and the guidance modules need a yes first.

## How to run a trial

```bash
./run_trial.sh                      # defaults: N from config, 90 s
./run_trial.sh -d 180 -n 3          # 3 drones, 180 s
./run_trial.sh -o runs/my_trial     # choose the output directory
./run_trial.sh -k                   # leave the stack up afterwards
./run_trial.sh --skip-spawn-check   # flight-health diagnostics only (see F-14)

./run_isolated.sh 1 -d 90 -o runs/a &   # parallel: each stack in its own
./run_isolated.sh 2 -d 90 -o runs/b &   # user/net/mount/pid namespaces
```

### Campaigns (many trials, parallel, resumable)

```bash
python3 scenarios.py                                   # (re)build scenarios.yaml
python3 campaign.py run campaigns/calib_scenarios.yaml --dry-run   # list trials
python3 campaign.py run campaigns/calib_scenarios.yaml             # run them
python3 campaign.py show runs/campaigns/calib_scenarios            # results table
```

A spec names scenarios x seeds x parameter sets; each trial runs in its
own isolated stack, starts are staggered, simulator faults are retried,
flight failures are recorded (never retried), and re-running the same
spec resumes where it stopped. Per-trial verdicts: `trial_result.json`
(`trial_summary.py`); per-campaign: `manifest.jsonl`, `results.json`.

Single trials take the same knobs directly:

```bash
./run_trial.sh --enemy-spawn 41.4,41.9 --seed 3 --stop-on-kill 5
./run_trial.sh --set rho_engage=70 --set k_yaw=2.0   # any config key
```

### Metrics and cost (Phase 3)

```bash
python3 metrics.py runs/<trial>                      # every Phase 3 metric, as JSON
python3 cost.py runs/campaigns/<name>                # per-trial cost + per-config table
python3 cost.py runs/campaigns/<name>/<id>/a1        # one trial, term by term
python3 campaign.py resummarize runs/campaigns/<name>   # recompute after metrics change
python3 test_metrics.py                              # known-answer tests (metrics + cost)
python3 campaign_report.py runs/campaigns/<name> --calibration   # per-N gate/safety/§3/geometry/cost
```

Everything is offline from the trial's files: `metrics.py` (encirclement,
formation, transition, recovery, resource, spacing, yaw, mode-switch
causes) runs inside `trial_summary.py`; `cost.py` turns results into the
scalar cost and the Pareto objectives using `cost_weights.yaml`. Editing
the weights never needs a re-simulation.

Every override is validated by `swarm_config.load()` first: a typo'd or
SPEC §2-frozen key aborts before anything starts.

`run_trial.sh` **refuses to start** on a dirty machine (any px4, gz, XRCE
agent, control node, recorder or gz CLI process alive) and **refuses to
fly** if Gazebo's real spawn poses disagree with the nodes' table. Both
refusals exist because each failure mode once produced confident,
meaningless results — see WORKLOG §13, §16.

Fully headless — no Gazebo GUI, no QGroundControl. One command replaces
the ten manual terminals in `../readME.txt`. Logs, telemetry and the
resolved config land in `runs/<name>/`.

```bash
python3 analyze_telemetry.py runs/<name>/telemetry.csv   # yaw/altitude/motion
python3 bench_assignment.py                              # solver cost vs N
./probe_takeoff.sh native0 "0,0,0" --mode native         # 1-vehicle takeoff, full-rate attitude
EXTRA=5 FLY_ALL=1 ./probe_takeoff.sh all6 "-2.5,-5,0" --mode offboard   # all six at once
python3 ../test_assignment_matches_bruteforce.py         # SPEC §6.1 gate
python3 ../test_config_propagation.py                    # SPEC §6.2 gate
```

### Optimizer (Phase 4)

```bash
python3 optimize.py run --n 5 --tag smoke --max-steps 1   # smoke: one block
python3 optimize.py run --n 5                              # joint, 2 cycles x 5 blocks x 8
python3 optimize.py run --n 5 --mode isolated              # SPEC §4 comparison
python3 optimize.py show --n 5                             # incumbent vs defaults
```
Resumes from `runs/optuna/n{N}_{mode}_state.json` + `.db` after a crash.
Search space: `search_space.yaml`; evaluation set: `optimize.yaml`.

### Enemy types

`code_enemy_goX.py`: 1 oblivious, 2 original (SPEC §2, frozen), 3 flee
from nearest drone, 4 lure-and-juke. Pick with `run_trial.sh --enemy X`
or `enemy: X` in a campaign spec; manually, `python3 code_enemy_goX.py`.

## Folder layout

```
optimizer/
  SPEC.md  STATUS.md  WORKLOG.md  DECISIONS.md  RESULTS.md
  run_trial.sh           one headless trial, start to clean teardown
  record_trial.py        passive recorder -> telemetry.csv + setpoints.csv (commands sent)
  analyze_telemetry.py   yaw rate / altitude / motion quick-look
  bench_assignment.py    solver timing evidence for SPEC §1.1(b)
  run_isolated.sh        one trial inside its own Linux namespaces (parallel runs)
  campaign.py            trial queue over K isolated stacks: stagger, retry, resume
  campaigns/             campaign spec files (YAML)
  scenarios.py/.yaml     scripted-engagement library: enemy spawn by range/bearing
  make_config.py         base config + overrides -> validated trial YAML
  trial_summary.py       run dir -> trial_result.json (status, events, kill check, metrics)
  metrics.py             Phase 3 metrics, offline from ground truth + logs + setpoints
  cost.py                scalar cost + Pareto objectives; per-config aggregation
  cost_weights.yaml      cost weights and scales (PROVISIONAL until Phase 6)
  test_metrics.py        known-answer tests for metrics.py and cost.py
  campaign_report.py     campaign -> per-N report (§6.3 gate, safety, §3, cost, calibration)
  verify_spawn.py        launch gate: Gazebo ground truth vs the nodes' spawn table
  takeoff_probe.py       one-vehicle takeoff probe, attitude at full rate
  probe_takeoff.sh       clean-stack wrapper for the probe (EXTRA=, FLY_ALL=)
  check_msg_compat.py    px4_msgs vs PX4 field-level compatibility audit
  stacks/                per-stack private PX4 rootfs (fresh each isolated run)
  runs/                  raw per-trial output (logs, telemetry, topic list)
  results/               final numbers, tables, summary data
  plots/                 graphs and figures, with an inference note each
  patches/               diffs of code changes, ready to commit
```

## Hard-won lessons (the short version)

Three separate bugs today produced trials that *completed successfully
with healthy-looking logs and entirely meaningless data*. The pattern:
**a component doing nothing looks identical to a component working
quietly.**

- The swarm subscribed to a topic PX4 doesn't publish → flew blind on
  frozen positions, still armed, still published setpoints.
- Gazebo started without PX4's plugin path → no sensors, so topics
  existed but nothing was ever written to them. `ros2 topic list` shows a
  topic whether or not data flows; it proves nothing.
- Vehicles were denied arming → sat on the ground for a full 150 s trial
  while every metric read clean.

So: **assert on positive evidence of liveness, never on absence of
errors.** `run_trial.sh` now checks for a real telemetry sample, reports
stale-position counts, and reports per-vehicle arming — all because of
the above.

## The physics that drives the whole study

Swarm `v_max` == enemy `v_max` == 10 m/s, both frozen. **A tail chase can
never close.** Neutralization is only possible because the enemy doesn't
react until 15 m and wanders at 3 m/s until then, and because it flees
away from the swarm *centroid* — so a genuine encirclement drives its own
escape vector to zero.

Consequence: the objective must reward **geometry established before
crossing the 15 m line**. Optimizing against closing distance or kill
count measures the wrong thing entirely.
