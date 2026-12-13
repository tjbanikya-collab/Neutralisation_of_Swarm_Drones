# Status — what is done, what is left

Last updated: **2026-10-01** (results + report ~2026-10-04)

Read `README.md` first if you have no context. Final results: `RESULTS.md`
§3 and `docs/report/results_report.pdf`.

---

## Overall: COMPLETE — searches, held-out validation, analysis, report

All Phase 4 searches (N = 3, 4, 5, 6, 8 joint + N = 5 isolated, ~4,300
real flights) and the held-out validation (192 flights) are done; analysis
in `results/phase4/` (`analyze_phase4.py`); final report
`docs/report/results_report.pdf`. Headline: the tuned sets did not beat the
reworked defaults on held-out data; N = 4 ≈ N = 5 best; collisions rise
with N. F-21 (patrol-start slot bug) found and fixed after all runs
(patch 0010), checked by re-flying (f21_check, f21_check2).

```
Phase 1  prerequisites (SPEC §1.1)          ████████████████████  DONE
Flight-code fixes (F-2 … F-21)              ████████████████████  DONE (F-18 handled as sim fault)
Phase 2  trial harness                      ████████████████████  DONE
Phase 3  metrics + cost function            ████████████████████  DONE
Phase 4  optimizer + searches               ████████████████████  DONE (WORKLOG §28–§37)
Phase 5  Tier-1 proxy (pre-filter)          ░░░░░░░░░░░░░░░░░░░░  not built (not needed; proxy never evidence)
Phase 6  validation gates + held-out        ████████████████████  DONE (validation_v1, validation_opt)
Phase 7  deliverables                       ████████████████████  DONE (RESULTS §3, report PDF)
```

**Where the collision work (F-17) sits:** it is not harness work. The
*measurement* side — contact episodes, separation, avoidance burden, role
churn, ground truth — is Phase 3 metrics, built early because it was
needed to see the problem. The *fix* side is a flight-code prerequisite,
like F-2 … F-16: the campaign cannot optimize a swarm that collides with
itself. Its validation runs are part of Phase 6 (§6.3 dry runs).

**Phase 3 (2026-09-22):** all SPEC §5 metrics built (`metrics.py`), the
scalar cost + Pareto objectives (`cost.py`, `cost_weights.yaml`), and
known-answer tests (`test_metrics.py`), verified on 20 sandbox trials and
2 live check trials. **What remains is calibration, not construction:**
the weights/scales are provisional until the Phase 6 validation campaign
gives real spreads to set them from. The metrics also found **F-19**
(camera cueing pointed away from the target) — fixed and verified the
same day: on target 0 % → 92 %.

**Phase 2 left:** only optional items — the `/swarm/diagnostics` topic
(needs a yes; every metric so far has been derived from existing logs,
so it is a convenience, not a blocker) and `PX4_SIM_SPEED_FACTOR`
(deprioritised). Plus `readME.txt`'s poses (the user's document).

---

## DONE

### Phase 1 — prerequisites (SPEC §1.1) — complete
- [x] **§1.1(b)** Brute-force `itertools.permutations` → Hungarian
  (`linear_sum_assignment`) in `role_allocation.assign_roles` and
  `patrol_behaviour.calculate_dynamic_formation`.
- [x] Equivalence proven: `test_assignment_matches_bruteforce.py`,
  250 randomized trials each at N=4 and N=5, all cost-identical.
- [x] Solver cost measured across N (`bench_assignment.py`). At N=8 the
  old code needed **11× the entire 100 ms tick budget**; Hungarian is
  flat at 0.06–0.25 ms.
- [x] **§1.1(a)** `NUM_DRONES` is now a single source of truth
  (`swarm_config.py`), read by both nodes and the launcher.
- [x] Spawn positions generated for arbitrary N; enemy is always index N.
- [x] Propagation verified across N ∈ {3,4,5,6,8}
  (`test_config_propagation.py`).
- [x] Per-tick wall-clock instrumentation with overrun logging.

### Flight-code bugs found and fixed (all verified except where noted)
- [x] **F-2** swarm subscribed to unversioned `vehicle_local_position`;
  PX4 v1.17 publishes `_v1` only. Swarm was flying blind.
- [x] **F-3** `OffboardControlMode.position=False` while giving z as a
  *position* → no altitude command at all. Superseded by F-9 (pure
  velocity control). **Verified 2026-09-21: all vehicles hold 10.2 m.**
- [x] **F-4** NaN/invalid PX4 samples ingested unguarded → poisoned the
  assignment cost matrix. Now gated on `xy_valid`/`v_xy_valid` + finite.
- [x] **F-5** arm command fired once; a lost race left a drone grounded
  for an entire trial. Now retried against real `VehicleStatus`.

### Phase 2 — harness — working parts
- [x] `run_trial.sh`: one command, fully headless, XRCE agent → PX4 +
  Gazebo → nodes → timed run → clean teardown.
- [x] Deterministic teardown by process group (`set -m`), with stray
  detection.
- [x] Liveness gate: aborts if a topic exists but yields no sample.
- [x] Per-trial summary: timing, overruns, stale-position, arming,
  engagements, errors.
- [x] `record_trial.py` — passive telemetry recorder → `telemetry.csv`.
- [x] `analyze_telemetry.py` — yaw rate, altitude, motion, aliasing check.
- [x] `NAV_DLL_ACT=0` per vehicle so headless (no QGC) can arm.
- [x] Stray guard covers px4, gz, XRCE agent, both nodes, recorder, probe,
  gz CLI — before AND after each trial (F-15).
- [x] Teardown kills whole process groups; gz no longer survives (F-15).
- [x] Single-threaded BLAS for Python nodes — removes a 24-core startup
  spike (F-16).
- [x] Per-trial CPU sampling (`cpu.log`).
- [x] **Spawn gate** (`verify_spawn.py`): Gazebo ground truth vs the
  nodes' spawn table, before any node starts.
- [x] `takeoff_probe.py` + `probe_takeoff.sh`: single/multi-vehicle
  takeoff diagnostics with full-rate attitude.
- [x] **Isolated stacks** (`run_isolated.sh`): each trial in its own
  user/net/mount/pid namespaces — the basis for parallel trials.

---

## F-17 collision fix APPLIED (2026-09-21) — validation runs pending

`patches/0004-F17-collision-fixes.patch`: N-dependent ring + ring spawn
(the user's request), virtual-structure patrol, engagement stickiness +
spread supports, closing-speed guard. Sandbox evidence: trials with a
mid-air contact at N = 3..8 **14/20 → 4/18**, attitude failures **9 → 0**,
patrol contacts gone. Open: residual engagement contacts; whether the
guard costs kills (5/18 vs 8/20, within noise). Trials deferred by the user.

**User direction adopted:** avoidance burden is an axis of the best-N
trade-off (DECISIONS 2026-09-21); measured per trial already.

- [x] Validation campaign on the applied code — validation_v1: 0 patrol
  contacts in 80 trials; engagement contacts in 14/80 (7/16 at N=8).
- [x] **SPEC §3 symptoms re-observed** at every N: flapping (futility's
  zero-width dead-band), risk_trail aborting pursuits at the moment of
  success (9 of 26 kills landed just after one). Recorded, not tuned.
- [x] F-18: one drone armed but never lifted — classified as a simulator fault and retried (2026-09-28).

---

## LEFT TO DO

### Phase 2 — harness, remaining ~30%
- [ ] `/swarm/diagnostics` topic on the swarm node (mode, roles,
  sub-roles, risk_trail, futility, cue assignment, loop time) so trials
  record decisions as data instead of scraped log text. **Needs user
  approval — touches flight code.**
- [x] Scripted-engagement scenarios — `scenarios.py`: enemy at 110 m
  (beyond sensor range, so detection happens in flight) on 8 bearings +
  the default wander-in; `run_trial.sh --enemy-spawn`, `--set`,
  `--stop-on-kill`. Calibrated (WORKLOG §19).
- [x] Parallel stacks — `run_isolated.sh` (namespaces), 2 concurrent
  verified twice; ~5 cores/stack → ~4–5 concurrent. Start 20 s apart.
- [x] Campaign runner — `campaign.py`: validate-all-first, staggered
  starts, retry simulator faults only, append-only resumable manifest,
  timeout, Ctrl-C, `show`, `resummarize`. Default **4 stacks** (5 caused
  occasional starvation).
- [x] Per-trial verdicts — `trial_summary.py` (OK / FLIGHT_FAIL /
  INVALID_SIM / INCOMPLETE), with **Gazebo ground truth**
  (`record_groundtruth.py`) for separation, collisions and kill checks.
- [ ] `PX4_SIM_SPEED_FACTOR` — deprioritised. Feasible with no node code
  change (`use_sim_time:=true` + `ros_gz_bridge` clock; both nodes use
  `create_timer`). But it draws on the same core budget as parallel
  stacks, and adds a fidelity question (DDS/XRCE latency does not scale)
  that parallel stacks at RTF 1.0 do not have.

### Phase 3 — metrics and cost function (SPEC §5) — built 2026-09-22
- [x] Per-trial (trial_summary.py): contact episodes with phase + roles
  (ground truth), min separation, **avoidance burden** (time inside
  rho_safe, repulsion effort, guard activity), role churn, kill check,
  engagement geometry.
- [x] Encirclement: centroid offset (the enemy's flee vector, scale-free),
  attacker bearing gap / enclosure, geometry at the 15 m line.
- [x] Formation deviation (patrol ring shape, route cross-track) and the
  transition into engagement (accel, heading rate, tortuosity, avoidance
  activation, min separation).
- [x] Yaw: saturation, climb-gate violations, slow-motion cues, camera
  pointing error (found F-19), derailment vs PX4's fitted 0.6 s lag —
  needs `setpoints.csv` (recorder, since 2026-09-22).
- [x] Mode-switch count, dwell, flaps, fast re-engagements, and **cause**
  (logged since patch 0005; inferred for older trials).
- [x] Inter-drone spacing margin (per-tick min separation distribution).
- [x] Recoverability: time to re-form + patrol progress/time lost per
  abort vs an undisturbed patrol; censoring reported.
- [x] Resource use: engaged share, attackers committed, attacker-seconds,
  distance flown engaged.
- [x] Scalar cost + hard-fail penalty + Pareto vector; per-configuration
  mean ± SE; "never engage" loophole closed. `cost.py`.
- [x] All offline from trial files; `campaign.py resummarize` +
  `cost.py` re-score any campaign with zero re-simulation.
- [x] Known-answer tests: `test_metrics.py` (helpers, synthetic trial,
  cost invariants) — ALL OK.
- [x] **Calibrated** `cost_weights.yaml` scales on validation_v1 (rule in
  the file header; 4 scales changed).
- [x] Yaw metrics re-verified after the F-19 fix (on target 0 % → 92 %).

### Phase 4 — optimizer driver
- [x] Optuna 5.0.0 installed by the user 2026-09-24 (`pip --user`, numpy pinned
  1.26.4 via constraints file; ROS imports verified).
- [x] `optimize.py` (2026-09-24): TPE per block, SQLite per N, state file,
  resume tested offline with a fake evaluator (crash mid-block → resumes,
  incumbent tag kept). `search_space.yaml` (5 blocks), `optimize.yaml`
  (8-trial evaluation set: go2 ×4, go3 ×2, go4 ×2).
- [x] Enemy types go1/go3/go4 + `--enemy X` / `enemy: X` selector.
- [x] Previously-unread config keys wired (patch 0009, behaviour-neutral
  at defaults: proxy output byte-identical).
- [x] Real smoke search — PASSED 2026-09-28 (2 blocks, stop/resume on the real
  stack). Found: one collision swings an 8-trial score by ~0.14 (WORKLOG §28);
  winner confirmation + retry-budget fix applied (approved). Next: user runs
  the searches per RUNBOOK.md.
- [x] Block-coordinate ascent, 5 blocks × 2 cycles × 8 candidates per N.
- [x] Outer sweep over N ∈ {3,4,5,6,8}.
- [x] Joint-vs-isolated comparison (SPEC §4).

### Phase 5 — Tier-1 proxy
- [ ] Fast Python proxy for pre-filtering only.
- [ ] Validation against matched real trials before it may reject
  anything (SPEC §0 requires this).

### Phase 6 — validation gates (SPEC §6)
- [x] §6.1 assignment equivalence — **PASSING**
- [x] §6.2 NUM_DRONES propagation — **PASSING**, but it only counted
  spawn poses and so missed F-14. Now backed by the live spawn gate
  (`verify_spawn.py`), which checks Gazebo ground truth every trial.
- [x] §6.3 dry-run trials at production defaults — **PASSED at N = 3, 4,
  5, 6, 8** (validation_v1, 80 trials): 0 exceptions, 0 in-flight
  overruns, 0 swarm failsafes, no NaN. Caveat: a one-off startup overrun
  before arming in 25/80 trials (DECISIONS 2026-09-22).

### Phase 7 — the campaign, and deliverables (SPEC §7)
- [x] Validation report (validation_v1 + validation_opt; RESULTS §2b, §3)
- [x] Per-N tuned parameter sets (report appendix; did not beat defaults held-out)
- [x] Pareto panels (results/phase4/pareto.png)
- [x] Trend graphs (results/phase4/params_vs_n.png, identification marked)
- [x] Joint-vs-isolated (N=5; no significant difference held-out)
- [x] Found-but-not-requested list (DECISIONS §7 items; not tuned)

---

## Blocked / needs a decision from the user

- [x] **F-14 spawn transposition fix** — approved and applied 2026-09-21.
- [x] **Enemy seeding** — approved and applied 2026-09-21.
- [ ] **`readME.txt`** — its hand-written 2 m poses no longer match the
  spawn ring the nodes now use (F-17). The manual workflow must take its
  poses from `python3 swarm_config.py --shell`. The user's document; not
  edited.
- [x] **F-19 fix** — approved and applied 2026-09-22 (patch 0006), verified.
- [x] **Engagement collisions** — DECIDED 2026-09-24: guard and avoidance
  gains are inherited mission properties, NOT searched. Investigate the
  cause only; collisions rising with N is itself a reportable result.
- [x] **Install Optuna** — done by the user 2026-09-24.
- [x] **risk_trail** — redefined per the user 2026-09-24 (15–100 m, /85;
  patch 0007). Not yet flown.
- [x] **Futility / PP-DP / wing blocking** — approved and applied
  2026-09-24 (patch 0008); real-stack check `rework_check` running.
- [x] **Other dead config keys** — wired 2026-09-24 (patch 0009). (alpha_wing/faker_deg, cutoff_radius_*,
  formation_margin, staging_speed_frac) — wire them? needs a yes.
- [x] **Single enemy type** — go1/go3/go4 added 2026-09-24 (user); evaluation set mixes go2/3/4. Was: Phase 4 against one evader risks
  overfitting it (user: tactics must be enemy-agnostic).
- [ ] **`/swarm/diagnostics` topic** — flight-code change, needs a yes.
  Less needed now: the cause log (patch 0005) + setpoints recording cover
  what Phase 3 required.
- [ ] **§7 "found but not requested" items** — must not be tuned without
  explicit approval (SPEC §8). Not yet raised: `confirm_ticks`, the
  anchor/support midpoint tactic, `feint_wavy`/`feint_return` alternation
  (hardcoded `drone_idx % 2`), collision-avoidance gains, `formation_d`.
- [ ] **`git init`** — recommended twice, not yet done. Two bugs this
  session ("when did this change?") would have been one `git log -S`
  instead of forensic guesswork.
- [ ] **scipy/numpy version mismatch** — scipy 1.8.0 warns it requires
  numpy <1.25; numpy 1.26.4 installed. Works, but is an unsupported
  combination to lean on for a multi-day unattended campaign.

---

## Time estimate for what remains

Unchanged from the original plan, minus Phase 1:

| Stage | Estimate |
|---|---|
| Finish Phase 2 + 3 + 4 build | ~2–3 days of work |
| Campaign compute (5 values of N, 3-tier funnel) | ~2.5 days continuous |
| Realistic calendar including debugging | ~1 week |

Halve the compute if `PX4_SIM_SPEED_FACTOR` can be made to work.

**Measured so far:** loop timing at N=5 is `mean≈2.0 ms, p95≈3.4 ms`
against a 100 ms budget with 0 overruns — a very large margin, so N=8
should be comfortable. Per-trial wall-clock is not yet measured for a
*useful* trial; the ~1.4 min Tier-2 estimate remains unvalidated.
