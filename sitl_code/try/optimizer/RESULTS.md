# Results

Final numbers, and the code changes required to reproduce them.

**Status (2026-10-01):** searches and held-out validation complete — §3.

Supporting data: `results/` (tables, raw numbers), `plots/` (figures,
each with its inference), `runs/` (raw per-trial output).

---

## 1. Code changes required for the system to work

These are **bug fixes, not tuning**. Without them the swarm does not
function correctly at all. Diffs are in `patches/`, ready to commit.

| # | File | Change | Why it is required |
|---|---|---|---|
| F-2 | `code_swarm_go2.py` | subscribe to `vehicle_local_position_v1`, not `vehicle_local_position` | PX4 v1.17 publishes only the versioned name. Without `_v1` the swarm receives **no position data at all** — it flies blind on frozen spawn positions while still arming and publishing setpoints. |
| F-3 → F-9 | `code_swarm_go2.py`, `code_enemy_go2.py` | **pure velocity control** on all three axes (`OffboardControlMode.velocity=True`, z as a climb rate from `k_alt·(takeoff_alt − alt)`) | The original mixed setpoint (NaN x/y velocity + finite z position) was never honoured by PX4 v1.17 — no altitude command at all. (`position=True`, the first fix tried, was also wrong.) Verified: every vehicle holds 10.2 m. |
| F-4 | `code_swarm_go2.py`, `code_enemy_go2.py` | reject samples failing `xy_valid` / `isfinite` | PX4 emits transient NaN during EKF resets. One NaN poisons `dpos_2d` → the assignment cost matrix → `linear_sum_assignment` raises and kills the node. Previously it corrupted formation assignment *silently*. |
| F-5/F-6 | `code_swarm_go2.py`, `code_enemy_go2.py` | bounded **open-loop** arm + offboard retry (every 2 s, ticks 50–250) | Arming was commanded once; a lost race grounded that vehicle for the whole trial. A `VehicleStatus` confirmation loop is impossible: px4_msgs and PX4 v1.17 disagree on that message, so its callback never fires (F-6). |
| F-7 | `code_swarm_go2.py`, `code_enemy_go2.py` | flight-phase gate: zero horizontal velocity and no yaw commands until within `takeoff_alt_tol` of altitude for `takeoff_settle_ticks` | Mission velocity and cueing yaw were commanded on the ground and during the climb. (The user's hypothesis; correct on its own merits.) |
| F-10 | `swarm_config.py` | `spawn_spacing` 2 m → 5 m | 2 m placed every drone inside its own collision-avoidance radius (`rho_safe` = 3 m) at spawn. Part of the beyblading fix. |
| **F-14** | `swarm_config.py` | emit spawn poses as **East,North** (applied 2026-09-21, `patches/0002-…`) | Emitted North,East into a field Gazebo reads as East,North: drones spawn 3.5–10.6 m from where the nodes believe. Fabricated both observed "neutralizations" and hid a 0.38 m near-collision. |
| **F-17** | `swarm_config.py`, `patrol_behaviour.py`, `role_allocation.py`, `Neutralization_Behaviour.py`, `code_swarm_go2.py` | N-dependent patrol ring + **spawn on that ring**; virtual-structure patrol; role / sub-role / flank stickiness; supports spread on a ring; closing-speed guard (applied 2026-09-21, `patches/0004-…`) | Ground truth showed drones colliding in 14 of 20 trials across N=3..8 (patrol turns, spawn release, engagement role swaps); most invisible to PX4's health checks. Sandbox result: 4/18, attitude failures 9 → 0. Validation runs pending. |
| **F-19** | `code_swarm_go2.py` | negate the cue yaw rate at publish (ENU → PX4 NED), applied 2026-09-22, `patches/0006-…` | Sent unconverted, every camera cue turned the camera AWAY from the target and held it there (facing 150–180° away 92 % of cued time, never within 15°). After: within 15° 92 % of cued time, mean error 6.6°. Parameter block 1 (yaw) was untunable before it. |
| log | `code_swarm_go2.py` | `Engaging` / `Disengaged` log lines carry the exit cause and risk_trail / futility / range values (applied 2026-09-22, `patches/0005-…`) | Not a behaviour change — required for measurement: SPEC §5 asks for the cause of every mode switch, and a risk_trail abort was indistinguishable from a futility abort. |
| seed | `code_enemy_go2.py` | seed `random` from `ENEMY_SEED` when set (applied 2026-09-21, `patches/0003-…`) | Not a bug fix — required for the campaign: common random numbers across parameter candidates. No effect when unset. |
| §1.1(b) | `role_allocation.py`, `patrol_behaviour.py` | Hungarian instead of brute-force permutations | Factorial cost. At N=8 the old code needed 11× the entire control-loop budget, guaranteeing missed deadlines and PX4 failsafe. |
| §1.1(a) | `swarm_config.py` (new), `gps_imu_sim.py`, `code_enemy_go2.py` | single source of truth for N | `NUM_DRONES` was duplicated in four places that could silently disagree. |

**Harness-side requirements (not code changes)** — all built into
`run_trial.sh`; anyone running the stack another way needs them too:

- `NAV_DLL_ACT=0` per vehicle when headless. PX4 blocks arming with
  "No connection to the GCS" otherwise — the manual workflow only passes
  because it runs QGroundControl.
- **A genuinely clean machine.** `px4-rc.gzsim` attaches to any
  already-running world, and an orphaned node keeps commanding the next
  trial's vehicles. The launcher refuses to start if any px4, gz, agent,
  node or gz CLI process is alive, and verifies none survive teardown
  (F-15). **This alone was the difference between every vehicle flipping
  and every vehicle flying.**
- `OPENBLAS_NUM_THREADS=1` for the Python nodes (F-16).
- Spawn poses verified against Gazebo ground truth before nodes start
  (`verify_spawn.py`).

---

## 2. Engineering measurements

### 2.1 Assignment solver cost vs swarm size

Per-call, i7-14700. Control loop budget is 100 ms/tick (`DT = 0.1`).
Source: `bench_assignment.py`.

| N | permutations | brute force | % of budget | Hungarian | speedup |
|---|---|---|---|---|---|
| 3 | 6 | 0.082 ms | 0.1% | 0.088 ms | 0.9× |
| 4 | 24 | 0.395 ms | 0.4% | 0.064 ms | 6.2× |
| 5 | 120 | 2.335 ms | 2.3% | 0.085 ms | 27× |
| 6 | 720 | 16.193 ms | 16.2% | 0.106 ms | 153× |
| 8 | 40,320 | **1,116 ms** | **1116%** | 0.163 ms | 6,848× |
| 10 | 3,628,800 | **123,147 ms** | **123,147%** | 0.245 ms | 502,930× |

**Inference.** N≥8 was unreachable with the original code — not slow,
*impossible*: every tick would overrun, stalling the offboard setpoint
stream and triggering PX4 failsafe. Any N=8 result would have measured
solver latency while appearing to measure swarm tactics. Hungarian is
flat and negligible across the whole range, so swarm size is no longer
constrained by the allocator.

### 2.2 Control-loop timing (N=5, measured in flight)

| metric | value |
|---|---|
| mean | ~2.0 ms |
| p95 | ~3.4 ms |
| max | ~4.5 ms |
| budget | 100 ms |
| overruns | 0 |

**Inference.** ~2% budget utilisation at N=5 leaves a very large margin.
Combined with 2.1, N=8 should be comfortable. Needs re-measuring at N=8
before that is stated as fact.

### 2.3 Per-trial wall-clock (measured 2026-09-21)

A 90 s flight window costs **~2 min 20 s wall** end to end (e.g.
`repeat_1` 15:20:24 → `repeat_2` 15:22:42): ~35 s bring-up (agent, six
PX4 + Gazebo, liveness, spawn check), 8 s settle, 90 s run, ~10 s
teardown. Fixed overhead ≈ 50 s per trial regardless of flight length —
worth amortising (longer Tier-2 windows, or several scenarios per
bring-up) when the campaign schedule is set.

### 2.4 Parallel capacity (measured 2026-09-21)

Steady CPU per 6-vehicle stack: six PX4 ≈ 3.1 cores, Gazebo ≈ 1.2,
Python nodes ≈ 0.75 → **~5 cores**. On this 28-thread i7-14700 that is
**~4–5 concurrent stacks**.

Two isolated stacks (`run_isolated.sh`) run concurrently, 90 s each:

| | stack 1 | stack 2 |
|---|---|---|
| vehicles armed / flying | 6/6 | 6/6 |
| attitude failures / accel timeouts | 0 / 0 | 0 / 0 |
| altitude (swarm) | 10.16–10.19 m | 10.19–10.22 m |
| Gazebo RTF | 1.000 | 1.001 |
| loop ms mean / p95 | 2.0 / 3.2 | 2.6 / 4.6 |
| strays after teardown | 0 | 0 |

One 320 ms loop stall in stack 2, 0.9 s after node start while both
stacks booted simultaneously (vehicles on the ground, unarmed); none in
the other six runs. **A campaign runner should stagger stack starts.**

**Update, from three calibration campaigns (namespace-isolated stacks,
staggered 20 s):**

| stacks | attempts | invalid simulations | host CPU median / max |
|---|---|---|---|
| 4 | 9 | 0 | 39 % / 59 % |
| 5 | 20 | 2 (RTF sag to 0.895; 2 accel timeouts) | 41–48 % / 60–64 % |

Starvation appears at 5 stacks with the host only ~60 % busy. **4
stacks is the campaign default.** Tier-2 trials (enemy at 110 m,
stop-on-kill) take 95–184 s wall each; with 4 stacks that is roughly
one finished trial every 35–45 s.

---

## 2b. Validation campaign v1 — production defaults, 2026-09-22

F-17 + F-19 code, no parameter changes, 8 bearings × 2 seeds per N
(`results/validation_v1_report.txt`).

| N | valid | flight fails | trials with contact | kills (verified) | cost ± se | capability | avoidance |
|---|---|---|---|---|---|---|---|
| 3 | 16 | 1 | 1 | 4 (4) | 0.613 ± 0.062 | 0.938 | 0.162 |
| 4 | 16 | 2 | 2 | 4 (4) | 0.707 ± 0.079 | 0.949 | 0.285 |
| 5 | 16 | 3 | 3 | 3 (3) | 0.785 ± 0.090 | 0.965 | 0.378 |
| 6 | 16 | 1 | 1 | 8 (7) | 0.636 ± 0.060 | 0.915 | 0.321 |
| 8 | 16 | 7 | 7 | 7 (7) | 1.001 ± 0.114 | 0.934 | 0.354 |

SPEC §6.3 passed at every N. Every flight failure is an engagement
collision (0 on patrol). No encirclement at any N. These are the
BASELINE the optimizer must beat — not an optimization result, and not a
choice of N (defaults were hand-tuned for one N).

## 3. Optimization results (2026-10-01)

Searches: joint block-coordinate TPE per N (2 cycles × 5 blocks × 8
candidates + winner confirmation), N = 3, 4, 5, 6, 8, plus N=5 isolated;
~4,300 search trials. Validation: 192 held-out trials (seed 2, unsearched
bearings per enemy type, go1 never searched). Figures/tables:
`results/phase4/` (analyze_phase4.py). Detail: WORKLOG §28–§39.

**Held-out validation** (16 trials per row; soft cost = collisions scored at
their soft value instead of the 1.5 penalty):

| N | config | cost ± se | soft cost | kills/16 | collisions/16 |
|---|---|---|---|---|---|
| 3 | default | 0.426 ± 0.018 | 0.426 | 7 | 0 |
| 3 | tuned | 0.479 ± 0.072 | 0.409 | 11 | 1 |
| 4 | default | 0.355 ± 0.024 | 0.355 | 10 | 0 |
| 4 | tuned | 0.346 ± 0.025 | 0.346 | 10 | 0 |
| 5 | default | 0.357 ± 0.021 | 0.357 | 12 | 0 |
| 5 | tuned (joint) | 0.484 ± 0.072 | 0.409 | 9 | 1 |
| 5 | tuned (isolated) | 0.376 ± 0.022 | 0.376 | 12 | 0 |
| 6 | default | 0.545 ± 0.095 | 0.402 | 10 | 2 |
| 6 | tuned | 0.431 ± 0.075 | 0.368 | 12 | 1 |
| 8 | default | 0.491 ± 0.070 | 0.416 | 11 | 1 |
| 8 | tuned | 0.715 ± 0.137 | 0.356 | 14 | 5 |

**Findings.**
1. The search's in-sample gains (25–37 %) did not generalise: on paired
   held-out trials no tuned set beats the defaults beyond noise; N=5 tuned
   is worse (soft cost t = +2.3); N=8 tuned kills more but collides 5×.
   Causes: collision-driven noise, winner's curse, weak identification
   (1–4 of 25 parameters matter individually), one-seed 8-scenario search set.
2. Best N: N=4 ≈ N=5 (0.35, no collisions on held-out); N=4 uses one drone
   fewer. N=3 lacks capability; N=6/N=8 limited by collisions.
3. Collisions rise with N (search trials: 0.8, 1.3, 3.0, 9.1, ~11 %).
   Patrol-start contacts at N≥5 are a bug (F-21: stale slot assignment +
   stale slew state at release), fixed after all runs (patch 0010): wrong-
   slot releases 6→0 (N=6) and 7→0 (N=8) of 16 re-flown held-out flights.
   Engagement contacts alone still rise steeply with N.
4. Joint vs isolated (N=5): no significant difference (isolated slightly
   better); coupling is visible within the search (hysteresis reversed
   direction between cycles) but did not translate into held-out gains.
5. Robust across N in the search: route-exposure abort switched off
   (risk_trail_exit → 1.0 at N=3,4,5,8), engage range below the 80 m default.

---

## 4. Findings to report rather than optimize away

SPEC §2 requires that anything only fixable by changing a frozen spec be
reported, not changed.

**Candidate, not yet confirmed:** swarm `v_max` == enemy `v_max` ==
10 m/s means a tail chase can *never* close. Neutralization depends
entirely on the enemy's 15 m reaction threshold and 3 m/s wander speed,
and on encirclement collapsing its flee vector (it flees the swarm
*centroid*). If the optimizer finds that neutralization rate is
dominated by this speed parity rather than by any tunable, that is a
§2 finding — report it, do not give the drones a speed edge.

Confirmation requires real engagement data. **First evidence
(2026-09-21):** in the default wander-in scenario the swarm engaged 6
times and disengaged 5 in ~60 s without a kill — engage, enemy flees at
equal speed, give up, re-engage. Kills that did happen (13 genuine, across
the calibration campaigns) came at 27–102 s, consistent with needing the
enemy's own wandering or an encirclement to close. Not yet quantified.

**Quantified 2026-09-22 (Phase 3 metrics, 20 F-17 sandbox trials + 2
check trials):** encirclement never happens — mean attacker bearing gap
~340°, enemy inside the attackers' hull 0 % of engaged time, centroid
offset ~0.99 (1 = every drone on one side), also at the 15 m line.
Engagements self-terminate after 6–9 s, 5–7 times a trial, and the swarm
never re-forms in between. Logged causes (check trials): 10 of 12 aborts
by futility, whose zero-width dead-band (enter = exit = 0.7) flips on the
enemy's heading at engagement range. So the speed-parity question above
cannot be answered yet: the swarm is not getting the chance to corner.
That is tunable (SPEC §3.2), not a §2 finding — to be settled by the §3
re-observation and Phase 4, not by assumption.

**F-19 — camera cueing points the camera away (2026-09-22).** Yaw-rate
sign inverted (ENU rate sent as NED `yawspeed`); cued cameras face
150–180° from the enemy 92–94 % of the time. **Fixed and verified the
same day** (approved by the user): on target 0 % → 92 %.

**F-17 — the swarm collides with itself (2026-09-21).** Gazebo ground
truth: two swarm drones' bodies in contact in **8 of 9** calibration
trials at default parameters (centre distance 0.14–0.49 m; collision
body 0.354 m), at patrol turns and at engagement onset. Only one of the
eight tripped PX4's attitude-failure check — flight-health monitoring
alone misses most collisions. The avoidance gains are §7 items; the
decision on them is pending (DECISIONS F-17). Collisions are a hard
failure in every trial verdict.


## 2c. Engagement rework check (2026-09-24, patches 0007 + 0008)

Same scenarios and seed as §2b. 8 trials per row.

| N | arm | OK/8 | contact trials | kills | median engage→kill | enclosed frac | mean attacker gap | closest approach (median) | aborts |
|---|---|---|---|---|---|---|---|---|---|
| 5 | baseline (validation_v1 s1) | 6 | 2 | 1 | 32.5 s | 0.00 | 344° | 5.35 m | futility 25, risk_trail 16 |
| 5 | rework + cordon wings | 8 | 0 | 0 | — | 0.00 | 339° | 6.75 m | risk_trail 15, futility 2 |
| 5 | rework + wing blocking | 7 | 0* | 2 | 16.1 s | 0.17 | 287° | 4.6 m | risk_trail 15 |
| 8 | baseline (validation_v1 s1) | 4 | 4 | 4 | 40.7 s | 0.00 | 340° | 3.05 m | futility 18, risk_trail 17 |
| 8 | rework + cordon wings | 7 | 1 | 0 | — | 0.00 | 338° | 6.8 m | risk_trail 15, futility 3 |
| 8 | rework + wing blocking | 6 | 2 | 4 | 18.7 s | 0.30 | 260° | 2.2 m | risk_trail 11 |

\* the one N=5 blocking FLIGHT_FAIL is the killing drone striking the enemy at 0.44 m (enemy attitude failure), not a swarm–swarm contact.

Detail and caveats: WORKLOG §26.
