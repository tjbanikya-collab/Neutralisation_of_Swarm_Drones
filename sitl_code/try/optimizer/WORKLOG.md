# Worklog

Running log of what actually happened: symptoms, root causes, fixes, and
things learned in passing. Newest session last.

Companions: `SPEC.md` (the requirement, cited by section) and
`DECISIONS.md` (formal findings F-n and agreed decisions). This file is
the narrative — including the wrong turns, because knowing what was ruled
out is worth as much as knowing what the fix was.

---

# 2026-09-14 — Phase 1 + getting a headless trial to actually fly

Goal for the day: make the swarm parameterizable and runnable unattended,
as groundwork for the outer-loop optimizer. Ended up finding four bugs,
two of them serious enough to have invalidated the whole campaign.

## 1. Hungarian replacement (SPEC §1.1(b))

**Problem.** `role_allocation.assign_roles` and
`patrol_behaviour.calculate_dynamic_formation` both brute-forced
`itertools.permutations(range(N))` every tick, at 10 Hz.

**Fix.** Both are linear assignment problems, so
`scipy.optimize.linear_sum_assignment` gives the exact same optimum in
polynomial time. Proven equivalent on 500 randomized trials
(`test_assignment_matches_bruteforce.py`, N=4 and N=5).

**Measured** (`bench_assignment.py`, i7-14700):

| N | perms | brute force | % of 100 ms budget | Hungarian |
|---|---|---|---|---|
| 5 | 120 | 2.3 ms | 2.3% | 0.09 ms |
| 6 | 720 | 16.2 ms | 16.2% | 0.11 ms |
| 8 | 40,320 | 1,116 ms | **1116%** | 0.16 ms |
| 10 | 3.6M | 123,147 ms | **123,147%** | 0.25 ms |

**Insight.** SPEC guessed N=8 would "very plausibly" miss the deadline.
It would have missed it by **11×** — every tick, guaranteed. The failure
mode matters more than the slowness: a missed tick stalls the offboard
setpoint stream, PX4 drops offboard and fail-safes to RTL. The result
would have read as *"the swarm corners badly at N=8"* — a tactical
conclusion drawn from a solver latency problem. Factorial algorithms in a
real-time loop don't degrade, they lie.

**Tidbit.** At N=3, Hungarian is marginally *slower* than brute force
(0.088 vs 0.082 ms) — scipy's call overhead exceeds the cost of
enumerating 6 permutations. Irrelevant here, but a good reminder that
asymptotically-better is not the same as faster.

## 2. Parameterizing N (SPEC §1.1(a))

`NUM_DRONES` lived in four places that could disagree: swarm `Params`,
six hardcoded `5`s in the enemy node, a literal spawn dict, and the
launch commands. New `swarm_config.py` is now the single source of truth
for N, spawn geometry, and every tunable, read by both nodes *and* the
launcher (`--shell`).

Two guardrails worth noting:
- §2-frozen specs (`v_max`, `rho_kill`, `DT`, enemy behaviour) live in a
  separate `FROZEN` dict and **cannot** be set from a trial YAML —
  `load()` raises. The optimizer physically cannot cheat by widening a
  frozen bound.
- Unknown YAML keys raise rather than being ignored. A typo'd parameter
  name should fail loudly, not silently run the default for six hours.

Verified across N ∈ {3,4,5,6,8} by `test_config_propagation.py`, each in
its own subprocess (config resolves at import, so one process can only
ever hold one N).

**Insight.** The dangerous failure here isn't a crash, it's a *quiet
disagreement*: an enemy node averaging a 5-drone centroid while 3 drones
fly produces a flee vector that's simply wrong, and every trial silently
measures the wrong thing.

## 3. BUG — swarm subscribed to a topic that doesn't exist (F-2)

**Symptom.** Swarm node never printed `GPS-IMU init`; 0 waypoint
advances; 393 `No position update` warnings in 45 s.

**Cause.** It subscribed to `/{drone}/fmu/out/vehicle_local_position`.
PX4 v1.17 publishes only the **versioned** name,
`vehicle_local_position_v1`. The unversioned name in PX4's
`dds_topics.yaml` is the *message* name, not the wire name.

**Fix.** Added `_v1` at both subscription sites, with a "load-bearing, do
not tidy away" comment. The enemy node already had it — the user had
diagnosed this once before at a cost of about two days, and the swarm
node regressed at some point afterwards. Every older variant in the repo
(`second/`, `second_old/`, `swarm_neutralisation/`) has `_v1` in both.

**Insight.** The swarm still armed and flew. It published velocity
setpoints computed from positions frozen at spawn — confidently, at
10 Hz, forever. **A control system with no input doesn't look broken, it
looks calm.** The only thing that gave it away was its own staleness
watchdog, which was screaming into a log nobody was reading. That
watchdog is now surfaced in every trial summary as `stale-position`.

**Campaign implication.** Anything previously observed about *swarm*
behaviour on v1.17 was observed on a blind swarm. Several symptoms SPEC
§3 asks us to tune away ("attackers drift into position as an accident of
the math", "wing too far") were diagnosed from those logs. They must be
re-observed before being treated as real tuning targets.

## 4. BUG — my launcher started Gazebo without PX4's plugins

**Symptom.** After the `_v1` fix, *still* 847 stale warnings. The new
recorder captured **zero rows** — nothing was publishing position at all,
on any vehicle.

**Cause.** My launcher pre-started `gz sim -s` itself. But PX4 sources
`build/px4_sitl_default/rootfs/gz_env.sh` before launching Gazebo, which
sets `GZ_SIM_SYSTEM_PLUGIN_PATH` — where PX4's IMU / barometer / GPS /
motor plugins live. My server loaded the x500 models but none of their
plugins. No sensors → EKF never initialised → `vehicle_local_position_v1`
never published. The `Preflight Fail: Accel Sensor 0 missing` lines were
saying exactly this from the very first run.

**Fix.** Stop pre-starting Gazebo. Set `HEADLESS=1` and let PX4 do it —
`px4-rc.gzsim` already launches `gz sim -r -s` (server-only, no
rendering) and only adds a GUI when `HEADLESS` is unset. Supported path,
and it matches the working manual workflow in `readME.txt`.

**Insight — the expensive one.** `ros2 topic list` showed all six topics
present. **DDS writers register whether or not data ever flows**, so a
topic that exists proves nothing. This is indistinguishable from a wrong
topic name until you check for an actual *sample*. The launcher now has a
dedicated stage that does `ros2 topic echo --once` and aborts the trial
if a topic exists but yields nothing — the difference between "wrong
name" and "right name, no publisher" is now one line of output instead of
two hours.

**Tidbits found while reading `px4-rc.gzsim`:**
- **`PX4_SIM_SPEED_FACTOR` is supported** — it sets gz's physics
  `real_time_factor`. This is the 2–4× campaign speedup that was
  previously only a hope. Still blocked on making the nodes' 10 Hz timer
  follow `/clock` rather than wall-clock, but the sim half is free.
- `PX4_GZ_MODEL_NAME` attaches PX4 to a pre-existing gz model. Likely a
  cleaner way to script scenario start positions than respawning
  vehicles.

## 5. BUG — teardown wasn't actually killing anything

**Symptom.** `WARNING: 5 px4 process(es) still alive`, and most instances
never got a `TERM` at all.

**Cause.** Children were started via `setsid`, but setsid **exits the
moment it forks**. By teardown the recorded `$!` was already dead, so
`kill -0` reported "gone" and nothing was signalled. The PX4 processes
only exited later, incidentally.

**Fix.** `set -m` (job control), so each background job gets its own
process group with PGID == PID, and `kill -- -PID` reaches the whole
tree. Also lengthened the stray check from 1 s to 6 s — the original
warning was a false alarm, catching processes mid-shutdown.

**Insight.** For a campaign of thousands of unattended trials, a leaked
simulator is worse than a crash: the next trial inherits stale topics and
a second vehicle on the same namespace, and produces *plausible* garbage.
Teardown deserves the same rigour as the thing being torn down.

## 6. Beyblading: measured, then re-diagnosed (F-3)

User reported all vehicles spinning wildly on an earlier run, **including
the enemy** — which was the key clue, because the enemy node never issues
a yaw command at all.

**Measured** (90 s, N=5):

| vehicle | mean \|yaw rate\| | % spinning | peak alt | net rot | total rot |
|---|---|---|---|---|---|
| px4_1 | 3.40 rad/s | 52.6% | 2.9 m | −1.3 rev | 48.4 rev |
| px4_5 (enemy) | 2.61 rad/s | 17.9% | 60.2 m | −1.7 rev | 37.1 rev |

**Hypothesis considered and rejected:** measurement aliasing. `yaw_rate`
is a wrapped finite difference, so any true rotation faster than π/dt
reads as exactly π/dt — and the observed max was *exactly* 31.4159 =
π/0.1. But only 2 of 5371 samples sat at that ceiling, so the rates are
real. (The analyzer now reports this check automatically, so the question
never has to be re-asked by hand.)

**Actual diagnosis.** Two observations reframed it:
1. px4_1 turned **48 revolutions total but netted −1.3** — it isn't
   spinning, it's thrashing. That's an unstable airframe, not a yaw
   command.
2. **Nothing was holding altitude.** All vehicles commanded to 10 m; they
   sat near 0 m, went *negative* (below spawn), and the enemy peaked at
   60 m.

The cause, in both nodes:

```python
mode_msg.position, mode_msg.velocity = False, True   # position control OFF
traj_msg.position = [nan, nan, -10.0]                # ...but z is a POSITION
traj_msg.velocity = [vx, vy, nan]                    # ...and z velocity is NaN
```

`OffboardControlMode` flags select which setpoint *types* PX4 will
honour. With `position=False`, the finite z position is discarded; the z
velocity is NaN. **There is no altitude command at all.**

**Fix (applied 2026-09-14).** `mode_msg.position, mode_msg.velocity =
True, True` at all three sites. This is PX4's documented way to mix: NaN
axes fall through to velocity, finite axes are position-held. xy stays
velocity-driven exactly as the algorithm intends; z holds −10 m. No
algorithm logic changed.

**Insight.** The spin was a *symptom*, not the disease — which is why the
enemy span despite never commanding yaw: it wasn't yawing, it was
tumbling. Chasing this as a camera-cueing bug (the obvious suspect, and
the one SPEC §3.1 points at) would have meant tuning `k_yaw` and
`omega_max` to compensate for vehicles that were falling out of the sky.
**The enemy spinning was the load-bearing clue precisely because the
enemy has no yaw code** — the one vehicle that couldn't have the
suspected bug, having the symptom anyway, is what ruled the suspect out.

## 7. BUG — headless means no GCS, and PX4 refuses to arm without one

**Symptom.** After applying the altitude fix, the trial ran a clean
150 s… and *nothing moved at all*. Enemy still at its spawn `(100,100)`,
swarm centroid unchanged, every vehicle at 0 m altitude, yaw rate
literally `0.000` across the board. All the health signals looked
perfect: `stale-position: 0`, `GPS-IMU init` fired, 0 loop overruns,
0 errors.

**Cause.** `WARN [commander] Arming denied: Resolve system health
failures first`, preceded by `Preflight Fail: No connection to the GCS`.
Gated by `NAV_DLL_ACT` (the data-link-loss failsafe), per
`src/modules/commander/HealthAndArmingChecks/checks/rcAndDataLinkCheck.cpp`.

The reason this never bit the manual workflow: **`readME.txt` runs
QGroundControl in terminal 1.** QGC *is* the GCS that satisfies the
check. Running headless there is no GCS by design, so the check can never
pass.

**Fix.** `px4-param --instance N set NAV_DLL_ACT 0` for every vehicle,
right after startup. This is a harness setting, not a mission change — it
disables a failsafe for a datalink that doesn't exist in this
configuration, and touches nothing in SPEC.md §2.

Also added a per-vehicle arming report to the trial summary, because a
denied vehicle is invisible in every other metric.

**Insight.** This is the third time today the same shape of bug appeared:
**a component that is doing nothing looks identical to a component that
is working quietly.** Blind swarm (§3), registered-but-silent DDS topics
(§4), and now unarmed vehicles — each produced a trial that completed
successfully with healthy-looking logs and meaningless data. Every one
was caught by asking "what *positive* evidence do I have that this did
something?" rather than "did anything report an error?". The lesson the
harness has now absorbed: assert on liveness, never on absence-of-error.

**Consequence — the altitude fix from §6 is UNVERIFIED.** That run proved
only that grounded vehicles don't spin. The 0.000 rad/s reading is not
evidence the fix worked; it's evidence nothing flew. Re-running.

**Tidbit.** There is a second, unexplained signal: `ERROR [sensors]
Accel #0 fail: TIMEOUT!` appears in every log, 1–3 times per vehicle,
right before the arming denial. In lockstep, sensor timeouts mean Gazebo
isn't stepping the physics fast enough for PX4's expectations. It did not
prevent arming in the earlier `gz_plugin_fix` run (swarm drones armed
fine there), so it is not currently a blocker — but if trials later turn
flaky at higher N, this is the first thing to look at, and the fix is
probably to stagger instance startup more than the current 2 s.

## 8. BUG (self-inflicted) — px4_msgs is out of sync with PX4 (F-6)

**Symptom.** After adding an arm-confirmation subscription to
`VehicleStatus`, the swarm node reported `armed=0/5` for an entire 180 s
trial while the vehicles were visibly moving, retried arming ~85 times,
and its position stream died at t≈21 s.

**Cause.** `px4_msgs` (built 2026-05-18) and PX4 v1.17 disagree on
`VehicleStatus`'s **fields**: px4_msgs has three PX4 doesn't send
(`nav_state_display`, `accepts_offboard_setpoints`,
`traffic_avoidance_system_present`) and lacks one it does
(`failure_detector_status`). Incompatible DDS types never match, so the
subscription existed and the callback was never once invoked.

**Fix.** Dropped the `VehicleStatus` dependency entirely. Arm retry is
now **open-loop and bounded** — re-issue mode+arm every 2 s between ticks
50–250. Both commands are idempotent, so no feedback channel is needed.
Fewer dependencies, and it cannot fail this way.

**Audit.** Built `check_msg_compat.py`. Across 235 messages: 219
wire-compatible, **16 field-mismatched (unusable)**, 6 differing only in
constants. All four messages this project uses are fine
(`OffboardControlMode`, `TrajectorySetpoint`, `VehicleLocalPosition`
clean; `VehicleCommand` constants-only).

**Correction to an earlier claim in this log's own working notes.** A
first shell-based comparison reported "16 real field differences among
34 versioned messages". That was **wrong** — it counted trailing-comment
and whitespace differences as field differences. The real figure is 16
out of 235. Recorded because the error is instructive: the check looked
rigorous and produced a confident number that happened to be nonsense.

**Insight.** Constants vs fields is the whole distinction. Two
definitions can differ in constants (`uint8 FOO = 3`) and remain
perfectly wire-compatible, because constants are not serialised. Only
field declarations form the type. And once again the failure was
**silent**: subscription created, topic listed, callback never called,
no error on either side. Standing rule now: run
`check_msg_compat.py <Message>` before subscribing to any PX4 topic not
already in use.

## 9. The real blocker is simulator performance, not control logic

With telemetry finally healthy end-to-end (`stale-position: 0` across a
full 180 s), the swarm still did not fly. Per-vehicle:

| | net movement | altitude |
|---|---|---|
| px4_0–px4_4 | 1.3 – 6.4 m (drift) | ~0 m, never airborne |
| px4_5 (enemy) | 100 m | wild: +12.6 m to −35 m |

PX4 logs show the chain:

```
ERROR [sensors] Accel #0 fail: TIMEOUT!
WARN  [health_and_arming_checks] Preflight Fail: Attitude failure (roll)
WARN  [health_and_arming_checks] Preflight Fail: horizontal velocity unstable
WARN  [commander] Arming denied: Resolve system health failures first
```

Eight arming denials per vehicle.

**Diagnosis.** PX4 runs in **lockstep** with Gazebo. If gz physics can't
step fast enough, PX4's IMU stream starves (`Accel TIMEOUT`), the EKF
diverges, the attitude estimate goes bad, preflight fails, and arming is
refused. The enemy's −35 m altitude readings are the same divergence
seen from the estimator side.

**This reframes several earlier observations.** The "beyblading" from §6
is very likely this too: a vehicle whose attitude estimate has diverged
tumbles. If so, the F-3 altitude fix has still never been tested under
healthy conditions — the vehicles have not yet flown properly *at all*.

**Insight.** Every bug so far has been software, and the instinct was to
keep looking for another one. But `Accel #0 fail: TIMEOUT!` has been
present in every log since the first successful launch, quietly, and was
noted twice as "not currently a blocker" because arming happened anyway.
It was the one signal that never went away. **A warning that persists
across every run while the symptoms change around it deserves
investigation before the next hypothesis, not after.**

### 9a. …and that diagnosis was WRONG. Measured, not inferred.

Added RTF sampling to every trial (`gz_stats.txt`). Result:

```
sim_time 43.76 s | real_time 46.58 s | real_time_factor 0.99985
sim_time 58.88 s | real_time 61.71 s | real_time_factor 1.00013
sim_time 74.00 s | real_time 76.00 s | real_time_factor 0.99999
step_size 4 ms (250 Hz physics)
```

**Gazebo keeps up perfectly** — RTF 1.0 with all six vehicles. The
"simulator can't keep up" hypothesis is dead.

Worse for that theory: in the next run `Ready for takeoff!` appears at
log line 48, and the first `Accel #0 fail: TIMEOUT!` at line 97. **The
timeouts happen *after* arming, not before it** — they are a consequence
of flight, not a blocker of it. And that run had **zero** arming denials,
where the previous one had eight. The failure is intermittent.

**What the same run did show:** genuine progress. `WP advanced to 1
(dist was 9.8 m)` — the first waypoint navigation ever achieved. px4_0
reached 9.72 m altitude and moved 82.7 m net. The F-3 altitude fix is at
least partly working.

**The remaining real symptom is estimator drift**, not simulator speed:
the enemy never moved (2.0 m net, never took off) yet reported −11 m
altitude. A stationary grounded vehicle reading 11 m underground can only
be EKF drift. px4_0 likewise ended at −16 m after genuinely flying.

So the open question narrowed from "is the simulator too slow" (no) to
"why does an individual PX4 instance intermittently miss IMU samples
while global physics runs at exactly real time". Leading hypothesis:
per-process scheduling jitter across 6 PX4 instances in lockstep — RTF
is an *average*, and a single instance can starve inside a 4 ms window
while the aggregate looks perfect. Testing by comparing timeout rates at
N=2 versus N=5.

**Insight — the honest one.** Two hypotheses in a row (measurement
aliasing in §6, simulator slowness here) were confidently wrong and both
were killed in minutes by one direct measurement. The pattern worth
keeping: when a theory explains the symptom well, the next step is to
*measure the theory*, not to act on it. Acting on the aliasing theory
would have meant rewriting the recorder; acting on this one would have
meant cutting vehicle counts and rebuilding the campaign plan around a
constraint that does not exist.

## 10. F-7 flight-phase gate, and what it revealed

Added a per-drone gate (user-identified, matching SPEC §3.1): zero
horizontal velocity and no camera cueing until the vehicle has held
takeoff altitude for `takeoff_settle_ticks`. Also added `--settle`
(default 8 s) between PX4 startup and the control nodes — the user had
always left that gap manually, and automating the workflow silently
removed it, so the nodes were arming into a still-converging EKF.

The gate immediately falsified its own premise: with horizontal velocity
held at exactly zero, **the vehicles still tumbled**. So lateral velocity
on the ground was not the cause. What the gate did reveal was that
`Disarmed by auto preflight disarming` was in every log — the vehicles
armed and *never took off at all*.

## 11. F-9 — the mixed position/velocity setpoint was never accepted

Both nodes published `position = [NaN, NaN, -10]` with
`velocity = [vx, vy, NaN]`. PX4 v1.17 accepts neither half of that:

- `position=False` → the z *position* is discarded, z velocity is NaN →
  no altitude command (the original bug).
- `position=True` → F-3's "fix" → the *velocity* half is discarded →
  still no usable command, and now no horizontal control either.

Flipping the flag only changed which half was ignored, which is exactly
why the fix seemed to half-work twice and never resolved anything.

**Fix:** pure velocity control on all three axes. `position` all NaN,
`velocity = [vx, vy, vz]` with `vz` from a P-controller on altitude error
(`k_alt`, capped at `v_z_max`), `yawspeed = 0.0` instead of NaN. One
control type, one flag, every component finite.

**Result: `INFO [commander] Takeoff detected`** — the first time in the
entire session that any vehicle left the ground on purpose.

**Self-inflicted detour.** The edit dropped the line
`mode_msg = OffboardControlMode()`, and the node died on its first tick
with a NameError. The import check passed, because the error lives in a
timer callback that importing never runs. **Importing a ROS node proves
almost nothing.** Now covered by `test_control_loop_smoke.py`, which
drives both control loops directly (including the engagement branch,
forced on) in ~10 s.

## 12. F-10 — the swarm spawns inside its own collision-avoidance radius

With vehicles finally flying, the simulator started crashing outright:

```
[Err] [MulticopterMotorModel.cc:569] Aliasing on motor [1] might occur.
ODE INTERNAL ERROR 1: assertion "aabbBound >= dMinIntExact ..." in collide()
#29 gz sim ... #12 Physics::Update ... #6 GzOdeCollisionDetector::collide -> abort
```

The stack trace is **Gazebo's**, not PX4's — it only appeared in
`px4_0.log` because instance 0 starts the gz server, so gz's stdout lands
in that file. That detail cost time: a simulator fault was reading as a
flight-controller fault.

**Cause.** Drones spawned on a 2 m grid while `rho_safe = 3.0` — so they
begin *inside* their own collision-avoidance radius, with the repulsion
layer fighting from tick 0, and physically interfering while all five
climb together. That produced `Preflight Fail: Attitude failure (roll)`
→ failsafe → **RTL**, which climbs to its own 45 m return altitude. That
RTL climb was px4_0's mysterious 54 m — PX4 had taken over and was
ignoring our offboard setpoints entirely, while I was reading the number
as my altitude controller misbehaving.

Pre-existing, not introduced: the original hand-written spawn table put
px4_4 at (1,1) and px4_0 at (0,0) — **1.41 m apart, less than half
`rho_safe`**. It never mattered because nothing had ever successfully
taken off.

**Fix:** `spawn_spacing` 2 m → 5 m, matching `formation_d` and clear of
`rho_safe`.

**Result:** ODE crashes gone, all six vehicles report `Takeoff detected`,
failsafes gone on four of six, telemetry clean for a full 150 s
(`stale-position: 0`, 0.4% invalid samples).

**Still broken:** all six spin at 68–74%, altitudes stall at 1–14 m, and
px4_0 shows 3–5 m/s *horizontal* velocity while being commanded exactly
zero. A vehicle moving laterally at 5 m/s that it was not told to, with
yaw jumping between samples and altitude pinned near 1 m, is flipped over
and sliding — not flying. Next: `--no-swarm` isolation, which is both the
simplest possible configuration and the test of the user's cross-talk
hypothesis (F-8).

**Insight.** Five distinct "bugs" today — tumbling, sub-ground altitudes,
accel timeouts, estimator drift, arming denials — collapsed into one
upstream cause plus PX4's own failsafe response to it. Each looked like
an independent subsystem failure and each generated its own plausible
theory. The reliable move was never the theory; it was finding the
earliest event in the causal chain and reading the logs of the process
that actually produced it.

## 13. F-13 retracted, and the contamination discovery

`spawn_z = 0.25` was written up as the root cause and **was wrong** —
corrected in place in DECISIONS.md rather than deleted. With the fix
verified as reaching Gazebo, vehicles still failed. Worse, 0.25 actively
hurt: `x500_base/model.sdf` already places `base_link` at z=0.24 within
the model, so a model origin at z=0 rests the airframe correctly, and
raising it made the vehicle drop and settle tilted. Reverted to 0.0.

**The genuinely important find came out of a confusing A/B.** Testing
"pose specified" vs "pose unspecified" gave a backwards result — until
the reason surfaced:

> `px4-rc.gzsim` **attaches to an already-running Gazebo world** instead
> of starting its own, and spawns models with `allow_renaming: false`.

So a leftover `gz` holding a crashed, inverted `x500_0` means the next
PX4 **silently attaches to that wreck** instead of getting a fresh
airframe. The trial runs to completion and produces confident, entirely
meaningless numbers, with no error anywhere.

Some of today's earlier results are therefore suspect — specifically any
run following a hand-killed test. `run_trial.sh` kills by process group
so its own runs should be clean, but that cannot be proven retroactively.

**Guard added:** the launcher now **refuses to start** if any `px4` or
`gz` process is alive, printing the cleanup command rather than running
it.

**Tidbit.** Every cleanup command of the form `pkill -f px4_sitl_default`
kept killing its own shell — `pkill -f` matches the bash process whose
command line contains the pattern. The `[p]x4` bracket trick avoids it
and is now used in the guard.

## 14. Beyblading solved

Clean machine + 5 m spacing + `spawn_z = 0`:

| | before | after |
|---|---|---|
| vehicles spinning >20% | 4–6 of 6 | **0 of 6** |
| mean \|yaw rate\| | ~3 rad/s | **0.2–0.8 rad/s** |
| % of samples spinning | 68–74% | **4–5%** |
| takeoff / ready | patchy | **6/6** |
| failsafes | most vehicles | **1 of 6** |

The tumbling was **contaminated simulator state plus 2 m spawn spacing**
— not camera cueing, not `yawspeed=NaN`, not lockstep, not the mixed
setpoint, and not spawn height. The user's suggestion to widen the swarm
was correct and is part of the fix.

## 15. Remaining blocker: vehicles free-fall after takeoff

Not spin — **fall**:

```
t=15  px4_0 -33.30 m      px4_5  -6.35 m
t=21                      px4_5 -18.75 m   vz = +81 m/s downward
t=30  px4_2 -1944 m       ← 1.9 km below ground, then the sim freezes
```

81 m/s is free fall with motors cut; at 0.32 m per 4 ms physics step the
airframe tunnels straight through the ground plane and keeps going.

The chain, from px4_2's log:

```
Armed by internal command
Takeoff detected
Preflight Fail: Attitude failure (roll)
Compass needs calibration - Land now!
```

**Leading hypothesis (NOT yet verified — see the F-13 lesson):** the
magnetometer. A bad or missing compass gives the EKF no yaw reference,
which produces attitude failure, then failsafe, then motors cut, then
free fall. An early run also showed `Preflight Fail: Found 0 compass
(required: 1)`. `px4-rc.gzsim` only starts `sensor_mag_sim` when
`SENS_EN_MAGSIM=1`, on the assumption that models carrying their own
magnetometer (x500 does) get one from Gazebo — so if the gz magnetometer
is not feeding PX4, there is no compass at all.

Ruled out: the ground plane (`<size>1 1</size>` on the collision is
cosmetic — vehicles rest on it fine at ±5 m for the first 10 s).

## 16. 2026-09-21 — First healthy flight; the free-fall was never ours

**The compass hypothesis from §15 was wrong, and the logs said so.** On
all six vehicles `Attitude failure` fires *first*, straight after
`Takeoff detected`; `Compass 0 fault` appears on only 2 of 6, and later.
PX4's source settles what the message means: the failure detector trips
when roll or pitch exceeds `FD_FAIL_R/P` = 60° for 0.3 s — i.e. **the
airframe has already flipped**. Inside the first ~3 s after arming the
response is Disarm; after that only a warning (flight termination is off
by default). The compass fault is what a flipped vehicle does to the
heading estimate. Symptom, not cause — and not acted on, which is the
§13 lesson paying off.

### Isolating the flip — one variable at a time

New tools (harness, not flight code): `takeoff_probe.py` flies one
vehicle and logs attitude at full rate (the trial recorder is 10 Hz
position only — far too coarse to see a flip), and `probe_takeoff.sh`
wraps it with a clean stack, Gazebo ground-truth pose, CPU sampling,
`EXTRA=k` idle vehicles and `FLY_ALL=1`.

| setup | max roll | climb | accel timeouts |
|---|---|---|---|
| 1 vehicle, PX4 native takeoff | 0.5° | 11.4 m | 0 |
| 1 vehicle, **our exact offboard setpoint** | 0.3° | 10.0 m | 0 |
| 6 in world, 1 flying, no nodes | 0.4° | 10.0 m | 0 |
| **6 flying simultaneously**, no nodes | ≤0.4° (pitch ≤1.6°) | 10.0 m all | 0 |
| `clean_z0` full trial (previous session) | flipped, all 6 | 0.2–7 m | **13, on all 6** |

Platform, spawn height, our setpoint, six vehicles, simultaneous takeoff:
all fine. Also re-checked: all four message types we use are
wire-compatible, and the arm / set-mode constants match PX4.

The telling difference was **before anything was commanded**: sitting
still on the ground, the probe's estimator read vz ≈ 0.01 m/s; in
`clean_z0` four of six read **0.13–0.38 m/s** and resting altitude
wandered ±0.5 m, alongside `Accel #0 fail: TIMEOUT!` on every vehicle.
The estimators were starved of IMU data, and an attitude controller on
stale data flips the airframe at the first real thrust.

**Correction to an earlier claim.** §9 ruled out "simulator slowness"
because gz reported RTF = 1.0. That inference was invalid: with Gazebo
there is no hard lockstep — gz keeps stepping at RTF 1.0 while a PX4
instance that fell behind simply misses IMU samples. gz's RTF cannot see
a starved PX4. Per-process CPU sampling is now in every trial.

### Then the full trial simply... worked

Re-running the identical `clean_z0` configuration on the freshly booted
machine (`runs/repro_cpu`):

| | clean_z0 | repro_cpu |
|---|---|---|
| attitude failures | all 6 | **0** |
| compass faults / failsafes | 2 / 1 | **0 / 0** |
| accel timeouts | 13 | **0** |
| mean altitude | 0.2–7 m, falling | **10.19–10.20 m** |
| % samples spinning | 4–5 % | 1–5 % |
| WP advances / engagements | — | 5 / 6 |

Same code, same config. What differed was the machine: `clean_z0` ran
after dozens of hand-killed tests. The launcher's stray guard only looked
for `px4` and `gz sim` — blind to an orphaned XRCE agent, an orphaned
swarm/enemy node (which would keep publishing setpoints and arm commands
into the next trial's vehicles — two controllers fighting over each one),
or a leftover `gz topic` subscriber. **Cannot be proven retroactively**;
the guard now covers all of them, so it cannot recur silently.

### The guard immediately caught a real one — and exposed a teardown bug

First back-to-back batch: after repeat 1, a `gz sim` server **survived
teardown** (still alive minutes later, re-parented to systemd), and the
guard correctly refused repeats 2 and 3. Mechanism: `px4-rc.gzsim`
starts gz inside PX4 instance 0's process group. Teardown sent TERM to
the group; PX4 exited, gz did not (it needed SIGKILL even by hand). The
KILL escalation then tested `kill -0 $pid` — the dead PX4 *leader* — so
it concluded the group was gone and skipped the KILL.

**Fix:** liveness is now tested on the whole group (`kill -0 -- -PGID`),
with a wait of up to 8 s before escalating. This is also the most likely
way `clean_z0` got contaminated in the first place.

### F-14 — spawn poses transposed (my Phase 1 bug) — fix PROPOSED, not applied

`config_resolved.txt` says px4_0 is at E=−5.0, N=−2.5; PX4's log says
`Gazebo model pose: -2.5 -5.0`. The PX4 gz world is ENU
(`<world_frame_orientation>ENU</world_frame_orientation>`, GZBridge
converts ENU→NED), so `PX4_GZ_MODEL_POSE="x,y"` = **East, North** — the
original hand-written table and `readME.txt` had it right.
`swarm_config.py --shell` emits `"{north},{east}"` under a comment calling
it "NED-ish". Every swarm drone spawns mirrored across the diagonal from
where the nodes believe it is: 3.5 m off for px4_0/1/4, **10.6 m** for
px4_2/3. (The enemy at 100,100 is symmetric and unaffected.)

Measured on the healthy runs, positions re-derived with the true spawns:

- `repro_cpu`: px4_0 and px4_3 passed **0.38 m** apart while the swarm
  believed 6.79 m — a near-collision collision avoidance could not see.
  Pairwise-distance error: median 5.2 m, max 20.8 m.
- `repeat_1_phantomkill`: **the swarm declared ENEMY NEUTRALIZED with
  px4_2 believed 2.19 m away (inside rho_kill = 2.5) and actually
  11.84 m away**; the nearest real drone was 8.7 m. The enemy then
  (correctly, by design) disarmed-denied → stopped streaming → offboard
  loss → RTL to 30 m. Looks like a success; was a fabrication.

The campaign's primary success event was being manufactured by a frame
bug. The §6.2 propagation test counted spawn poses but never checked
their values or axis order — a gap in my own gate.

The fix is one line — `patches/0002-F14-spawn-pose-east-north-order.PROPOSED.patch`
— but `swarm_config` decides where vehicles physically spawn, so it is in
the flight path and **awaits the user's yes**.

**Consequence for readME.txt's manual workflow:** it still hand-writes
the *original* 2 m poses (`"2,0"`, `"0,2"`, …), but the nodes now read
the generated 5 m grid from `swarm_config`. Run by hand today, the nodes'
spawn table would not match what readME spawns at all. Not edited — the
user's document.

### CPU: a 24-core burst at node startup

Steady state per stack is modest: six PX4 ≈ 3.1 cores, gz ≈ 1.2, Python
nodes ≈ 0.75 — **~5 cores per stack, so ~4–5 parallel stacks fit** on
this 28-thread i7-14700. But for ~2 s as the three Python processes
start, they spiked to **~24 cores** — right as the vehicles sit ready.
Cause: numpy is OpenBLAS sized to all 28 threads; importing the node's
libraries burned 3.1 s CPU in 0.19 s wall (1586 %). With
`OPENBLAS_NUM_THREADS=1`: 0.18 s CPU, same wall time. The launcher now
sets it for every Python process; matrices here are (N+1)² at most, far
below anything OpenBLAS would parallelise, so results are unchanged. In
parallel campaigns one stack's startup would otherwise land on another
stack mid-flight.

**Tidbit.** rclpy has two ways to die on SIGTERM depending on where the
signal lands: `ExternalShutdownException`, or
`RCLError: ... context is not valid`. The summary only knew the first, so
repeat 1 reported a phantom "error". Both now count as expected shutdown.

## 17. 2026-09-21 — Parallel trials via Linux namespaces

Two consecutive clean batches first: `repeat_1..3` (after the teardown
and BLAS fixes) — **3 of 3 healthy**, 0 attitude failures on any swarm
drone, 0 accel timeouts, all at 10.2 m, **0 strays after every
teardown**. `repeat_3` produced another F-14 phantom kill (px4_2 believed
2.15 m from the enemy, actually 12.08 m) — both kills seen so far are
fabricated.

### Why not just offset the PX4 instance numbers?

The obvious plan — stack s uses instances 10s+i — fails on one detail.
Everything PX4 keys by instance collides between stacks otherwise:
`/tmp/px4-sock-<i>`, `/tmp/px4_lock-<i>`, MAVLink ports 14540+i /
18570+i, the per-instance rootfs directory holding parameters and logs.
Offsetting fixes those, but rcS forces `MAV_SYS_ID = instance+1`, and
**commander reads MAV_SYS_ID once, in its constructor** — so a runtime
reset does nothing, and the nodes hard-code `target_system = i+1`. Every
command would be silently rejected. Fixing that means editing flight
code.

### Namespaces instead — `run_isolated.sh`

Unprivileged user namespaces are available here (Ubuntu 22.04,
`apparmor_restrict_unprivileged_userns = 0`), so each trial runs in its
own user + net + mount + pid namespaces:

- **net**: a private loopback. Ports cannot collide; DDS and gz-transport
  discovery cannot even see another stack. (Needs `lo` up, multicast on,
  and a `224.0.0.0/4` route — discovery for both is multicast.)
- **mount**: private `/tmp` and `/dev/shm`, and a *fresh* PX4 rootfs
  bind-mounted over the shared one — parameters and logs no longer leak
  between stacks, or between consecutive trials.
- **pid**: `run_trial.sh`'s stray guard sees only its own stack, and
  when it exits (as PID 1 of the namespace) the kernel kills everything
  left inside. Nothing can outlive its trial, whatever teardown does.

Zero change to `run_trial.sh`'s logic, none to flight code.

**Result, two stacks concurrently** (`par2_s1`, `par2_s2`): 12 of 12
vehicles armed and flew, 0 attitude failures, 0 accel timeouts, RTF
1.000 / 1.001, altitudes 10.16–10.22 m, 0 strays. Both swarm nodes
reported the same pid (3494) — the separate process tables, visibly.

**One wrinkle:** a single 320 ms loop stall in stack 2, 0.9 s after node
start, while both stacks booted at the same instant (vehicles on the
ground, unarmed). None in any of the other six runs. The campaign runner
should stagger starts by ~20 s.

**Tidbit.** The fresh-rootfs side effect is a quiet reproducibility win.
Non-isolated trials reuse `rootfs/<i>/parameters.bson` from every
previous run — any parameter an old experiment set by hand persists
invisibly. Isolated trials boot from airframe defaults every time.

### Spawn gate proven on ground truth

`verify_spawn.py`, run inside the isolated stack, reported exactly the
offsets F-14 predicted from the code — 3.54 m for px4_0/1/4, 10.61 m
for px4_2/3 — straight from `gz model -p`. Without `--skip-spawn-check`
the trial would have refused to start.

### Speed factor: deprioritised, not abandoned

`PX4_SIM_SPEED_FACTOR` is supported (sets gz RTF; rcS stretches
COM_OF_LOSS_T etc.), `ros_gz_bridge` is installed, and both nodes drive
their loop via `create_timer`, so `use_sim_time:=true` plus a `/clock`
bridge would work with no node code change. But it spends the same core
budget as parallel stacks and adds a fidelity question (DDS/XRCE latency
does not scale with sim speed) that parallel stacks at RTF 1.0 do not.

## 18. 2026-09-21 — F-14 and seeding applied; first genuine kills

The user approved both patches. Applied with `patch -p0` from the
reviewed files (originals kept in the session scratchpad), comment
relabelled from PROPOSED to CHANGE, `patches/0002`/`0003` regenerated to
match the code exactly.

**The §6.2 gap is closed at the unit level too.**
`test_config_propagation.py` now checks every launcher pose against the
nodes' table in East,North order. Proved both ways: run against the
pre-fix `swarm_config.py` (scratch copy) it FAILS at every N; against
the fix it PASSES. A test that has never been seen to fail proves little.

**Seeding** checked offline first: seed 7 twice → identical draws, seed 8
different, unset → random. `run_trial.sh --seed N` exports `ENEMY_SEED`
and records it in `config_resolved.txt`.

### Live verification — two isolated stacks, both `--seed 7`, started 20 s apart, spawn gate ENFORCED

| | stack 1 | stack 2 |
|---|---|---|
| spawn check (Gazebo vs table) | **0.00 m, all 6** | **0.00 m, all 6** |
| attitude failures / accel timeouts | 0 / 0 | 0 / 0 |
| loop overruns | 0 | 0 |
| enemy target sequence | (8.3,37.8) → (−49.4,−7.1) → (−38.4,15.4) | **identical** |
| neutralization declared | t = 37.8 s | t = 38.2 s |
| closest real drone at the kill | px4_0, **1.51 m** (2D = 3D, both ~10 m alt) | px4_2, **2.08 m** |
| strays after teardown | 0 | 0 |

**First genuine neutralizations of the campaign** — inside rho_kill = 2.5
m by ground-truth-verified geometry. Every earlier "kill" was an F-14
phantom (believed 2.2 m, actually 11.8–12.1 m).

Same seed → same enemy choices → kills 0.4 s apart in two independent
simulators. That's the common-random-numbers property the optimizer
needs: parameter candidates compared on the same enemy, not on luck.
(Trajectories are not bit-identical — DDS and scheduling timing still
vary — but the scenario is.)

Staggering the two starts by 20 s removed the startup stall seen in §17
(0 overruns in both, vs one 320 ms stall with simultaneous starts).

### Tidbit — a mislabelled column nearly started a false investigation

`analyze_telemetry.py` showed the killed enemy with "alt 29.96 m" and
"dist moved 0.05 m" — which read as "hovered at 30 m and never moved".
In fact "alt" was always the MAX altitude (its post-kill RTL climb) and
"dist moved" was NET start→end displacement (RTL brought it home). The
enemy actually flew 139 m. Columns relabelled `max alt` / `net disp`,
and `path` (distance actually flown) added.

## 19. 2026-09-21 — Scripted engagements and the campaign runner

User approved both. All harness; no flight code touched.

### The pieces

| file | job |
|---|---|
| `make_config.py` | base config + `key=value` overrides → trial YAML, validated by `swarm_config.load()` (typo'd or §2-frozen keys abort before anything starts — tested: `rho_kill=3.0` and `rho_enage=70` both refused) |
| `run_trial.sh` | `--enemy-spawn E,N`, `--set key=value`, `--stop-on-kill GRACE`; writes `trial_result.json`; `NODE_DIED_EARLY` marker |
| `scenarios.py` / `.yaml` | scripted-engagement library: enemy spawn by range/bearing from the swarm centroid |
| `trial_summary.py` | run dir → status (OK / FLIGHT_FAIL / INVALID_SIM / INCOMPLETE), events, engagement geometry, ground-truth kill check |
| `campaign.py` | queue over K isolated stacks: validate-all-first, staggered starts, retry simulator faults only, append-only resumable manifest, timeout, Ctrl-C, `show`, `resummarize` |
| `run_isolated.sh` | + per-slot `flock` (taken *before* the stack dir is wiped) and `unshare --kill-child` |

A scenario is just `enemy_spawn` (a config key, not §2-frozen) plus
`--seed` — enemy behaviour and flight code untouched.

### Bug found before it bit: unshare ignores SIGTERM

The runner's timeout/Ctrl-C path first sent SIGTERM to the `unshare`
process. In `--fork` mode unshare *blocks* SIGINT and SIGTERM while it
waits for its child — verified on a live stack: still alive 2 s after
SIGTERM. SIGKILL instead fires `--kill-child` (PDEATHSIG on the
namespace's PID 1) → the kernel kills everything inside: 0 strays, slot
lock released.

### Calibration round 1 — `calib_scenarios` (4 stacks, 9 trials)

All 9 valid — **4 concurrent stacks caused no IMU starvation**, and host
CPU was only 39 % median / 59 % peak of 28 threads (lower than the
5-cores-per-stack estimate). 5 genuine kills (closest drone 0.40–2.32 m).

**Scenario design flaw exposed.** The first library placed the enemy at
60 m — inside `rho_engage` (80 m). The summary showed `first_engage =
1.0 s`: the swarm "engaged" while still **on the ground**. Detection,
camera confirm and cueing — parameter blocks 1–2 — were never exercised
in flight, and any θ with `rho_engage < 60` would have silently turned
the scenario into a different one. **Redesigned:** enemy at 110 m,
beyond the 100 m sensor range (asserted in code); its wander targets are
always near the patrol, so it always comes inbound and is detected in
flight for every θ. The summary now warns whenever engagement begins
before takeoff.

**First look at a SPEC §3 symptom on correct geometry.** Default
scenario, seed 1: **6 engagements, 5 disengagements in ~60 s, no kill.**
The swarm engages, the enemy flees at 10 m/s (= swarm v_max, so a tail
chase cannot close), the swarm gives up within 3–10 s, re-engages. The
engage/disengage flapping SPEC §3 describes is real, not an F-14
artefact. Noted — not tuned.

### The summarizer was wrong twice, in opposite directions

It counted tracebacks and subtracted known shutdown patterns.
- `ring60_b270` was marked FLIGHT_FAIL for a genuine kill: a *third*
  rclpy teardown race (`rcl_shutdown already called` — SIGTERM's handler
  shuts the context down, then `main()` calls `rclpy.shutdown()` again).
- Switching to judging each traceback by its **final line** then flipped
  `ring60_b090` to FLIGHT_FAIL: a *fourth* race (`Failed to publish:
  publisher's context is invalid` — a timer callback mid-publish as the
  context died), which the blind count had excused by coincidence.

Both are teardown artefacts. But discovering them one at a time is the
warning: a growing pattern list could one day excuse a real crash. So
detection is now **structural** — `run_trial.sh` writes
`NODE_DIED_EARLY` whenever a node exits before the trial ends, and that
is FLIGHT_FAIL whatever the traceback says; the patterns only excuse
exceptions at teardown. `campaign.py resummarize` re-judges a finished
campaign with an improved summarizer — append-only, each changed
verdict a new record with `reclassified_from`.

**Tidbit.** `pkill -f "active_stacks="` killed its own shell again — the
§13 lesson, re-learned in the same session it was written down. Samplers
now live in script files, so their command line never contains their
own pattern.

### Round 2 — enemy at 110 m (`calib_ring110`, 5 stacks)

Engagement now always starts **in flight**: 18–36 s after the nodes
start, at 82–87 m (≈ `rho_engage` + confirm delay), enemy inbound
(aspect 6–52°). Approach bearing is only roughly controlled — the enemy
wanders toward its seeded target and the swarm is moving on patrol —
but it is reproducible per seed and measured per trial. 4 genuine kills
in 9 (27–102 s). One FLIGHT_FAIL: px4_1 attitude failure in b000 —
which turned out to be a mid-air collision with px4_4.

### Estimates can't referee a collision — so Gazebo does

Minimum inter-drone separation from the estimates came out under 1 m in
nearly every trial, yet only one trial had an attitude failure. Either
near-collisions were everywhere, or the metric lied. New
`record_groundtruth.py` subscribes to Gazebo's own `/world/<w>/pose/info`
(gz.transport13 Python bindings) and logs every vehicle's true pose at
10 Hz, inside each stack. Measured on `runs/gt_test`: estimate bias is
tiny (~0.1 m), pairwise separation error median **5 cm** — but up to
**1.8 m** (p95 0.55 m) in fast manoeuvres, the estimate lagging truth
~0.15 s at 10 m/s. Good enough for engagement geometry; useless for "was
0.7 m a near miss?". `trial_summary.py` now uses ground truth for every
world-frame quantity when recorded, and only asserts decimetre verdicts
on truth.

### F-17 — the swarm collides with itself (ground truth)

Repeating round 2 with ground truth (`calib_ring110_gt`): **8 of 9
trials had bodies in contact** (0.14–0.49 m, collision box 0.354 m), the
ninth a 0.73 m near miss. The first measured case showed the signature
plainly: closing at ~7 m/s to 0.30 m, rebounding apart at 12 m/s, both
drones knocked down 1+ m — and **PX4 reported nothing**, because neither
exceeded 60° of tilt. Most collisions are invisible to flight-health
checks. They are now FLIGHT_FAIL (`CONTACT_M = 0.5`).

Two transitions: a **patrol turn** (three trials, identical timing —
px4_3 trailing 5 m behind px4_0 closes 4.8 → 0.5 m in 1.5 s after the
waypoint advance) and **engagement onset** (role reassignment). A
plausible mechanism is in DECISIONS F-17 — flagged as a hypothesis. The
avoidance gains are §7 items, so this is the user's decision, and it
gates the campaign: with collisions as a hard constraint, almost no θ
at default avoidance settings is feasible.

**Capacity, measured:** 4 stacks — 0 invalid of 9; 5 stacks — 2 invalid
of 20 attempts (an RTF sag to 0.895, and 2 accel timeouts), although the
host was only ~60 % busy. The retry absorbed both, as designed. **4
stacks is the default.**

**Tidbit — the retry path earned its keep on day one.** Two of the
round-2-with-truth trials came back INVALID_SIM on attempt 1 and were
rerun automatically; without classification they would have entered
the dataset as ordinary results from a starved simulator.

## 20. 2026-09-21 — F-17: collisions vs N, and fixes tested in a sandbox

**User's framing (the better one):** collisions seemed fine at N=4 and
started at N=5 — so the geometry probably doesn't scale with N. Fix the
formation *and the spawn layout* so they depend on N and every drone has
room. And, as N grows, avoidance itself becomes a burden that can crowd
out neutralisation — so avoidance burden must be one of the variables
that decides the best N (DECISIONS, 2026-09-21).

### Baseline, ground truth, default parameters (4 bearings x seed 1 per N)

| N | trials with contact | contact episodes (patrol / engaged) | kills | time inside rho_safe | avoidance effort |
|---|---|---|---|---|---|
| 3 | 1/4 | 0 / 1 | 1/4 | 1.9 % | 0.25 % v_max |
| 4 | 1/4 | 0 / 1 | 1/4 | 10.3 % | 1.3 % |
| 5 | 4/4 | 1 / 7 | 1/4 | 15.4 % | 2.6 % |
| 6 | 4/4 | 0 / 5 | 4/4 | 15.4 % | 3.1 % |
| 8 | 4/4 | 0 / 18 | 1/4 | 18.3 % | 3.2 % |

The user was right about the shape — a step at N=5, then worse with N,
and N=8 kills *less* than N=6 while spending more on avoidance — but
small swarms are not immune, and **the patrol formation is not where
most collisions happen: 32 of 33 contact episodes were during
engagement.**

### What the code does with N (read + replayed offline)

- **Patrol ring:** fixed radius `formation_d` = 5 m for every N, so the
  neighbour gap shrinks: 8.7 m (N=3) → 5.9 (N=5) → 3.8 (N=8) → 3.1 m
  (N=10). The spawn layout is a square grid unrelated to the ring, so
  every drone reshuffles on release.
- **The formation never forms:** the ring is centred 75 % of the way to
  the next waypoint (25–35 m ahead); drones chase it at v_max and its
  shape barely constrains relative positions. Offline replay of
  `calculate_dynamic_formation` on ground truth at the N=5 patrol
  collision: two drones in tandem 5 m apart; at the waypoint turn both
  sent along ~the same bearing; the slot assignment **flipped 3 times in
  1.5 s** on near-ties; contact.
- **Engagement roles scale badly:** N−1 attackers = 1 main + ≤2 wings +
  the rest **fakers** (first faker at N=5) that pure-pursue the enemy with
  a wobble; in high-risk mode N−4 **supports all sent to one midpoint**
  (N≥6). `ALPHA_FAKER` = 65° exists but fakers never use it.
- **Roles churn 16–30 times per drone per minute** (anchor and support
  score identically; sub-roles re-ranked by range every tick; wings'
  flanks re-sorted every tick, so they swap sides — and fly through
  each other — the instant their lateral order crosses).
- Contacts by roles, N=5–8: wing–wing, main–wing, support–support,
  faker–faker, faker–wing, support–anchor.

The common thread: **every discrete assignment is recomputed from
scratch each tick with no memory** (slots, roles, sub-roles, flanks),
and **target geometries don't reserve room per drone as N grows**
(ring spacing, stacked supports, uncoordinated fakers).

### Proposed fixes — flown in sandboxes, NOT in the flight code

`optimizer/sandbox/abc/`, `optimizer/sandbox/abce/` (full copies of
`try/` + harness). Every change is behaviour-neutral at its "off" value.

- **A (the user's request):** `formation_min_spacing` (6 m = 2·rho_safe).
  Ring radius `formation_radius(N) = max(formation_d, s / (2 sin(π/N)))`
  → 5.0 (N=3,4), 5.1 (5), 6.0 (6), 7.8 (8), 9.7 m (10). **Spawn on that
  same ring** with the same minimum gap — the swarm starts in formation.
- **B:** `formation_lookahead_max` (10 m) — ring stays near the swarm.
- **C:** `formation_hysteresis` (0.15) — keep the slot assignment unless
  the new one is 15 % cheaper.
- **E:** role / sub-role hysteresis (0.15), flank swap margin (3 m),
  supports spread on a ring (`formation_radius` again) around the
  midpoint. Unit-checked: main moves at 36 % closer, not 4 %; flanks
  hold through a 1 m crossing, swap at 6 m.

**Two harness bugs found on the way** — both from the sandbox living
under `/tmp`: the namespace's private `/tmp` hid the bind-mount source,
then the whole checkout. Bind-mount order fixed; `run_isolated.sh` now
refuses to run from under `/tmp`. Sandboxes moved to `optimizer/sandbox/`.

**Open: F-18.** One N=4 trial: px4_3 armed and PX4 logged "Takeoff
detected", but model and estimate stayed at ~0 m for 90 s. Cause open
(simulator dropping motor commands vs an arm/mode race), so not excused
as INVALID_SIM; 1 in ~50 trials so far.

### Results, round by round (ground truth; 4 bearings x seed 1 per N; 20 trials per build)

Contact = two swarm bodies < 0.5 m apart. "p/e" = patrol / engaged
contact episodes.

| build | N=3 | N=4 | N=5 | N=6 | N=8 |
|---|---|---|---|---|---|
| baseline — trials w/ contact (p/e) | 1/4 (0/1) | 1/4 (0/1) | 4/4 (1/7) | 4/4 (0/5) | 4/4 (0/18) |
| A+B+C | 2/4 (0/2) | 1/4 (0/2) | 3/4 (0/6) | 3/4 (1/7) | 4/4 (2/11) |
| A+B+C+E | 0/4 (0/0) | 2/4 (0/2) | 3/4 (0/4) | 3/4 (1/4) | 4/4 (3/3) |
| **VSE** (A + virtual-structure patrol + E) | **0/4** | **0/4** | 2/4 (0/9) | 2/4 (0/3) | 3/4 (0/8) |

Avoidance burden (time with a teammate inside rho_safe), baseline →
VSE: N=5 15.4 → 11.0 %, N=6 15.4 → 8.5 %, N=8 18.3 → 11.0 %.
Attitude failures at N=8: 5 → 0. Role churn: 2.7–17 → 1.4–8 per drone
per minute.

**What each round taught:**
- **A+B+C barely helped and added patrol contacts at N=6/8.** Offline
  replay: the formation ring still sat ~30 m away at release (the
  lookahead cap bounds distance *along* the patrol line; the swarm starts
  30 m *off* it); the first assignment was a mirror image of the spawn
  ring, so neighbours' paths converged; and hysteresis (C) then *held*
  that crossing assignment. Hysteresis stops flip-flop but can lock in a
  bad assignment — spacing alone can't make "each drone chases its own
  slot on a distant sliding ring" crossing-free.
- **E (stickiness) works as designed:** role churn down 2–6x,
  engagement contacts at N=8 18 → 3.
- **Virtual-structure patrol removes patrol contacts at every N.** The
  ring is centred on the swarm's own centroid (radius from
  formation_radius(N), same layout as the spawn ring), every drone gets
  ONE shared leader velocity capped at 0.8 v_max, plus a correction
  toward its fixed offset. The ring is symmetric, so the corrections
  cancel in the centroid: relative to it each drone flies straight at its
  own slot, and a minimum-distance matching of straight paths never
  crosses. Assignment solved once on entering patrol, then held.

**Still open: engagement contacts at N ≥ 5.** Remaining pairs involve
the anchor (it keeps flying the patrol line through the fight), fakers
(uncoordinated pure pursuit), and wings. All happened *with repulsion
active* — the law acts only inside 3 m, weakly, after saturation and
before a 0.8 m/s-per-tick slew limit, while two drones closing at 7 m/s
need ~5–6 m to stop. Next candidate: **F, a closing-speed guard** —
stopping-distance based, applied last, acting only when a pair is inside
its stopping distance *and* closing (so it costs nothing otherwise — the
user's avoidance-burden concern). §7 repulsion gains untouched.

**Caveat on the numbers:** 4 trials per cell. The zero-patrol-contact
result (0 of 20 vs 1–3 per build before) and the N=8 changes are large;
differences of 1–2 episodes elsewhere are noise until more seeds run.

### Round F — the closing-speed guard (VSEF)

| N | baseline (trials w/ contact, episodes) | VSE | **VSEF** |
|---|---|---|---|
| 3 | 1/4 (1) | 0/4 (0) | **0/4 (0)** |
| 4 | 1/4 (1) | 0/4 (0) | 1/4 (1) |
| 5 | 4/4 (8) | 2/4 (9) | **1/4 (1)** |
| 6 | 4/4 (5) | 2/4 (3) | **0/3 (0)** |
| 8 | 4/4 (18) | 3/4 (8) | 2/3 (3) |

Attitude failures across all N: 9 (baseline) → **0**. The guard acts
10–17 times per drone-minute (~2–3 % of control ticks) — it costs
little when no collision is coming. Remaining contacts are all engaged
(wing–wing, anchor–wing, wing–main, faker–faker, wing–faker), with the
guard very active in those trials: its stopping-distance assumptions
(a_brake 6 m/s², tau 0.3 s) are probably optimistic for PX4's actual
velocity response. **Those three guard parameters are exactly what the
optimizer should search**, with contact as a hard constraint and
avoidance burden as an objective.

**Kills — a possible cost, not yet resolved:** 5 of 18 valid trials
with the guard vs 8 of 20 at baseline. Within noise at this sample
size, but it is the effect the user warned about (the guard slows
teammates converging near the enemy, where kills happen). Needs more
seeds before any claim either way.

**Capacity lesson:** 3–4 concurrent stacks of N=8 (9 vehicles each)
sagged gz RTF to 0.37–0.94; the runner correctly retried and two trials
stayed INVALID_SIM after all retries. The limit is vehicles in flight,
not stacks — `campaign.py` now schedules by a **vehicle budget**
(default 24, the load measured clean).

## 21. 2026-09-21 — F-17 fix applied

User approved; validation trials deferred ("we will do the trials later").
Applied `patches/0004-F17-collision-fixes.patch` with `patch -p0` after a
dry run; originals backed up to `patches/backup_pre_0004/`. Verified the
five files byte-identical to the flown sandbox build, then relabelled the
in-code markers PROPOSED → `CHANGE 2026-09-21 (F-17, approved by user)`
and regenerated the patch to match. §6.1, §6.2 and the control-loop
smoke test pass.

**Knock-on effects to know about:**
- **Spawn layout changed** (the user's request): N=5 now spawns on a
  5.1 m ring (`swarm_config.py --shell`), not a grid. `readME.txt`'s
  manual workflow must take its poses from that command.
- `scenarios.yaml` was deliberately **not** regenerated: its enemy spawns
  were computed from the old grid centroid (−1, −0.5); the ring's is the
  origin. Keeping the file keeps every campaign so far comparable; the
  ~1 m difference is irrelevant at 110 m.
- `sandbox/` stays until the validation trials run — it holds the
  per-build evidence.

## 22. 2026-09-22 — Phase 3: metrics and cost function

User: "lets try to complete phase 3 today". Two approvals asked first and
given: (1) ONE log-line change in the swarm node so an abort's cause is on
record; (2) 1–2 check trials (not the validation campaign).

### What was built (all offline, from files a trial already writes)
- **`metrics.py`** — every trial resampled onto one 10 Hz grid (ground
  truth preferred), then eight metric families: modes (switches, dwell,
  flaps, exit cause), encirclement, formation, transition, recovery,
  resource, spacing, yaw. Each block's comment defines exactly what it
  measures. Runs inside `trial_summary.py` (result under `metrics`),
  isolated so a metrics bug can never change a verdict.
- **`cost.py` + `cost_weights.yaml`** — every term a badness in [0, 1],
  grouped (capability / quality / avoidance / recoverability / resource),
  scalar cost = weighted mean; FLIGHT_FAIL = 1.5 (above any soft cost);
  INVALID_SIM etc. not scored. Pareto vector = the four group scores.
  Per-configuration mean ± SE across scenarios/seeds — the number
  Phase 4 will minimise. Weights PROVISIONAL until Phase 6.
- **`test_metrics.py`** — known-answer tests: helpers (tail chase ⇒ 340°,
  even ring ⇒ 360/m, perfect ring ⇒ 0 m…) and a synthetic trial whose
  every headline number is known in advance, plus cost invariants.
- **Harness**: `record_trial.py` now also writes `setpoints.csv` (every
  TrajectorySetpoint the nodes send PX4 — nothing recorded the swarm's
  actual commands before); `run_trial.sh` writes `config_full.json` (ALL
  parameters, not just overrides); `campaign.py` manifest records carry a
  Phase 3 headline.
- **Flight code** (approved; `patches/0005`): the `Engaging` and
  `Disengaged` log lines now carry `cause=` and the risk_trail / futility
  / range values. Logging only; prefixes unchanged so every parser still
  matches. Smoke test passes.

### The encirclement measure — why centroid offset
The README physics note: equal, frozen speeds; the enemy flees at
`min(1.5·|p_e − centroid|, v_max)` away from the centroid of ALL swarm
drones. So the cornering quantity is literally that vector. Its
magnitude (`escape`) saturates whenever the centroid is > 6.7 m off —
i.e. almost always — so it cannot rank near-misses. The scale-free
**centroid offset** `|p_e − c| / mean|p_e − p_i|` ∈ [0, 1] (triangle
inequality) can: 0 = enemy at the centroid (no escape direction), 1 =
every drone on one side. Alongside it: the largest angular gap between
attacker bearings (< 180° ⇔ enemy inside the attackers' hull), and the
geometry at the **15 m line** (the tick the enemy starts fleeing).

### Bugs caught while building (each would have skewed a metric)
1. **Patrol formation looked 3R wide on flapping trials** — the re-forming
   period after each abort was counted as patrol. Recovery windows are now
   excluded from formation stats (they are what `recovery` scores).
2. **One leaked tick per window, carrying 30–43 m errors** — off-by-one
   at the end of censored recovery windows, and an open engagement not
   owning the final tick. Found because max ≫ p95.
3. **9 m route "spikes" at every waypoint** — the swarm switches legs
   10 m early (`waypoint_advance_dist`) and cuts the corner; projection on
   the new leg clamps at the waypoint. Cross-track is now to the nearer of
   the current and previous legs.
4. **Reference patrol speed read 4.6 m/s, not 8** — a progress-rate fit
   over the first seconds, while the swarm flies ACROSS to the first leg.
   Now the median centroid speed after 3 s of settling.
5. **Progress lost measured from the wrong tick** — the undisturbed-patrol
   reference started at the engagement tick itself; now the last patrol
   tick before it. Caught by the synthetic test (28.7 vs 32 m).
6. **The optimizer's cheapest strategy would have been to do nothing.** A
   swarm that never engages scored resource = recoverability = 0 and cost
   ~0.5, beating every swarm that tried (~0.7). Now: enemy within sensor
   range + no engagement ⇒ worst score on capability, resource and
   recoverability. Pinned by a test.

### What the metrics say about the F-17 build (20 sandbox trials)
- Patrol formation is excellent: ring error ≤ 0.3 m at N ≤ 6 (≤ 3.7 m
  max at N = 8); route error ≤ 3 m once joined.
- **No encirclement at all.** Mean attacker gap ~340°, enclosed 0 %,
  centroid offset ~0.99, also at the 15 m line. Every approach is from
  one side — a tail chase at equal speed.
- **Every engagement aborts after 6–9 s** (5–7 per trial) by an internal
  test, and the swarm never re-forms before re-engaging (recovery
  censored in every abort; ~8–11 s of patrol lost each).
- The check trials' new log line names the cause (see below).

### The two check trials (`campaigns/phase3_check.yaml`)
N=5 ring110_b090 and N=3 ring110_b000, seed 1 — same geometry as two
sandbox trials. Both OK (the N=3 first attempt was INVALID_SIM, one accel
timeout; the runner retried it). `setpoints.csv` (5.4k rows) and
`config_full.json` present; metrics read `config_source:
config_full.json`. Findings:

1. **Abort causes: 10 futility, 2 risk_trail** (of 12). I had inferred
   risk_trail from the 6–9 s dwell — wrong; retracted in DECISIONS. The
   futility term is pinned at 0.5 beyond 60 m, so at engagement ranges it
   flips on whether the enemy heads slightly toward or slightly away, and
   `futility_enter == futility_exit == 0.7` leaves no dead-band. Four
   engagements began at exactly 0.700. (SPEC §3.2 — not tuned.)
2. **F-19: camera cueing points the camera AWAY from the enemy.** ENU yaw
   rate published as NED `yawspeed` — sign inverted. While cued, 92–94 %
   of the time the camera faced 150–180° away; never within 15°. Found
   only because the recorder now captures commands. Fix proposed (one
   line), awaiting approval. Added `cue_point_err_deg` /
   `cue_on_target_frac` / `cue_facing_away_frac` metrics and a
   `yaw_pointing` cost term so the fix can be verified directly.
3. **PX4's velocity response lags the command ~0.6 s.** My first tracking
   error (~3 m/s) was mostly that lag; now fitted per trial (`cmd_lag_s`)
   and errors taken against the lagged command: 0.8–0.9 m/s overall, and
   **no derailment while yawing** (cued − uncued = −0.05 m/s).
4. Cost: 0.70 (N=5), 0.67 (N=3) — capability 0.99 (no encirclement),
   flapping maxed, formation 0.01.

## 23. 2026-09-22 — F-19 fixed and verified

User: "yes apply the F-19 fix and run a check trial". One line in the
publish block — `traj_msg.yawspeed = -float(yaw_rate_cmds.get(i, 0.0))`
— with the reasoning inline (`CHANGE 2026-09-22 (F-19, approved by
user)`); `patches/0006`, original in `patches/backup_pre_0006/`. Smoke
test passes. No metric change needed: the yaw metrics use |yawspeed|,
never its sign.

Check trial `campaigns/f19_check.yaml` — N=5, ring110_b090, seed 1, the
same as `phase3_check/n5_b090` before the fix. OK, min separation 1.20 m.
While cued: camera within 15° of the enemy **0 % → 92.4 %**, facing away
**91.7 % → 0.4 %**, mean pointing error **169° → 6.6°**, commands at
omega_max 100 % → 6 % (they now settle once aligned). Derailment still
nil. Everything else matched the pre-fix trial almost exactly (engage
22.6 vs 22.7 s; same 7 engagements and abort causes) — the fix changed
the yaw and nothing else, and seeding makes that visible.

**Tidbit:** why a sign error PINS the camera rather than spinning it.
With the sign inverted the error obeys ė = +k·e: aligned (e = 0) is
unstable, and at e = ±π the wrap flips the command's sign each time e
crosses, so the camera chatters around "facing directly away" — a stable
equilibrium. Hence 100 % saturation with little net rotation, which is
what gave it away in the first place.

## 24. 2026-09-22 — Validation campaign v1 (Phase 6 §6.3 + F-17 validation + SPEC §3 re-observation)

User: "go ahead with the validation campaign". `campaigns/validation_v1.yaml`:
production defaults on the current code (F-17, patch 0005 logging, F-19),
N ∈ {3,4,5,6,8} × 8 bearings (ring110) × seeds {1,2} = 80 trials, 4 stacks,
~75 min. All 80 resolved (15 retries of simulator faults, 0 unresolved).
Full tables: `results/validation_v1_report.txt` (`campaign_report.py`, new).

| N | OK | FLIGHT_FAIL | kills | trials with contact | cost ± se |
|---|---|---|---|---|---|
| 3 | 15 | 1 | 4 | 1 | 0.613 ± 0.062 |
| 4 | 14 | 2 | 4 | 2 | 0.707 ± 0.079 |
| 5 | 13 | 3 | 3 | 3 | 0.785 ± 0.090 |
| 6 | 15 | 1 | 8 | 1 | 0.636 ± 0.060 |
| 8 | 9 | 7 | 7 | 7 | 1.001 ± 0.114 |

**§6.3 gate — passes at every N** on its criteria: 0 node exceptions,
0 control-loop overruns in flight, 0 swarm PX4 failsafes, 0 enemy
failsafes without a kill, 0 NaN/inf in 398k telemetry rows, loop p95
≤ 11.3 ms (N=8) of 100. Two caveats, stated rather than hidden:
- **One startup overrun (265–340 ms) in 25 of 80 trials**, 0.4–3 s after
  node start, seconds before arming. Not the loop's computation (first
  tick offline: 1.4 ms); most likely the first publishes blocking on DDS
  discovery. Harmless to flight; not investigated further.
- "Exploding" telemetry exists only for drones wrecked by a collision
  (px4_2 in n6_b090_s2: estimate 337 m/s, flung to 21 m).

**F-17 validation.** **0 patrol contacts in 80 trials** — the patrol fix
holds. Engagement contacts remain in 14 of 80 (17.5 %; sandbox 4/18,
pre-fix 14/20): 1, 2, 3, 1, 7 of 16 at N = 3, 4, 5, 6, 8. **N = 8 is not
safe at default parameters (44 % of trials).** Contact pairs are mostly
attacker–attacker (wing–wing 9 of 17), 4 at the kill moment (N = 8, drones
converging on the enemy). Avoidance gains are §7 items; guidance/role
selection is parameter block 3 — both for Phase 4 / the user, not fixed ad hoc.

**SPEC §3 re-observation — symptoms confirmed at every N.** ~5
engagements per trial, 6–7 s dwell, 3–4 re-engagements within 5 s of an
abort, the swarm re-forms after only 1–3 % of aborts. Causes: futility 236,
risk_trail 130 (N = 8: equal). And the sharpest single finding:
**9 of the 26 kills came 0.1–1.0 s AFTER a risk_trail abort** — futility
was low (0.13–0.37, i.e. the engagement looked good), but after 6–9 s of
pursuit the drones were > 53 m from where the engagement began, so
risk_trail crossed 0.85 and the swarm gave up; the kill landed only
because drones were already within 2 m. risk_trail as defined measures
distance travelled, which every successful pursuit accumulates — it
aborts engagements at the moment of success. (Cf. SPEC §3.2.)

**Geometry.** No encirclement at any N (centroid offset 0.99, enclosed 0 %,
also at the 15 m line). Kills: 26 (25 verified; 1 unverifiable, below),
16 inside engagements, 10 after the swarm had just aborted.

**Yaw after F-19.** Camera on target 83–88 % of cued time at every N,
facing away < 1 %, derailment nil. 36 cues below hold altitude, ALL in
collision trials: the flight-phase gate latches "airborne" once, so a
drone knocked down by a collision can still be cued (minor; noted).

### F-20 (harness) — ground truth can stop mid-trial
n6_b090_s2/a2: 2.5 s after a collision, Gazebo data stopped reaching BOTH
harness samplers (ground truth at 27.6 s, gz stats) while PX4 flew on to
the end — exactly when the wrecked drone's estimate exploded (physics
instability in the collided model is the likely trigger). Its kill at
74.6 s could not be verified. 1 of 94 attempts. **Guard added**
(`trial_summary.py`): ground truth ending > 5 s before the swarm node is
flagged; such a trial is INVALID_SIM (retried) unless a real failure was
seen first. Resummarized all 80: only that trial is flagged (kept
FLIGHT_FAIL: its collision is before the gap).

### Cost calibration (Phase 3's last item) — done
Rule: keep a provisional scale unless the defaults' p95 exceeds 80 % of
it; then scale = 1.25 × p95. Changed: time_to_kill 60 → 70, flapping
4 → 10, tortuosity 1.0 → 1.7, guard_rate 0.5 → 0.6. Group weights stay
judgement. Recorded in `cost_weights.yaml`.

## 25. 2026-09-24 — Optuna installed; collision + risk_trail decisions; futility finding

- **Optuna 5.0.0** installed by the user (`pip --user -c` constraints file
  holding numpy 1.26.4 — a bare install could pull numpy 2.x and break ROS
  Humble). `rclpy`/`px4_msgs` import after sourcing `~/uav_ws/install`.
- **Collisions:** guard + avoidance gains never searched (user: inherited
  mission properties). Investigate cause; collisions vs N is a result.
- **risk_trail quantified** (ground truth + swarm_node.log, scratchpad
  `rt.py`): 129 aborts, nearest drone median 10.8 m from the enemy, 86 %
  within 20 m; median engage range 70.5 m vs a 53.25 m tether.
  **Redefined by the user** → band 15–100 m, /85 (patch 0007, backup in
  `patches/backup_pre_0007/`). Checked offline: 53.25 m → 0.45,
  57.5 → 0.5, 87.25 → 0.85, 100 → 1.0. Not yet flown.
- **Insight — futility is a ~36 m range trigger in disguise.** Predicted
  from the formula (flee law ⇒ heading term ≈ 1 ⇒ 0.5·d/60 + 0.4 > 0.7 at
  d > 36 m), then confirmed: centroid distance at 235 futility aborts has
  median 35.6 m, p10 34.9 m. A prediction from the code matched to within
  a metre, which is the kind of confirmation this project's earlier wrong
  root-causes lacked.
- **Dead config keys:** `dp_switch_enter/exit` are never read; 0.5 is
  hardcoded in `decision_movement()` and `_team_composition()`.

## 26. 2026-09-24 — Engagement rework: futility, PP/DP on range, wing blocking (patch 0008)

Approved by the user item by item (DECISIONS 2026-09-24). Plus a standing
constraint: tactics must not be built on the SITL enemy's law.

- **Futility** — progress term (nearest-drone gap closing rate over 2 s)
  replaces the heading term; dist scale 100; dead-band 0.7/0.8. Offline:
  at 60 m, closing 2 m/s → 0.27, constant → 0.50, opening 2 m/s → 0.73.
- **PP/DP** on nearest-attacker range (DP > 30 m, PP < 20 m, latched per
  engagement). The `dp_switch_*` keys had never been read.
- **Dead-key audit** (config keys no flight file reads): dp_switch_*,
  alpha_wing/faker_deg, cutoff_radius_*, formation_margin,
  staging_speed_frac. A Phase 4 search over them would have measured
  noise. Only dp_switch fixed (approved); rest raised with the user.
- **Why the wings never blocked anything** — cordon/cutoff slots sit
  ±30° either side of the enemy's VELOCITY at ≤ 12 m: ahead of a fleeing
  enemy, unreachable for an equal-speed pursuer; all attackers stay on
  one side.
- **Wing blocking** — evenly spaced stations (min largest bearing gap),
  tangent+arc routing outside the standoff, intercept closing (observed
  velocity), fakers hold during positioning.
- **Kinematic proxy was used to debug, not to judge** (scratchpad
  `kin.py`, three different enemy laws). It found three design bugs
  before any sim time was spent: (1) wings flew radially in then orbited
  → positioning always hit the timeout → tangent routing; (2) pure-pursuit
  closing cannot catch an equal-speed runner → intercept aim; (3) at N=8
  the fakers' feints set the enemy running before the ring formed →
  fakers hold. Proxy tally after fixes: block 8/9 vs cordon 2/9 — a
  screening number only.
- **Bug found in the first real trial (my code): standoff overshoot.**
  n8_b000_block closed with reason `enemy_fast` in every engagement.
  Ground truth: six drones arrived at the 20 m standoff at v_max and
  overshot to 13–15 m (the station gain brakes only within ~7 m; PX4
  lags ~0.6 s) — inside the enemy's reaction radius, so it bolted before
  the ring formed. The kinematic proxy could not show this: it has no
  lag and its drones stop instantly. Fix: cap the INWARD radial speed so
  v·0.6 + v²/(2·a) ≤ r − R (`block_brake_accel` 3 m/s², searchable).
  Campaign stopped (no stray processes), partial run kept as
  `runs/campaigns/rework_check_partial_pre_brake/`, restarted clean.
- Proxy caveat carried forward: with blocking, risk_trail at kill is
  0.88–0.91 for a centroid-fleeing enemy (going round to the far side
  adds travel) — above the 0.85 abort. Watch for it in the real run.
- **Result (rework_check, 32 trials + retries, all resolved; seed 1, 8 bearings):**

| N | arm | OK/8 | contact trials | kills | median engage→kill | enclosed frac | mean attacker gap | closest approach (median) | aborts |
|---|---|---|---|---|---|---|---|---|---|
| 5 | baseline (validation_v1 s1) | 6 | 2 | 1 | 32.5 s | 0.00 | 344° | 5.35 m | futility 25, risk_trail 16 |
| 5 | rework + cordon wings | 8 | 0 | 0 | — | 0.00 | 339° | 6.75 m | risk_trail 15, futility 2 |
| 5 | rework + wing blocking | 7 | 0* | 2 | 16.1 s | 0.17 | 287° | 4.6 m | risk_trail 15 |
| 8 | baseline (validation_v1 s1) | 4 | 4 | 4 | 40.7 s | 0.00 | 340° | 3.05 m | futility 18, risk_trail 17 |
| 8 | rework + cordon wings | 7 | 1 | 0 | — | 0.00 | 338° | 6.8 m | risk_trail 15, futility 3 |
| 8 | rework + wing blocking | 6 | 2 | 4 | 18.7 s | 0.30 | 260° | 2.2 m | risk_trail 11 |

\* the one N=5 blocking FLIGHT_FAIL is the killing drone striking the enemy at 0.44 m (enemy attitude failure), not a swarm–swarm contact.

  Read: (1) the futility fix works — futility aborts 25→2 (N=5), 18→3
  (N=8). (2) Wing blocking produces the first encirclement in any run
  (enclosed 17–30 % of engaged time vs 0) and faster kills (16–19 s vs
  33–41 s), with fewer swarm contacts than baseline. (3) With the OLD
  cordon wings the rework gets **0 kills and never closer than 5.3 m**.
  Hypothesis (not confirmed): the range switch now hands the last 20 m
  to PP, whose staging gate (`formation_margin` 1.05, documented in the
  code as "too tight: never ready") holds attackers at their cordon
  slots; before, DP took over late and finished. formation_margin is
  one of the dead keys being wired, so the search can move it.
  (4) risk_trail is now the dominant abort in every arm; positioning
  mostly ends by timeout / enemy_fast (in_place 1 of 25). 8 trials per
  arm: kill counts are small-sample.
- Real check: `campaigns/rework_check.yaml`, 32 trials (N 5/8 × 8 bearings
  × {cordon, block}), seed 1 = validation_v1 baseline.

## 27. 2026-09-24 — Dead keys wired, enemy types, Phase 4 driver

- **Dead config keys wired** (patch 0009; user: "connect them if … we
  would be optimizing it"). alpha_wing/faker_deg, cutoff_radius_*,
  formation_margin, staging_speed_frac now reach the code. Proof of
  neutrality: the kinematic proxy's output is byte-identical before and
  after at defaults (md5 match); with changed values it differs (cordon
  2/9 → 6/9 kills with a looser formation_margin etc. — consistent with
  the §26 hypothesis that the PP staging gate stalls the old cordon).
- **Enemy types** go1 oblivious / go3 flee-nearest / go4 lure-and-juke
  (`enemy_variants.py` subclasses go2's node; go2 untouched). Selector
  `--enemy X` / `enemy: X`. User: 2–3 working types is enough for now
  (deadline). Probe (`campaigns/enemy_probe.yaml`, 1 trial each): all
  flew; go1 wander only (kill 32.5 s); go3 flee 5 status windows; go4
  7 jukes, chaser drawn 21–29 m from its team; kill 62.8 s.
  Bug caught offline in go4 before flying: lure direction = 50/50 blend of
  "away from team" and "away from chaser" cancelled to zero when they
  were opposite (enemy stopped); now never toward the chaser and
  sideways when sandwiched.
- **optimize.py** — block-coordinate TPE, SQLite + state file. Tested
  with a fake evaluator: interrupted at batch 7, resumed, converged to
  the fake optimum. Bug found by that test: a crash in the batch holding
  the enqueued incumbent lost its tag, so that block had no measured
  incumbent; re-enqueue now keeps the tag.
- **Smoke search started, then stopped at the user's request (end of
  day).** Bug exposed by the stop: the campaign returned normally on
  SIGTERM, optimize.py scored the batch as FAIL and launched the next
  batch, whose stack was orphaned when the driver died (unshare ignores
  SIGTERM by design — needed SIGKILL on the unshare PID, as
  campaign._kill does). Fixed: evaluate_batch raises KeyboardInterrupt
  when any trial is INTERRUPTED or missing, leaving Optuna trials
  RUNNING for the resume path. Machine left clean (no sim processes).
  Aborted smoke data kept in `runs/_aborted_smoke_20260924/`, not used.

## 28. 2026-09-28 — Smoke search passed; collision noise; harness fix; explainer PDF

User: keep the full search plan ("the 10 day line is a round off"); keep the
enemy mix; one enemy per trial (already the case — N swarm + 1 enemy).

- **Smoke search, block 1 (yaw):** 2 candidates × 8 trials, 16/16 OK, 0
  retries, 10.9 min (≈ 5.5 min / candidate). Scores 0.408 (incumbent) vs
  0.406; campaign dir, state file, Optuna DB, `show` all correct.
- **Stop/resume on the real stack (block 2, hysteresis):** SIGINT to the
  driver after 3 trials → running trials INTERRUPTED, driver exits, no next
  batch, 0 strays (the 2026-09-24 fix holds). Rerun → same batch dir, "2
  already final", rest flown, both scored 8/8. 3 INVALID_SIM retries (RTF
  sag 0.81–0.93, one IMU starvation), all recovered.
- **Finding — one collision dominates a candidate's score.** The yaw winner
  (7b6b97c368) was re-flown as the hysteresis incumbent: same params, same
  8 scenarios. 0.406 first, 0.574 second. 7 of 8 trials repeated closely
  (0.522→0.516, 0.438→0.438, 0.463→0.457, …); b270 collided the second time
  (px4_0–px4_4 0.33 m, FLIGHT_FAIL = 1.5) and not the first. CRN makes
  trials nearly repeatable, but a close pass becoming a contact is not;
  one contact moves an 8-trial mean by ≈ 0.14. Both smoke blocks adopted
  their winner on differences (0.0014, 0.03) far inside that. **Raised
  with the user: confirm a block winner by re-flying it against the
  incumbent before adopting (+1 batch/block).** Not changed yet.
- **Harness bug (minor, not fixed — needs a yes):** an INTERRUPTED attempt
  counts toward the retry budget (campaign.py: attempt = len(history)+1;
  retry while attempt <= retries), so after a Ctrl-C a trial has fewer
  simulator-fault retries left.
- **Fixed (approved): run_trial.sh stray pattern** `code_enemy_go2` →
  `code_enemy_go[0-9]` so leftover go1/go3/go4 enemy nodes are caught.
  Checked: bash -n OK; matches go2/go4, not enemy_variants.py.
- **Explainer PDF** for the report: `docs/explainer/optimizer_explainer.pdf`
  (build.py; figures in docs/explainer/fig/ as PNG + PDF, Graphviz sources
  *.dot, charts.py). Smoke results in docs/explainer/smoke.json.
- Smoke data: runs/campaigns/opt/n5/*smoke*, runs/optuna/n5_joint_smoke.*
  (tagged; never mixed with real runs).
- **Later the same day — both fixes approved by the user and applied:**
  (1) `optimize.py` winner confirmation: if a block's best is not the
  incumbent, both are flown again together on the same 8 scenarios
  (campaign label `…_confirm`, resumable) and the winner is adopted only if
  it wins on the pooled 16 trials each; an unconfirmed winner is dropped
  (isolated mode: the block keeps its defaults). History records the first,
  repeat and pooled costs. Offline fake-evaluator test (30 % "collision"
  noise): confirmation ran in 4 of 25 batches; in one block the incumbent's
  unlucky first score (0.566) re-measured 0.426. (2) `campaign.py`:
  INTERRUPTED attempts no longer use the retry budget; checked directly on
  `_finish` (attempt 4 with 1 prior interruption retries; without, it
  does not). Budget now ≤ 100 candidates / ~9–10 h per N.
- `RUNBOOK.md` (new): step-by-step for running the searches. tmux was not
  installed — step 0.

## 29. 2026-09-28 — First N=5 start stopped: two scoring fixes; N=5 relaunched

First real N=5 batch (16:29) exposed two trials charged hard_fail (1.5) for
things that are not a parameter set's failure. User stopped it (Ctrl-C
landed 16:43:25; ~14 min lost) and approved both fixes ("fix both, go with a").

- **F-18 → INVALID_SIM.** b135: px4_3 armed, never left the ground (ground
  truth max −0.01 m). Start-up fault, before any searched parameter acts.
  `trial_summary.py`: if drones that armed but stayed < 1 m are the ONLY
  failure → INVALID_SIM (retried), `f18_grounded` recorded. Any other
  failure keeps FLIGHT_FAIL.
- **Drone lost at the intercept → OK + cost term (option a).** b090: px4_1
  made a verified kill at 0.32 m, struck the enemy, tilted > 70° and fell
  10 → 1.4 m in 3 s; PX4 "Attitude failure" → FLIGHT_FAIL, i.e. worse than no
  kill — the search would learn to avoid close kills. Now: swarm drone
  within INTERCEPT_M = 1.0 m (3-D ground truth) of the enemy from 2 s before
  to 3 s after a genuine kill → its attitude failure/failsafe and the
  enemy's attitude failure are excused (`intercept_contact`,
  `intercept_lost`). 1.0 m not 0.5: 10 Hz ground truth at ~10 m/s closing
  under-samples the minimum (rework_check n5_b135: sampled 0.505 m, enemy
  fell to the ground in 2 s). `cost.py`/`cost_weights.yaml`: new resource
  term `drone_lost_at_intercept` (weight 2; only scored with a kill, so
  "never engage" stays worst). Spot costs: clean kill 0.244, kill + lost
  drone 0.362, no kill 0.44.
- **Regression:** all 262 stored trials re-summarized; changes only where
  intended — the original F-18 case (collisions_vs_n n4_b270) → INVALID_SIM,
  rework_check n5_b135 → OK, the two opt trials; plus one INTERRUPTED
  attempt (irrelevant). validation_v1: no verdict changed. test_metrics ALL OK.
- **Also seen:** b270 (go2) collides px4_0–px4_4 at t ≈ 42 s in 4 of 6 flights
  (0.28–0.34 m) — repeatable geometry at that bearing, not luck. Real signal.
- Aborted start archived in `runs/_aborted_n5_20260928/` (not used).
- **N=5 relaunched 16:46 by Claude at the user's request** (user away):
  detached (`setsid nohup … systemd-inhibit`), log `runs/opt_n5.log`,
  NOT in tmux. Stop: `kill -INT <python pid>` (see RUNBOOK).
- **Chain (user: "chain them"), 16:58:** `runs/chain_rest.sh 261797` (detached,
  sleep inhibited) — after N=5 joint completes 10/10 steps: N=3, 4, 6, 8
  joint, then N=5 isolated; stops at the first run that does not finish.
  Remote Control switched on for this session at the user's request (phone).

## 30. 2026-09-29 — N=5 joint search finished (01:44); chain moved to N=3

N=5 joint: 10 blocks, 16:46 → 01:44 (9 h), ~790 trials, 0 unresolved, sim
faults ~9 % (all retried). Adopted: c1 hysteresis, c1 switching, c2
hysteresis, c2 transition, c2 switching. Kept: yaw ×2 (no effect at N=5 —
candidates within noise), guidance ×2 (defaults already good), c1 transition.
Pooled cost: defaults ~0.47 → 0.352 (c1 hyst) → 0.307 (c1 switch) → 0.289
(c2 hyst) → 0.272 (c2 transition) → final block 0.313 vs incumbent 0.321.

- **Coupling seen directly:** c1 hysteresis learned "give up early"
  (futility_exit 0.55); after the c1 switching change, c2 hysteresis learned
  "never give up" (futility_exit 1.0, risk_trail_exit 1.0 — both aborts
  effectively disabled; engagements end by kill or rho_disengage). SPEC §4.
- **Caveat — the last adoption is within noise.** c2 switching was adopted on
  pooled 0.313 vs 0.321 (Δ 0.009, SE ~0.03) and reverted c1's switching
  (dp_range_enter 56 → 27, exit 33 → 26.5). The incumbent measured at the
  start of that block (0.354, then 0.289) shows the size of run-to-run
  noise. Validation should fly BOTH the final incumbent and the post-c2-
  transition incumbent (history step 8) against the defaults on held-out
  trials, not assume the last adoption is better.
- Chain: N=3 joint started 01:44:43 automatically.
- Checks: 3-hourly scheduled task got stuck on a permission prompt (21:09);
  paused; checks now run from the main session by timer (00:00 OK; next 08:00).

## 31. 2026-09-29 — N=3 joint finished (10:33); chain moved to N=4

N=3 joint: 01:44 → 10:33 (8.8 h), 843 trial ends, 6 FLIGHT_FAIL (N=5: ~20),
43 INVALID_SIM retried, 0 unresolved. **All 10 blocks adopted**; pooled
cost defaults 0.499 → 0.409 (c1 yaw) → … → final 0.366, kill rate ~0.75
(N=5 reached ~0.27–0.31, kills 7–8/8).

- Yaw matters at N=3 (k_yaw 1.5 → 2.8, omega_max 30 → 48 °/s), not at N=5.
- Most adoption margins 0.007–0.05 vs run-to-run SE ~0.03; many parameters
  swung between cycles (alpha_wing 30 → 25 → 76°, block_standoff 20 → 16.5 →
  26 m, rho_engage 80 → 68.9 → 76.8 m — the "68.9 m at both N" convergence
  noted at 08:00 did NOT survive cycle 2). Read: at N=3 the cost surface is
  flat in most directions — parameters weakly identified.
- **Method caveat (winner's curse, for the report + validation):** the
  confirmation pools the winner's FIRST score, which was selected as the
  best of 8 (biased low), with its re-fly; the incumbent's two scores are
  both unselected. So confirmation reduces but does not remove the bias
  toward adoption — visible as "every block adopted" at N=3. Not changed
  mid-campaign (would make N values incomparable). Consequences: (1) held-
  out validation is the arbiter; (2) validation should also compare the
  re-fly scores alone (both unselected) — available in history 'confirm'.

## 32. 2026-09-29 — N=4 joint finished (19:15); chain moved to N=6

N=4 joint: 10:33 → 19:15 (8.7 h), 829 ends, 10 FLIGHT_FAIL, 61 INVALID_SIM
retried, 0 unresolved. Adopted 8 of 10 (kept: c1 hysteresis, c2 transition).
Pooled cost defaults 0.416 → final 0.297 — level with N=5 (0.27–0.31); N=3
0.366. Margins mostly clear (c1 yaw 0.10, c1 switching 0.07, c2 hysteresis
won on BOTH runs 0.291/0.304 vs 0.334/0.335).

Cross-N so far (search scores, not validated):
- risk_trail_exit → 1.0 at N = 3, 4, 5 (route-exposure abort effectively
  off) — the most consistent result.
- block_standoff wider than default at N=3 (26 m) and N=4 (31 m); N=5 kept
  20. block_max_wait_s longer (N=3 18.8 s, N=4 16.7 s).
- alpha_wing: N=4 c1 79° → c2 36°; N=3 76° — NOT consistent (retracts the
  14:00 "wider wing angle" pattern).
- Yaw: N=3 faster (k_yaw 2.8, 48 °/s), N=4 slower (0.75, 21 °/s), N=5
  default — no pattern; yaw matters at N=3/4 in cost but direction differs.

## 33. 2026-09-29 — N=6 in progress: collision rate jumps; patrol-start contacts

At 22:42 (N=6 step 4/10): 246 ends, **27 FLIGHT_FAIL (11 %)** vs N=3 0.7 %,
N=4 1.2 %, N=5 ~2.5 % of trial ends in the searches — the collision-vs-N
result the user anticipated. 21 engaged (attacker–attacker 9, anchor–support
6, anchor–attacker 3), **6 on patrol at t = 15.7–17.4 s**, all adjacent
spawn-ring neighbours (1–2, 4–5, 0–3), before any engagement, across
bearings/enemy types and in 4 of 6 with default yaw/engage values — i.e.
not caused by the searched parameters (none act on patrol start). Likely the
spawn-ring → patrol release at N=6 (F-17 residual; validation_v1 had 0 in 16
N=6 trials, consistent with a ~2 % rate). Penalises all candidates alike
(noise, not bias). NOT fixed — flight code, mid-campaign; to investigate and
report after the searches. N=6 c1 hysteresis adopted 0.619 → 0.372 (defaults
collided a lot); rho_engage 65 m.

## 34. 2026-09-30 — N=6 joint finished (06:51); chain moved to N=8

N=6 joint: 19:15 → 06:51 (11.6 h, 3 stacks), 866 ends, 70 FLIGHT_FAIL (8 %),
97 INVALID_SIM retried, 0 unresolved. Adopted 7 of 10. Recorded best 0.331;
unselected (re-fly / incumbent) measurements late in the run 0.31–0.36 —
so N=6 ends ~0.34, above N=4/N=5 (~0.30), below N=3 (0.37). Correction to
the 01:00 update ("true level ~0.50"): that held mid-run; c2 guidance
(won on BOTH runs: 0.363/0.306 vs 0.433/0.331) brought it down.
Selection-luck visible throughout N=6 (winners' first scores 0.30–0.32,
re-flies 0.36–0.63). Patrol-start contacts (§33) continued.

## 35. 2026-09-30 — Validation spec + analysis scripts built (N=8 running)

User: build (a) the validation campaign and (b) the analysis while N=8 runs;
(c) N=6/N=8 patrol-start contacts after the searches.

- `make_validation.py` → `campaigns/validation_opt.yaml`. Per N: defaults +
  final incumbent; N=5 also `c2_transition` (N=5's last adoption was
  within noise) and `isolated` (SPEC §4). 16 held-out trials per config,
  seed 2: go2 on b045/135/225/315, go3 and go4 on b000/090/180/270 (their
  unsearched bearings), go1 (never searched) on b045/135/225/315.
  Complete = 12 configs × 16 = 192 trials. Refuses to write until N=8 and
  isolated are done (`--allow-missing` for dry runs). Dry run: 160 trials
  expanded, all configs pass swarm_config validation; N=5 c2_transition
  differs from final only in the switching keys (as expected).
- `analyze_phase4.py` → `results/phase4/` (PNG+PDF+CSV+summary.md):
  progress per N, parameter identification (Spearman ρ of value vs cost over
  all block candidates, both cycles), params-vs-N grid (filled =
  identified), hysteresis c1-vs-c2 coupling table, collisions vs N (rate,
  per-100-trial episodes by phase), simulator health, and — once flown —
  validation table, default-vs-tuned figure, Pareto panels, joint-vs-
  isolated rows. Tested on current data with validation_v1 as a stand-in
  validation (numbers match RESULTS §2b).
- **First look (search data, N=8 partial):** only 1–4 of 25 parameters per
  N pass p<0.05 individually (~1.25 expected by chance) — most parameters
  are weakly determined one at a time, even where blocks as a whole gave
  clear, re-flown gains (e.g. N=5 hysteresis). Collision rate per trial:
  N=3 0.8 %, 4 1.3 %, 5 3.0 %, 6 9.1 %, 8 10.9 % (partial); patrol-start
  contacts only at N=6/8. Simulator faults 5 % (N=3) → 29 % (N=8).

## 36. 2026-10-01 — N=8 joint finished (04:07); chain moved to N=5 isolated

N=8 joint: 06:51 → 04:07 (21.3 h, 2 stacks), 1045 trial ends, 91 FLIGHT_FAIL,
296 INVALID_SIM (28 %), 4 candidates scored on 7/8 trials (one trial each
exhausted retries; decision 2026-09-30: leave as is). Adopted 7 of 10.
Final incumbent measured 0.360 (unselected, c2 switching block) — but the
same N=8 incumbents measured anywhere from 0.36 to 0.70 across blocks
(collisions): N=8 scores are the least reliable. Search-score ranking at
the end: N=4 ≈ N=5 (~0.30) < N=6 (~0.34) < N=8 (~0.36, very noisy) < N=3
(~0.37). Held-out validation decides.
N=5 isolated started 04:07 (5 blocks + combined, ~5 h).

## 37. 2026-10-01 — All searches done (09:09); validation_opt started

N=5 isolated: 04:07 → 09:09. Adopted hysteresis, transition, switching
(kept yaw, guidance); combined winner scored 0.360 on one 8-trial run.
Repeatability sample for free: isolated c1 hysteresis drew the same first
4 candidates as joint c1 hysteresis (same seed, same base) — identical
params measured 0.413/0.399, 0.417/0.344, 0.572/0.535, 0.376/0.400
(|Δ| 0.014–0.073, mean ~0.04) → direct estimate of run-to-run noise at N=5.

validation_opt (make_validation.py): 192 held-out trials, 12 configs
(defaults + final per N; N=5 also c2_transition and isolated), started
09:11 detached (`runs/validation_opt.log`, systemd-inhibit). Est. 5–6 h.

## 38. 2026-10-01 — (c) Patrol-start collisions: root cause = stale slot assignment (F-21)

User: investigate the N=6/N=8 patrol-start contacts after the searches.

**Symptom:** 27 patrol-phase contacts in the searches (N=5 2, N=6 10, N=8
15), 1.5–3 s after mission release, between spawn-ring neighbours.
**Trace** (n6 c1_guidance 7816c0e906 b225): at release the swarm node
commanded px4_1 E −5.2 m/s and px4_2 E +6.4 m/s (toward each other) while
the other four got the same lead velocity (E +0.7, N +7.9); they closed to
~0.6 m by 16 s. They had been given EACH OTHER'S ring slots.
**Root cause (F-21):** `patrol_behaviour._patrol_virtual_structure` solves
the slot assignment once on (re)entry and then holds it. Patrol runs from
the first control tick — on the ground, before every drone's position has
arrived; `drone_states[*]['pos']` starts at the (0,0) placeholder
(code_swarm_go2.py:151). An assignment solved with any placeholder is
scrambled, and it is held through the climb (horizontal commands gated),
so at release drones fly straight to the wrong slots and cross.
**Evidence:** offline, assignment with k of N positions at the placeholder
is wrong in 1/7, 4/15, 15/31, 36/63, 205/255 cases (N=3,4,5,6,8). In all
~4,300 search trials (`release_swap_check.py`, first tick with every drone
released, any drone > 2 m/s off the shared lead velocity): wrong slots at
release N=3 1 %, N=4 2 %, N=5 9 %, N=6 17 %, N=8 43 %; **all 27 patrol
contacts are in wrong-slot trials**. (A first version of the check also
counted drones not yet released — bimodal 0 vs 8 m/s — corrected.)
**Consequences:** patrol-start contacts are a bug artifact, not a swarm-
size effect; engagement contacts alone still rise with N (~0.8, 1.2, 2.9,
8.1 per 100 trials at N=3–6). The bug hit every candidate and the defaults
alike → within-N comparisons unbiased, noisier at N=6/8. validation_opt
(running) carries it too.
**Proposed fix (NOT applied — needs user approval; after validation):**
re-solve the assignment at mission release (reset `_VS` when the flight-
phase gate opens) and never solve with placeholder positions.

## 39. 2026-10-01 — Held-out validation: the search gains did NOT generalise

validation_opt (09:11 → 11:42): 192 trials + 21 sim-fault retries, all
resolved. Tables/figures: results/phase4/ (analyze_phase4.py; paired.csv).

| N | config | cost ± se | soft cost | kills/16 | collisions/16 |
|---|---|---|---|---|---|
| 3 | default | 0.426 ± 0.018 | 0.426 | 7 | 0 |
| 3 | final | 0.479 ± 0.072 | 0.409 | 11 | 1 |
| 4 | default | 0.355 ± 0.024 | 0.355 | 10 | 0 |
| 4 | final | 0.346 ± 0.025 | 0.346 | 10 | 0 |
| 5 | default | 0.357 ± 0.021 | 0.357 | 12 | 0 |
| 5 | final | 0.484 ± 0.072 | 0.409 | 9 | 1 |
| 5 | c2_transition | 0.460 ± 0.072 | 0.389 | 13 | 1 |
| 5 | isolated | 0.376 ± 0.022 | 0.376 | 12 | 0 |
| 6 | default | 0.545 ± 0.095 | 0.402 | 10 | 2 |
| 6 | final | 0.431 ± 0.075 | 0.368 | 12 | 1 |
| 8 | default | 0.491 ± 0.070 | 0.416 | 11 | 1 |
| 8 | final | 0.715 ± 0.137 | 0.356 | 14 | 5 |

Paired (same 16 trials, tuned − default; negative = tuned better): no
tuned config is better beyond noise (|t| < 2 everywhere on full cost).
N=5 final is WORSE on soft cost (+0.052 ± 0.023, t=+2.3). N=8 final: more
kills / better soft cost (−0.060 ± 0.031, t=−1.9) but 5 collisions vs 1 —
the aggressive settings buy kills with crashes. N=3, N=6: more kills, not
significant. N=4: no change. N=5 joint vs isolated: isolated better, not
significant (+0.107 ± 0.079).

**Reading.** On the search's own 8 scenarios the joint search reported
25–37 % gains; on held-out scenarios they vanish. Causes, all documented
earlier: (1) run-to-run noise ~0.04 per 8-trial score with collisions
swinging 0.15–0.3 (§30–§36); (2) winner's curse — the best of 8 is
selected on a lucky draw and the confirmation still pools that draw
(§31); (3) weak identification — 1–4 of 25 parameters per N matter
individually (§35); (4) only one seed and 8 scenarios in the search set,
different bearings/enemies held out. So: the defaults (after the 24 Sep
engagement rework) sit on a broad, flat optimum that 80 candidates per N
could not reliably improve on. Matched go2 cases (seed 2, 4 bearings × 5 N)
before vs after the rework: cost 0.740 → 0.540, failures 4 → 2 (20 trials,
indicative only) — most of the measurable improvement came from the
rework, not the parameter search.

**Best N (held-out):** N=4 (0.346–0.355) ≈ N=5 defaults (0.357), both with
0 collisions; N=3 lower capability (7–11 kills); N=6/8 collisions. N=4
reaches N=5's level with one drone fewer.

## 40. 2026-10-01 — F-21 fixed (patch 0010) after all runs; check campaign started

User: "Yes to both but do not change it mid test, only after the current
things are done." Applied at ~12:05 with nothing running (searches and
validation_opt finished). `patrol_behaviour.reset_patrol_assignment()`,
called by code_swarm_go2 when a drone is released; that drone's horizontal
command stays zero for that tick. Backup `patches/backup_pre_0010/`, patch
`0010-F21-patrol-assignment-at-release.patch`. Offline: 256/256 scrambled
assignments (N=5/6/8) corrected (worst pre-fix crossing command 15.7 m/s
off the shared lead velocity). **All Phase 4 search and validation data
predate the fix.**
Check: `campaigns/f21_check.yaml` = validation_opt's 32 DEFAULT trials at
N=6/8 re-flown (same ids, scenarios, seed 2 → paired), started 12:11.

## 41. 2026-10-01 — F-21 check: patrol contacts gone at N=6; second half of the bug found

f21_check (12:11 → 12:50), validation_opt's 32 default trials at N=6/8
re-flown with patch 0010, paired with the pre-fix runs:
- N=6: cost 0.545 → 0.367 (paired −0.178 ± 0.090), kills 10 → 14, flight
  fails 2 → 0, patrol-start contacts 1 → 0.
- N=8: cost 0.491 → 0.544 (+0.054 ± 0.125, no change), kills 11 → 13,
  fails 1 → 2 (both ENGAGEMENT contacts), patrol contacts 0 → 0.
- Yet 5/16 (N=6) and 7/16 (N=8) still showed a drone off the lead velocity
  at release. Trace (v_n6_default_b090_e4): px4_2's command decays from
  (E+6.3, N−1.7) at 14.1 s to (E+0.2, N+7.6) at 15.5 s, 0.8 m/s per tick;
  it drifts ~4 m toward px4_1's lane. Estimates = ground truth (checked).
**Second half of F-21:** the slew-rate limiter state (`_prev_vel_cmd`)
is updated every tick from the patrol command BEFORE the flight-phase gate
zeroes it, so during the climb each drone's stored command ramps toward
the (wrong-slot) patrol command; at release the drone carries that stale
velocity for ~1.5 s (a_max·DT = 0.8 m/s per tick). Also explains the
original px4_1/px4_2 trace (§38).
**Proposed (NOT applied — asked the user):** in the gate, reset
`_prev_vel_cmd[drone]` to zero while the drone is not airborne, so it is
released from rest onto the re-solved slot. Then re-fly f21_check.

## 42. 2026-10-01 — F-21 part 2 applied (approved); fix confirmed; final report

User: "Ok go and do the change … complete [post-processing] … make a report
with only the important changes, bugs fixed and results of everything."
- Gate now also zeroes `_prev_vel_cmd` while a drone is not airborne (patch
  0010 regenerated; existing smoke + assignment tests pass).
- f21_check2 (14:18 → 15:00), same 32 held-out default flights at N=6/8:
  **drones sent to a wrong slot at release 6 → 0 (N=6) and 7 → 0 (N=8) of
  16**; patrol-start contacts 0; crashes N=6 1 (engagement), N=8 0; costs
  0.436 / 0.430 (pre-fix 0.545 / 0.491 — within noise at 16 flights).
- analyze_phase4.py: F-21 section (wrong-slot rate per N, before/after);
  results/phase4 regenerated. STATUS.md brought up to date.
- Final report: docs/report/results_report.pdf (build_report.py; numbers
  read from results/phase4 CSVs and the search states).

## 43. 2026-10-05 — recording folders optimal_4_run / optimal_5_run; lone-sim vs parallel finding

User asked for self-contained folders to screen-record the N=4 and N=5 optimal
runs (final tuned values; user choice). Built sitl_code/optimal_{4,5}_run:
byte-identical copies of try/*.py (F-21 included, sha256 in MANIFEST.txt),
optimal_params.yaml with every value (loads to a config identical, key by key,
to the validation_opt "final" trials), set_scenario.py, launch_all.sh (the
harness start-up sequence with the Gazebo GUI; Ctrl-C teardown), two readmes
(manual / one go) and find_scenarios.py. No flight code changed.

Scenarios were first picked from trials flown with the exact final values,
then TESTED with launch_all.sh (one simulation alone, GUI on) -- 25 runs.
**Finding:** engagement START times match the optimizer's trials to ~1 s,
but a lone simulation often finishes the chase faster. Examples (same
scenario, same values): N=5 go2 b225 s2 -- optimizer: two risk_trail returns,
no kill in 90 s; lone: kill at 46 s, 3 of 3. N=5 go3 b225 s1 -- optimizer:
two returns, kill ~81 s (3 of 3); lone: kill at 45 s or one return + kill at
65 s. Other scenarios matched exactly (N=4 b270 s1 kill 47 s; N=5 b180 s1
kill 43 s; N=5 b045 s2 return + kill 58 s). Lone runs were highly repeatable
(same scenario -> same event times within ~1 s).
Likely cause: the search and validation ran 2-4 stacks at once; CPU
contention adds control/estimation latency, which lengthens chases enough to
trip risk_trail. All arms of every comparison ran under the same load
(common random numbers), so the comparisons themselves stand, but absolute
kill rates/times are load-dependent -- the search scored candidates under
heavier load than a lone run. Not quantified further; worth one sentence
in the report's limitations.

## 44. 2026-10-07/08 — QGroundControl starves the simulator ("beyblading" again)

User's first recordings (4 runs, launch_all.sh --qgc, 2026-10-07): drones spun
and tumbled "like before the optimisation". Not the control code -- the swarm
node never released a drone (no "airborne" line in any run). Every vehicle's
PX4 log, all 4 runs: `Accel #0 fail: TIMEOUT!` (starting BEFORE the nodes
launch) -> `Preflight Fail: Attitude failure (roll)` -> failsafe/blind land.
PX4 was starved of IMU data, i.e. F-15's mechanism.
The only difference from the 25 clean test runs of 2026-10-05: QGroundControl.
A/B on the same machine, same config, QGC the ONLY change (no screen
recorder): failure reproduced -- IMU timeouts on 6/6 vehicles, 0 released.
QGC itself is light (~12 % of one core idle); with 6 vehicles it sends
58-235 MAVLink requests per PX4 instance during start-up ("Ignore command
512 from 255/190"), and the timeouts coincide with those and with the next
vehicle being spawned. Exact internal mechanism not pinned down; the A/B is
unambiguous (with QGC 5/5 failed, without 0/25).
**Likely part of the original F-3 beyblading:** the original readME's
Terminal 1 was QGC, and the optimizer harness never ran it.
Fix (approved): launch_all.sh refuses --qgc; both readmes say not to open
QGC. Not needed: NAV_DLL_ACT=0 is saved in all 6 PX4 instances' parameters.

## 45. 2026-10-08 — recording tools: live view, --unseeded, video enemy go5

User: Gazebo's camera makes the drones too small / off-screen for the video;
also "isn't the enemy's detection range really small" and "go2 moves with no
randomness". Answers: go2 reacts only inside 15 m (enemy_rho_det, frozen
spec) and flies straight segments at 3 m/s between random points near the
route; the scenarios fix ENEMY_SEED, so every take repeats the same draws.
Neither is a bug; both are the enemy model the optimization used.
Added in optimal_{4,5}_run only (no change to try/ or to any tuned value):
  - live_view.py/.sh/.rviz: RViz2 view of Gazebo's TRUE poses (position and
    attitude, /world/default/pose/info), drones drawn at 5x, trails, route,
    kill sphere, nearest distance, enemy awareness ring + state, and a mode
    banner fed by the swarm node's /rosout. Tested: no IMU timeouts and
    identical event times with it running (unlike QGC, §44). Lessons:
    markers in per-drone TF frames did not render (TF timing) -> poses are
    composed in the world frame; RViz's ThirdPersonFollower ignores the
    configured distance -> Orbit view with a target frame.
  - launch_all.sh --unseeded: enemy without ENEMY_SEED (random every run).
  - code_enemy_go5.py, a VIDEO enemy (user-approved design brief): 40 m
    awareness, threat-weighted evasion with random jinks, 9 m/s sprint for
    12 s then TIRED at 5 m/s, curved random intrusion toward the route.
    NOT part of the optimization -- runs against it are demonstrations.
    Tested (7 runs): every run shows engage -> evade -> risk_trail return ->
    re-engage -> kill; N=4: 2-3 returns with long patrols, kill 112-140 s;
    N=5: one return, kill 43-54 s. Seeded runs repeat to ~1 s.

## 46. 2026-10-13 — drones "clashing" again: Gazebo transport on the LAN + carried-over biases

User's recordings (6 runs, 2026-10-13): drones never released, tipping and
skidding on the ground ("clashing"). Every PX4: `Accel #0 fail: TIMEOUT!`,
`Attitude failure (roll)`, and new: `High Accelerometer Bias`, `Compass needs
calibration`. gz then aborted: `ODE INTERNAL ERROR 1: assertion "aabbBound
..." failed in collide()` (F-10's crash; a flipped airframe flung by its
motors). Elimination, each by direct test:
  - our code/config: unchanged (MANIFEST checksums; config identical to a
    flying Oct 8 run). Reproduced with NONE of our nodes: 5 drones, PX4's
    own takeoff -> all attitude failures, drone 0 upside down. One drone
    alone flew fine.
  - recorder / RViz / Gazebo GUI: headless runs failed too.
  - today's update (gz-rendering 8.2.3 -> 8.3.0, ROS tf2/rviz): Sensors
    (rendering) system disabled in PX4's server.config -> still failed, with
    and without clean parameters. Reverted (byte-identical). Not the cause.
  - GPU driver, CPU power/thermal, idle background load: normal.
Ground truth vs estimator was the clue: drone 0's EKF "climbed to 6 m" while
Gazebo had it on the ground for 17 s, its samples arriving in bursts -- PX4
was flying on late IMU data, although Gazebo's RTF was a steady 1.00.
**Cause 1 -- gz-transport on the network interface.** GZ_IP unset ->
gz-transport uses the machine's campus-LAN address (10.101.x.x/16) for
discovery and data. With GZ_IP=127.0.0.1 (loopback): clean parameters,
0/3 runs flew without it, 2/2 with it (kill at the documented 47 s), and the
updated launcher then flew go5 rec4 exactly to its timeline. Exact network-
side change not identified (machine rebooted 2026-10-11).
**Cause 2 -- bias carry-over (amplifier).** PX4 saves in-flight bias estimates
as calibration at disarm (SENS_IMU/MAG/BAR_AUTOCAL, default 1). Every
tumbling run saved garbage (instance 2 accel offsets ~0.2 m/s^2, mag Z
~0.2 G on 5/6), so the next run started biased and flipped again.
Fix (approved): launch_all.sh exports GZ_IP=127.0.0.1 and sets the three
*_AUTOCAL to 0 with NAV_DLL_ACT; live_view.sh exports GZ_IP; manual readme
prefixes every PX4 line with GZ_IP=127.0.0.1; troubleshooting section in
both readmes. Polluted parameter files kept in
patches/px4_params_backup_20261013/. NOTE: run_trial.sh (optimizer harness)
does not set GZ_IP -- add it before any future campaign (not changed now).
**Caveat on §44:** the "QGC starves the simulator" conclusion rested on one
A/B run on a different day than the clean runs; network transport may have
contributed there too. QGC with GZ_IP=127.0.0.1 is untested.

## Running state (end of 2026-09-24; superseded by §28)

**Deadline: results + report ~2026-10-04** (user). Plan: day 1 harness
(done except smoke), days 2–5 searches per N, 6–7 validation + Pareto,
8–10 report.

Done today: Optuna installed; risk_trail band 15–100 m (0007); futility
progress term + dead-band, PP/DP on range, wing blocking (0008, validated
in rework_check — RESULTS §2c); dead keys wired (0009); enemy types
go1/go3/go4 + selector; optimize.py + search_space.yaml + optimize.yaml.

**Next (tomorrow), in order:**
1. Smoke search: `python3 optimize.py run --n 5 --tag smoke --max-steps 1
   --per-block 2 --batch 2` (source ROS + ~/uav_ws first). Check both
   candidates score, campaign dirs under runs/campaigns/opt/n5/, state
   file written, `show` works. Then test Ctrl-C → resume once for real.
2. Launch the joint searches under tmux (user runs them), N = 5 first,
   then 3, 4, 6, 8; isolated mode at N=5 for the SPEC §4 comparison.
3. Open: positioning mostly ends by timeout/enemy_fast (in_place 1/25);
   risk_trail is now the dominant abort; faker–faker contact at N=8 with
   fakers held at standoff (1 case) — all searchable or to watch, not
   blockers. F-18 still open. Startup overrun (§24) unexplained.

