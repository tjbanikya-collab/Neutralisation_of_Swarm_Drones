# Decisions & Deviations Log

Companion to `SPEC.md` (the spec of record, cited by section, e.g. §1.1(b)).
Every deviation from SPEC, every staleness finding, and every §7
"found but not requested" item approved or rejected gets an entry here.

---

## 2026-09-14 — Campaign structure agreed

**Evaluation funnel** (three tiers, per §0's constraints on proxies):

| Tier | Stack | Purpose | Result may be reported? |
|---|---|---|---|
| 1 | Python proxy | Screen out non-viable θ only | **No** — screening only |
| 2 | Real ROS 2 + Gazebo + PX4, scripted engagement | Primary optimization | Yes |
| 3 | Real stack, full patrol→engage→recover mission | Final validation, recoverability | Yes |

Tier 1 is permitted by §0 *only* as a pre-filter, and only after
validation against matched real trials. Binding constraints:
- The proxy must never be the evidence for a reported result.
- Before it is allowed to reject any θ, it must be validated on matched
  trials against Tier 2 (agreement on cost ranking, not absolute cost).
- Any θ the proxy rejects near the accept/reject boundary is spot-checked
  on the real stack, so a miscalibrated proxy cannot silently discard a
  good region.

**N sweep**: N ∈ {3, 4, 5, 6, 8}.

**Sequencing**: vertical slice first — minimal Phase 1–4 end-to-end at
N=5 with a reduced cost function, to measure the true per-trial cost
before committing to the full multi-day campaign. Then broaden.

---

## 2026-09-14 — SPEC staleness findings

SPEC.md was written against an earlier revision of the code. Three of its
"currently-unfixed, verify then fix" claims are **already fixed** in the
code as it stands. Recording these so we do not "fix" them twice or
report them as findings.

### S-1 — §3.2: `_confirmed` re-checked on both branches — ALREADY FIXED
SPEC claims the confirm-dwell flag is re-checked on both the entry and
exit branches, causing the swarm to abort an engagement it just entered.

Current code (`code_swarm_go2.py:372-385`) does not do this. `_confirmed`
appears only on the patrol/entry branch, and `_confirm_ticks_elapsed` is
frozen entirely while `_engaging` is True. There is an in-code comment
documenting this exact fix. **No action required.**

### S-2 — §3.2: `rho_engage`/`rho_disengage` need a two-sided dead-band — ALREADY EXISTS
Already implemented as a Schmitt trigger at 80 m / 100 m. Reclassified
from "build" to **"tune"** — the values are in scope as θ, the mechanism
is not to be rebuilt.

### S-3 — §3.3(a): "no explicit form-up before attacking phase" — PARTIALLY EXISTS
`Neutralization_Behaviour.formation_readiness()` plus `STAGING_SPEED_FRAC`
plus the shared cordon points from `cordon_formation.assign_cordon_points`
already constitute a staging gate: attackers close on shared cordon slots
at capped speed until the group's spread ratio falls under `margin`.

Reclassified from "design and implement one" to **"tune and strengthen"**.
The `margin` and `STAGING_SPEED_FRAC` constants enter θ. Whether the gate
needs structural change (rather than tuning) is deferred until we have
Tier 2 telemetry showing whether it actually produces coherent arrival.

### S-4 — §3.2: single-sided `risk_trail` / `futility` — CONFIRMED, STILL BROKEN
`risk_trail >= 0.85` and `futility > 0.7` **are** identical on both the
entry and exit branches (`code_swarm_go2.py:372-385`). This is a genuine
unfixed issue and will be converted to a two-sided dead-band as SPEC
requires. Entry/exit values both enter θ (block 2).

---

## Physics note — why encirclement is the objective, not closing distance

Swarm `v_max` == enemy `v_max` == 10.0 m/s (both §2-frozen). A tail chase
therefore cannot close, ever. What makes neutralization possible at all:

- The enemy does not react until `rho_det` = 15 m, and wanders at only
  3 m/s until then (`code_enemy_go2.py:239`), while the swarm detects at
  `rho_engage` = 80 m. That asymmetry is the entire opportunity window.
- The enemy flees along `epos - swarm_centroid` — away from the
  **centroid**, not the nearest drone. A genuine encirclement therefore
  drives its own flee vector toward zero.

Consequence: the objective must reward *geometry established before
crossing the 15 m line*, which is exactly §5's angular-spread measure.
Optimizing against closing distance or neutralization count would miss
this entirely. Recorded here because it justifies the cost-function
weighting, and because it predicts the study's likely headline result.

---

## 2026-09-14 — Phase 1 complete: measured result of §1.1(b)

`optimizer/bench_assignment.py`, per-call solver cost on the i7-14700:

| N | perms | brute force | % of 100 ms budget | Hungarian | speedup |
|---|---|---|---|---|---|
| 3 | 6 | 0.08 ms | 0.1% | 0.09 ms | 0.9× |
| 4 | 24 | 0.40 ms | 0.4% | 0.06 ms | 6× |
| 5 | 120 | 2.34 ms | 2.3% | 0.09 ms | 27× |
| 6 | 720 | 16.19 ms | 16.2% | 0.11 ms | 153× |
| 8 | 40,320 | **1,116 ms** | **1116%** | 0.16 ms | 6,848× |
| 10 | 3,628,800 | **123,147 ms** | **123,147%** | 0.25 ms | 502,930× |

SPEC §1.1(b) predicted N=8 would "very plausibly miss the control loop's
timer deadline". It is worse than that: at N=8 the old code needed
**11× the entire tick budget** for assignment alone, so every single
tick would have overrun, offboard setpoints would have stalled, and PX4
would have fail-safed to RTL. Any N≥8 result from the old code would
have been measuring solver latency, not swarm tactics — exactly the
artifact §1.1(b) exists to prevent. N=10 was never reachable at all.

Hungarian is flat at 0.06–0.25 ms across the whole range (<0.25% of
budget). N=3 is marginally slower than brute force in relative terms
(scipy call overhead dominates at trivial sizes); irrelevant in absolute
terms at 0.09 ms.

**Gates now passing:**
- §6.1 `test_assignment_matches_bruteforce.py` — 250 randomized trials at
  N=4 and N=5, all cost-identical to brute force.
- §6.2 `test_config_propagation.py` — N ∈ {3,4,5,6,8}, all views agree
  (config, gps_imu_sim, both ROS nodes, launcher spawn table).

**Behaviour-neutrality:** every `Params` value after the config refactor
was verified equal to the literal it replaced, so Phase 1 changes nothing
about how the swarm flies at the default N=5.

Still outstanding for §6: (3) dry-run trials on the real stack — blocked
on the Phase 2 harness.

---

## Findings not yet acted on

### F-1 — anchor/support role assignment is arbitrary and may churn
`_role_cost` scores `anchor` and `support` identically (both = distance
to swarm centroid) and `role_preference` is uniform, so which drone gets
which is an exact tie broken arbitrarily by the solver. As the swarm
moves, the tie-break can flip between ticks, reassigning roles with no
tactical reason — and role changes drive velocity discontinuities that
the slew limiter then has to absorb.

Pre-existing (not introduced by the Hungarian swap; brute force had the
same tie, resolved by permutation order). Relevant to SPEC §3(c)
"verify `_role_cost` produces sensible assignments". Needs telemetry to
confirm whether it actually churns in flight before proposing a fix —
measure first, and it should be a recorded metric (mode/role-switch
count is already required by §5).

### F-2 — swarm node subscribed to an unversioned topic and received nothing — FIXED 2026-09-14

`code_swarm_go2.py` subscribed to `/{drone}/fmu/out/vehicle_local_position`.
PX4 v1.17 publishes only the **versioned** name,
`vehicle_local_position_v1`. The unversioned name in PX4's
`dds_topics.yaml` is the *message* name, not the wire name.

Consequence: `pos_cb` and `enemy_cb` never fired. `_pos_received` stayed
empty, so `GPS-IMU init` never ran; `drone_states` stayed frozen at spawn
values; the enemy was never detected. The swarm still armed and published
velocity setpoints — computed entirely from fictitious positions. It flew
blind while looking superficially alive.

Evidence (run `optimizer/runs/verify_topics`):
- `ros_topics.txt` — only `_v1` exists, six of them, nothing unversioned.
- swarm log — no `GPS-IMU init`, 0 WP advances in 45 s.
- **393 `No position update` warnings** — the node's own staleness
  watchdog firing continuously.

History: the regression predates the 2026-09-14 session (the pre-edit
backup `try_backup_20260914` already has it). Every earlier variant in
the repo — `second/`, `second_old/`, `swarm_neutralisation/` — uses `_v1`
in both nodes, so it was lost somewhere in the evolution into `try/`.
The user independently diagnosed this once before, at a cost of roughly
two days, which is why the enemy node had the correct suffix and the
swarm node did not.

**Guards added:** an explicit "load-bearing, do not tidy away" comment at
both subscription sites, and a `stale-position` check in
`run_trial.sh`'s summary that fails loudly on any future recurrence.

**Implication for the optimizer campaign:** any prior observation of
*swarm* behaviour on PX4 v1.17 was made with the swarm blind, so the
symptoms SPEC §3 asks us to tune against ("attackers drift into position
as an accident of the math", "wing too far", mistimed yawing) may have
been artifacts of this bug rather than of guidance-law constants. Those
symptoms must be **re-observed after the fix** before any of them is
treated as a real tuning target. Tuning guidance laws against a phantom
would have been the single most expensive possible mistake here.

### F-3 — "beyblading": continuous yaw spin on swarm AND enemy — RESOLVED 2026-09-15/21

> **RESOLVED.** Not a yaw-command problem at all. Spinning was a tumbling
> airframe, caused by (a) contaminated simulator state from earlier
> hand-killed runs — px4-rc.gzsim attaches to an already-running world
> (WORKLOG §13, F-15) — and (b) 2 m spawn spacing inside `rho_safe`
> (F-10). On clean, repeatable trials (`repro_cpu`, `repeat_1..3`) every
> vehicle holds 10.2 m with 1–10 % of samples above the spin threshold,
> the upper end during engagement cueing, which is commanded. The
> original analysis below is kept as written.
>
> **ADDENDUM 2026-10-08:** a third cause, found when it recurred in the
> recording runs: **QGroundControl** running alongside 5-6 SITL vehicles
> starves the simulator (`Accel #0 fail: TIMEOUT!` -> attitude failure ->
> tumbling), reproduced with QGC as the only change. The original manual
> readME had QGC as Terminal 1, so it likely contributed to the original
> report too. Do not run QGC with the swarm SITL. WORKLOG §44.
>
> **ADDENDUM 2026-10-13:** a fourth cause, and a caveat on the third. (4)
> gz-transport using the campus-LAN interface delayed IMU delivery to PX4
> -> same tumbling; fixed with GZ_IP=127.0.0.1 (0/3 vs 2/2 on clean
> parameters). Amplified by PX4 saving in-flight bias estimates after a
> tumble (*_AUTOCAL, now 0 in launch_all.sh). The QGC result (3) was one
> A/B run and may be confounded by (4). WORKLOG §46.
User reports that on a previous run all vehicles span continuously,
including the enemy. This matters because **the enemy node never issues a
yaw command at all** — it sets `yaw = NaN` and never assigns `yawspeed`
(which therefore defaults to 0.0, a *valid* setpoint, not NaN). So the
spin cannot be caused by the camera-cueing logic, which only ever touches
swarm drones.

That rules out the most obvious suspect and points at how
`TrajectorySetpoint` yaw/yawspeed is being filled in generally — note the
swarm publishes `yawspeed = NaN` when a drone is not cued, while the
enemy publishes `0.0`, and both set `yaw = NaN`. Different values, same
reported symptom, which is itself informative.

`optimizer/record_trial.py` added to capture actual airframe yaw rate —
the existing logs record yaw *commands* only, so a spin driven by PX4
rather than by our commands is invisible in them. Do not attempt a fix
until the recorded `yaw_rate` column shows what is actually happening.

### F-6 — px4_msgs and PX4 v1.17 disagree on 16 message definitions

**Environment-level finding.** The installed `px4_msgs` (built 2026-05-18)
is not fully in sync with the PX4-Autopilot tree (v1.17). Audited by
`optimizer/check_msg_compat.py`:

| | count |
|---|---|
| messages checked | 235 |
| wire-compatible | 219 |
| **FIELD MISMATCH — unusable** | **16** |
| constants differ only (safe) | 6 |

**Why this is dangerous.** A field mismatch is not a loud failure. The
DDS types simply never match: the subscription is created, sits there
forever, and the callback is never invoked. Nothing logs an error, on
either side.

Discovered by walking into it. An arm-confirmation subscription to
`VehicleStatus` was added (F-5); `px4_msgs` has three fields PX4 doesn't
send (`nav_state_display`, `accepts_offboard_setpoints`,
`traffic_avoidance_system_present`) and lacks one it does
(`failure_detector_status`). The callback never fired, so every vehicle
was considered permanently unarmed and the retry ran for the entire
180 s trial.

**Constants vs fields matters.** Definitions can differ in constants
(`uint8 FOO = 3`) and remain perfectly wire-compatible — constants are
not serialised. Only differing FIELD declarations break the type. An
initial shell-based comparison reported 16 field mismatches among the
versioned messages alone; that was **wrong** — it counted trailing-comment
and whitespace differences as field differences. `check_msg_compat.py`
strips comments and normalises whitespace and is the authority.

**Messages this project depends on — all verified OK:**

| Message | Status |
|---|---|
| `OffboardControlMode` | OK |
| `TrajectorySetpoint` | OK |
| `VehicleCommand` | OK (constants differ; none we rely on) |
| `VehicleLocalPosition` | OK (identical) |

**Standing rule:** run `python3 optimizer/check_msg_compat.py <Message>`
before subscribing to any PX4 topic not already in use. Do not assume a
message works because the topic appears in `ros2 topic list` — topic
presence says nothing about type compatibility, exactly as it says
nothing about whether data flows (F-2, and the gz-plugin trap).

**Not fixed, deliberately.** Rebuilding `px4_msgs` from a branch matching
v1.17 would fix it properly, but that rebuilds the workspace mid-campaign
and risks disturbing a setup that currently works. The four messages this
project needs are all compatible, so the pragmatic choice is to avoid the
16 broken ones and revisit only if one becomes necessary. Flagged for the
user as an environment decision.

### F-7 — no flight-phase awareness: mission velocity commanded on the ground

**User-identified (2026-09-15), independently reached from the telemetry.**

Neither node knew whether a vehicle was grounded, climbing, or in level
flight. From tick 0 the swarm streamed full mission velocity, and
`execute_patrol` saturates at `v_max`, so the instant PX4 armed each
drone was told to fly laterally at up to 10 m/s **with its legs on the
ground**, while altitude was only a position setpoint it had not yet
reached.

A multicopter given that tips, drags and tumbles. It accounts for the
whole symptom cluster at once:

| Observed | Explained by |
|---|---|
| ~55 revolutions of thrash, near-zero NET rotation | tumbling, not yawing |
| `Preflight Fail: Attitude failure (roll)` | airframe not level |
| altitudes of −5 to −27 m (valid samples) | dragged/inverted, estimator fighting |
| `Accel #0 fail: TIMEOUT!` after arming, never before | consequence of violent motion |
| enemy tumbling despite issuing **no yaw command at all** | it has the same bug |

That last row is the decisive one: the enemy has no yaw code, so any
explanation involving camera cueing was never going to cover it.

**Fix.** A per-drone flight-phase gate. A vehicle is MISSION-ready only
after holding `takeoff_alt` within `takeoff_alt_tol` for
`takeoff_settle_ticks`. Until then: zero horizontal velocity, climbing on
the altitude setpoint alone. Camera cueing is gated on the same
condition, which satisfies SPEC §3.1's "yaw cueing only permitted once a
drone is at stable hold altitude" for free. Applied to both nodes; gate
parameters live in `swarm_config` so the two agree.

**Also fixed: missing settle time.** The user noted they always waited
5–6 s between starting the stack and running the Python nodes, letting
PX4's EKF converge. The manual workflow had that pause built in
implicitly — a human takes seconds to switch terminals. Automating it
removed the pause without anyone noticing, so the nodes were arming into
a still-converging estimator. `run_trial.sh` now has `--settle`
(default 8 s).

**Insight.** SPEC §3.1 had already flagged this ("must not fire while the
drone is still climbing to hold altitude"), filed as a *tuning* concern
for `k_yaw`/`omega_max`. It was not a tuning problem — it was a missing
state machine. Worth remembering when working through the rest of §3:
some items filed as parameters to tune may be structural gaps.

### F-8 — vehicle cross-talk hypothesis — CLOSED 2026-09-21

> **CLOSED.** Six vehicles taking off simultaneously with no mission nodes
> fly perfectly (`runs/probe_offb_x6all`: roll ≤0.4°, all at 10.0 m, zero
> accel timeouts), and full trials on a clean machine are healthy. No
> QGC counter-torque path exists (QGC isn't running headless, and a GCS
> sends discrete commands, not torque). The one real form of "cross-talk"
> found is a *stale* process — an orphaned node or gz from an earlier run
> commanding or hosting the next trial — now blocked by the widened guard
> (F-15). Original analysis kept below.

**User hypothesis:** the enemy's tumbling comes from a communication
issue — QGroundControl applying a counter-torque that reaches every
vehicle including the enemy.

**The specific mechanism is ruled out.** QGroundControl is not running in
these headless trials at all (that absence is itself what caused F-5's
arming failures, via the GCS datalink check). A ground station also does
not apply torque; it sends discrete commands, not attitude corrections.

**The general form is worth testing**, since command routing genuinely
could leak between vehicles. Checked so far, by inspection:
- Each vehicle has its own namespaced topics (`/px4_N/fmu/in/...`).
- `VehicleCommand.target_system` is set per vehicle (`index + 1`,
  matching PX4's default `MAV_SYS_ID`), a second independent filter.

Neither shows a leak. `run_trial.sh --no-swarm` added to settle it
empirically: run the enemy alone, with no swarm node on the bus at all.
If it still tumbles, cross-talk is eliminated as a cause.

**RESOLVED 2026-09-15 — cross-talk is ruled out.** `run_trial.sh
--no-swarm` run: one vehicle, one control node, no other controller on
the bus at all.

| | enemy with swarm | enemy alone |
|---|---|---|
| spinning | 73.9% of samples | **63.3%** |
| peak altitude | 14.4 m | **1.81 m** |
| horizontal velocity when commanded 0 | 3–5 m/s | **up to 11.6 m/s** |

Identical failure with nothing to interfere with it. Vehicle-to-vehicle
interference cannot be the cause when there is only one vehicle.

The hypothesis was still worth testing rather than dismissing: the
specific mechanism (QGC counter-torque) was impossible, but "something is
reaching vehicles that shouldn't" was a reasonable read of the symptom,
and the test that killed it — strip the system to one vehicle — also
turned out to be the most useful diagnostic of the day. It converted a
six-vehicle, three-node system into the simplest configuration that still
reproduces the bug, which is what finally made the remaining fault
tractable.

**What it points at instead:** the fault is in the setpoint scheme both
nodes share. After F-9, every field of `TrajectorySetpoint` is finite and
explicit except one — `yaw` is still `NaN`. That is now the prime
suspect and is under test (F-11).

### F-13 — vehicles spawn 0.24 m underground (real bug, NOT the root cause)

> **CORRECTION, same day.** This was first written up as "ROOT CAUSE" and
> that claim was wrong — asserted before the fix had been verified. With
> `spawn_z = 0.25` confirmed reaching Gazebo
> (`INFO [init] Gazebo model pose: 2.5 0.0 0.25`), vehicles **still** show
> `Takeoff detected` immediately followed by `Attitude failure (roll)`,
> still spin at ~70%, and still fail to reach altitude.
>
> The spawn height is a genuine bug worth fixing and the symptom table
> below is still plausible *in part*, but it does not explain the
> failure. The entry is kept as written, with this correction on top,
> because the mistake is instructive: a hypothesis that explains every
> symptom elegantly is not evidence, and announcing a root cause before
> the confirming run is how a wrong conclusion gets into the permanent
> record. The symptom table below should be read as "things this could
> contribute to", not "things this caused".

**It affects `readME.txt`'s manual workflow exactly as much as the
automated harness.**

`Tools/simulation/gz/models/x500_base/model.sdf` declares
`<pose>0 0 .24 0 0 0</pose>` — 0.24 m is the airframe's natural resting
height on its legs.

`ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim` builds the spawn pose
from `PX4_GZ_MODEL_POSE` and defaults the z component to zero when only
two are given:

```sh
pose_z=${pose_z:-0}                                     # line 125
sdf_pose_str="<pose> ${pose_x} ${pose_y} ${pose_z} ... </pose>"
```

That pose is written onto the `<include>`, which **overrides the model's
own pose**. So `PX4_GZ_MODEL_POSE="2,0"` spawns the airframe 0.24 m
*inside* the ground plane. The collision solver ejects it, it lands on
its side, and the motors then drag it across the ground — spinning,
sliding, never climbing.

**How it was found, and why it took so long.** Almost accidentally: a
control test running PX4 entirely on its own (`px4-commander takeoff`)
flew perfectly, and the only difference from every failing run was that
the solo test **never set `PX4_GZ_MODEL_POSE`** — so the model kept its
natural pose. Every failing run set it, with z silently defaulting to 0.

`readME.txt` uses `PX4_GZ_MODEL_POSE="2,0"`, `"0,2"`, `"2,2"`, `"1,1"`,
`"100,100"` — all z=0. So the manual workflow has always had this bug,
which is why the user observed beyblading there too, and why it was never
attributable to any change in the algorithm code.

**Fix:** `spawn_z` (default 0.25) in `swarm_config`, emitted as the third
component by `swarm_config --shell`, so every spawn pose is
`"north,east,0.25"`.

**Action for the manual workflow:** `readME.txt` should be updated to add
the third component, e.g. `PX4_GZ_MODEL_POSE="2,0,0.25"`. Not changed
yet — it is the user's document.

**What this could contribute to** (superseded — see the correction at the
top of this entry; these were attributed to F-13 before the fix was
verified, and the verification run disproved it):

| Symptom | Previously suspected | Claimed (unverified) |
|---|---|---|
| "Beyblading" (~55 rev of thrash) | camera cueing / `yawspeed=NaN` | tipped airframe dragged by motors |
| `Preflight Fail: Attitude failure (roll)` | spawn spacing, collisions | landed on its side after ejection |
| Sub-ground altitude readings | EKF divergence | partly real — it *was* underground |
| `Accel #0 fail: TIMEOUT!` | lockstep / simulator too slow | violent ejection transient |
| Failsafe → RTL → 54 m climb | altitude controller runaway | PX4 reacting to an unflyable vehicle |
| ODE `aabbBound` crash | physics headroom | geometry ejected to extreme coordinates |
| Vehicles never reaching 10 m | mixed setpoint (F-3/F-9) | never airborne to begin with |

F-9 (pure velocity control) and F-7 (flight-phase gate) remain correct
and worth keeping on their own merits — the mixed setpoint genuinely was
never honoured, and mission velocity on the ground is genuinely wrong.
But neither was the root cause, and neither could have worked while the
airframes started life buried.

**Insight.** The decisive move was removing our code from the loop
entirely and asking whether the platform could fly at all by itself. That
test took two minutes and should have been the *first* thing run after
the harness came up — before any hypothesis about setpoints, yaw, or
lockstep. When a system has many layers and the symptom is "it doesn't
work", establish which layer is sound before theorising about any of them.

---

### F-14 — spawn poses transposed East/North (Phase 1 bug) — FIXED 2026-09-21 (approved by user)

> **APPLIED 2026-09-21** on the user's approval: `patches/0002-F14-spawn-pose-east-north-order.patch`.
> `test_config_propagation.py` now checks every launcher pose against the
> nodes' table in East,North order (verified to FAIL on the pre-fix code
> at every N, PASS after). Live confirmation: WORKLOG §18.

`swarm_config.py --shell` emits `SWARM_POSE_i="{north},{east},z"`, but
`PX4_GZ_MODEL_POSE` is a Gazebo world pose and the PX4 gz worlds are ENU
(`default.sdf`: `<world_frame_orientation>ENU</world_frame_orientation>`;
`GZBridge.cpp` converts ENU→NED) — so x = **East**, y = **North**. The
original hand-written table and `readME.txt` had it right (`px4_1` at
`"2,0"` = 2 m East). Every swarm drone spawns mirrored across the
diagonal from where the nodes believe: 3.5 m off (px4_0/1/4) and 10.6 m
off (px4_2/3) at 5 m spacing. The enemy at (100,100) is unaffected.

**Measured impact** (positions re-derived with true spawns):
- `repro_cpu`: px4_0/px4_3 passed **0.38 m** apart, believed 6.79 m.
  Pairwise distance error median 5.2 m, max 20.8 m.
- `repeat_1_phantomkill`: **ENEMY NEUTRALIZED declared with px4_2
  believed 2.19 m away and actually 11.84 m**; nearest real drone 8.7 m.

Every world-frame metric (spacing, encirclement, formation) and the kill
event itself are corrupted until this is fixed. Nothing measured on a
trial before the fix may be reported.

**Fix:** one line, `patches/0002-F14-spawn-pose-east-north-order.patch` (applied).
**Guard added regardless:** `verify_spawn.py` asks Gazebo for every
model's true pose after spawn and aborts the trial if it disagrees with
the nodes' table by more than 0.5 m. §6.2's unit test missed this because
it counted poses without checking what the simulator did with them.

**readME.txt:** its hand-written 2 m poses no longer match the generated
5 m table the nodes now read. The manual workflow needs its poses taken
from `python3 swarm_config.py --shell` (after the fix). Not edited — the
user's document.

### F-15 — teardown left gz alive; guard blind to orphaned nodes — FIXED 2026-09-21 (harness)

Two harness bugs, both able to contaminate the *next* trial silently:
1. `gz sim` runs inside PX4 instance 0's process group and does not
   reliably exit on SIGTERM. Teardown tested liveness on the group
   *leader* (`kill -0 $pid`), saw PX4 gone, skipped the KILL — gz
   survived, re-parented to systemd. Now tested on the group
   (`kill -0 -- -PGID`) with up to 8 s before escalating. Verified: 0
   strays after each of `repeat_1..3`.
2. The stray guard only matched `px4` and `gz sim`. Now also the XRCE
   agent, both control nodes, the recorder, the probe, and `gz topic` /
   `gz model` CLI subscribers, before AND after every trial.

Most likely explanation for `clean_z0` (all six flipped, 13 accel
timeouts) failing where the identical config on a rebooted machine flew
perfectly — but not provable retroactively.

### Seeding — enemy RNG made reproducible — APPLIED 2026-09-21 (approved by user)

`patches/0003-enemy-seed.patch`: `code_enemy_go2.py` seeds Python's
`random` from `ENEMY_SEED` when set (`run_trial.sh --seed N`). Unset —
including the manual readME workflow — is exactly the old behaviour.
Enemy *behaviour* is untouched (§2); only which random draws occur
becomes reproducible: wander target, jitter, `max_patrol_ticks`.
Verified offline: seed 7 twice → identical draws; seed 8 differs.

### F-16 — OpenBLAS thread burst at node startup — FIXED 2026-09-21 (harness)

numpy uses OpenBLAS sized to all 28 threads. Importing the node's
libraries: 3.1 s CPU in 0.19 s wall (1586 %); three nodes together spiked
to ~24 cores for ~2 s as the vehicles sat armed-and-ready. The launcher
now exports `OPENBLAS_NUM_THREADS=1` (and OMP/MKL) for Python processes:
0.18 s CPU, same wall time. Matrices are ≤ (N+1)², far below OpenBLAS's
threading threshold, so results are unchanged. Required before parallel
stacks: one stack's startup would otherwise land on another mid-flight.

### Retracted 2026-09-21 — "compass / magnetometer causes the free-fall" (WORKLOG §15)

Never acted on. The logs contradicted it: `Attitude failure` precedes
`Compass 0 fault` on every vehicle, and appears on all six while the
compass fault appears on two. The failure detector's own definition
(roll/pitch > 60° for 0.3 s) means the airframe had already flipped.

### F-17 — mid-air collisions in 8 of 9 trials at default parameters — FIX APPLIED 2026-09-21 (approved by user)

> **APPLIED 2026-09-21** on the user's approval: `patches/0004-F17-collision-fixes.patch`
> (originals in `patches/backup_pre_0004/`). The five applied files are
> byte-identical to the build flown in `sandbox/vsef/` apart from the
> PROPOSED → CHANGE comment relabel. Unit gates §6.1/§6.2 and the
> control-loop smoke test pass. **Validation trials deferred by the user**
> — the evidence so far is the 20-trial-per-build sandbox comparison.

> **2026-09-21 update.** User direction: pursue option (b), with the
> formation and spawn layout made dependent on N. Investigation (WORKLOG
> §20) found patrol *and* engagement causes; a combined fix was flown in
> sandboxes and is proposed as `patches/0004-F17-collision-fixes.PROPOSED.patch`:
> 1. **N-dependent geometry** (the user's request): ring radius
>    `formation_radius(N)` keeps neighbours ≥ `formation_min_spacing`
>    (6 m) apart; the swarm **spawns on that same ring**.
> 2. **Virtual-structure patrol** (`patrol_mode`): rigid ring around the
>    swarm's own centroid, one shared leader velocity (≤ 0.8 v_max),
>    fixed assignment — crossing-free by construction.
> 3. **Engagement stickiness**: role / sub-role hysteresis (0.15), flank
>    swap margin (3 m); supports spread on a ring (N ≥ 6).
> 4. **Closing-speed guard**: acts only when a pair is inside its
>    stopping distance and closing; §7 repulsion gains untouched.
> (B lookahead cap and C slot hysteresis remain active only for the
> anchor/transit slots during engagement.)
>
> Measured, N = 3..8, ground truth: trials with a contact **14/20 →
> 4/18**; attitude failures **9 → 0**; patrol contacts eliminated;
> avoidance time at N=6 15 → 8 %. Open: residual engagement contacts
> (guard parameters are search candidates), and a possible kill-rate
> cost (5/18 vs 8/20 — within noise; needs more seeds). Every change is
> behaviour-neutral at its "off" config value.

Found 2026-09-21 by the first campaign with Gazebo ground truth
(`runs/campaigns/calib_ring110_gt`): **8 of 9 trials had two swarm
drones' bodies in contact** (ground-truth centre distance 0.14–0.49 m;
the x500 collision body is a 0.354 m box). The ninth was a 0.73 m near
miss. Only one of the eight tripped PX4's attitude-failure detector —
**flight-health checks alone miss most collisions**, which is why none
of this was visible before ground truth was recorded.

Two moments, both transitions:
1. **Patrol turn** (3 trials, identical timing — the pre-engagement
   patrol is deterministic): px4_3 flies 5 m directly behind px4_0; at
   the waypoint advance (t = 18.0 s) the formation turns, and px4_3
   closes 4.8 → 0.5 m in 1.5 s.
2. **Engagement onset** (e.g. b000): contact 1.4 s after "Engaging
   enemy", as roles are reassigned.

**Hypothesis (NOT verified):** formation-slot / role reassignment sends
drones across each other's paths at up to 10 m/s, and the avoidance
layer cannot stop it: repulsion is linear inside `rho_safe` = 3 m at
`rep_gain_drone` = 2.0 (1 m/s at 2.5 m), is added to a guidance command
of up to 10 m/s and then saturated, and passes through the `a_max` slew
limit (0.8 m/s per tick) *afterwards* — reversing a 7 m/s closing speed
takes ~1 s, in which the pair closes ~3 m, the entire avoidance radius.
A tie-breaking difference between the old brute force and Hungarian
(§6.1 checked cost, not permutation) is a second thing worth ruling out.

**Why it needs the user:** the avoidance gains are §7 "found but not
requested" items, frozen pending approval, and any structural fix is a
flight-code change. Options:
- (a) include `rho_safe`, `rep_gain_drone` (and `a_max`) in the search,
  with collision as a hard-fail constraint (already enforced by
  `trial_summary.py`);
- (b) diagnose and fix the avoidance/assignment structure first
  (flight code), then optimise;
- (c) keep them frozen and report — but then nearly every θ fails the
  hard constraint and the search has almost no feasible region.

Until decided, every campaign result carries this: collisions are
classified FLIGHT_FAIL (ground truth, < 0.5 m).

### Capacity — 4 concurrent stacks is the safe default (2026-09-21)

| stacks | trials (attempts) | INVALID_SIM | host CPU median / max |
|---|---|---|---|
| 4 | 9 (9) | 0 | 39 % / 59 % |
| 5 | 9 (9) | 0 | 48 % / 60 % |
| 5 | 9 (11) | **2** (RTF 0.895; 2 accel timeouts) | 41 % / 64 % |

Starvation appears at 5 stacks although the host is only ~60 % busy
(single-threaded physics per world, E-core scheduling and memory
bandwidth are all candidates — not investigated). The runner's retry
absorbs it, but at a cost; **4 stacks** is the default.

## 2026-09-21 — User direction: avoidance burden is an axis of the best-N trade-off

> "as the numbers of drone increase the resources needed to avoid
> collision would increase and the scale would tip to collision avoidance
> become the main concern rather than neutralisation which is something
> we must avoid so one of the variable to optimize to get the best
> number of drones must also be this" — user, 2026-09-21

Adopted. Choosing N (SPEC §4's outer sweep) must not rest on kill rate
alone: a larger swarm that spends its effort avoiding itself is worse,
even if collision-free. **Avoidance burden** becomes an explicit
objective in Phase 3 and an axis of the N-selection Pareto front
(alongside neutralisation capability, resource use, recoverability),
with contacts remaining a hard constraint.

Measured offline per trial by `trial_summary.py` (`avoidance`), by
replaying the swarm node's own repulsion law on the recorded positions:
`time_frac` (share of drone-time with a teammate inside `rho_safe`),
`effort_mean` / `effort_p95` (|repulsion| as a fraction of v_max).
Baseline at N=5, default parameters: 10–13 % of drone-time inside
`rho_safe`, mean effort 1–2 % of v_max (p95 9–17 %) — lots of proximity,
little push-back, consistent with F-17's contacts. Candidates to add in
Phase 3: path length lost to avoidance, and time-to-kill penalty
attributable to it.

## 2026-09-22 — Phase 3 metric and cost definitions (PROVISIONAL weights)

Built per SPEC §5; definitions in `metrics.py` (each block's comment),
weights and scales in `cost_weights.yaml`. Decisions taken:

- **Primary encirclement measure = centroid offset**
  `|p_e − centroid(all swarm)| / mean_i |p_e − p_i|` ∈ [0, 1], plus the
  attacker bearing gap (< 180° ⇔ enclosed) and the geometry at the 15 m
  line. Chosen because it IS the enemy's (frozen) flee law, scale-free.
  The flee-speed fraction itself saturates at 1 whenever the centroid is
  > 6.7 m off, so it cannot rank anything short of success; kept as info.
- **Kill count is a minor term** (2 of 10 capability weight), per §5.
- **Hard fails cost 1.5**, above any soft cost (max 1.0): a parameter
  set cannot buy performance with crashes. Not-valid simulations are not
  scored (the runner retries them).
- **Never engaging despite an opportunity scores worst** on capability,
  resource and recoverability. Without it, "do nothing" was the cheapest
  strategy (cost ~0.5 vs ~0.7). No opportunity (enemy never within
  sensor range) leaves capability unscored instead.
- **Recoverability** = patrol progress (and time) lost per abort against
  an undisturbed patrol at the swarm's own measured patrol speed, plus the
  share of aborts never recovered; "recovered" = ring error ≤ max(1 m,
  0.2 R) and centroid ≤ 3 m off the route, held 2 s.
- **Avoidance burden is its own group** (user direction 2026-09-21):
  time inside `rho_safe`, repulsion effort, the p05 separation margin and
  the closing-speed guard's activity.
- The per-configuration **mean cost across scenarios and seeds** is the
  optimization target; the four group scores are the Pareto objectives.
- Weights and scales are provisional: set from the F-17 sandbox spread,
  to be recalibrated on the Phase 6 validation data before any optimizing.

## 2026-09-22 — Flight-code change: abort cause logged (approved by user)

`patches/0005-disengage-cause-logging.patch`. The swarm node logged only
"Disengaged — back on patrol", so risk_trail aborts and futility aborts
were indistinguishable — the SPEC §3.2 question could not be answered
from any record. `Engaging …` and `Disengaged …` now append the cause and
the risk_trail / futility / range values; logic unchanged.

### Observation for the §3 re-check (NOT acted on — no tuning before it)
The defaults set `risk_trail_enter = risk_trail_exit = 0.85` and
`futility_enter = futility_exit = 0.7`. The code supports a two-sided
dead-band (S-4), but the shipped values give it **zero width**.

What the cause log showed in the two check trials (N = 5 and N = 3,
12 aborts): **10 futility, 2 risk_trail.** Futility entries at
0.647–0.700 (four at exactly 0.700), exits at 0.700–0.794. The
mechanism: `futility = 0.5·min(d/60 m, 1) + 0.4·(cos θ + 1)/2`, and every
engagement starts beyond 60 m (rho_engage = 80), where the distance term
is pinned at 0.5 — so futility reduces to `0.5 + 0.2·(1 + cos θ)`, which
crosses 0.7 exactly when the enemy's heading passes perpendicular to the
swarm. A wandering enemy crosses that line constantly; with no dead-band
every crossing is a mode switch. The two risk_trail exits came at 0.855
and 0.865: `risk_trail` in an engagement is measured from each drone's
position when it began (15 m → 0, 60 m → 1), so ≈53 m of pursuit forces
the exit.

*Correction:* before the check trials I inferred the 6–9 s dwell was
mostly risk_trail (distance travelled at ~8 m/s). The logged causes say
futility, 10 to 2. Inference retracted; the log line earned its keep.

Both are SPEC §3.2 items — for the §3 re-observation and Phase 4
block 2, not for ad-hoc tuning.

### F-19 — camera cueing turned the camera AWAY from the target — FIXED 2026-09-22 (approved by user), verified
Found 2026-09-22 by the new yaw metrics on the first trials with
`setpoints.csv`. The swarm node computes the cue yaw rate in ENU
(counter-clockwise positive: `drone_yaw` comes from
`heading_ned_to_yaw_enu`, `yaw_rate_command` returns d(yaw_enu)/dt) and
publishes it unchanged as `TrajectorySetpoint.yawspeed`, which PX4 reads
in NED (clockwise positive) = −d(yaw_enu)/dt. Velocities get
`vel_enu_to_ned`; the yaw rate never got the equivalent. (gps_imu_sim.py's
own docstring warns about exactly this mix for bearings.)

Effect: the error dynamics become ė = +k·e — the target bearing is an
unstable equilibrium and "facing directly away" a stable one, around
which the saturated command chatters. Measured (ground-truth positions,
PX4 heading): while cued, the camera pointed **150–180° from the enemy
92–94 % of the time (median 175°), within 15° 0 %**; commands at
omega_max 100 % of the time. Cueing has never worked on this code.
Why nothing broke: the "camera confirm" gate counts ticks with the enemy
in LiDAR range; it never checks where a camera points.

Proposed fix (one line, `code_swarm_go2.py` publish block):
`traj_msg.yawspeed = -float(yaw_rate_cmds.get(i, 0.0))` (ENU → NED).
Parameter block 1 (`k_yaw`, `omega_max`) cannot be tuned meaningfully
until this is fixed. Derailment is not the problem: with PX4's 0.6 s
response lag compensated, cued drones track velocity as well as uncued
ones (excess −0.05 m/s).

**Applied** (`patches/0006-F19-yawspeed-enu-to-ned.patch`, original in
`backup_pre_0006/`) and verified by one check trial with the same
geometry and seed as the pre-fix trial (`campaigns/f19_check.yaml`):

| while cued | before | after |
|---|---|---|
| camera within 15° of the enemy | 0 % | **92.4 %** |
| camera facing away (≥ 150°) | 91.7 % | **0.4 %** |
| mean pointing error | 169° | **6.6°** (p95 22°) |
| yaw command at omega_max | 100 % | 6.1 % |
| derailment (cued − uncued tracking error) | −0.06 m/s | −0.08 m/s |

The remaining large errors (max 155°) are the start of a cue, when a
drone must first turn up to 180° at omega_max (≤ 6 s). Engagement
behaviour was unchanged (same entry times, same abort causes) — expected,
because the confirm gate does not use the camera. With the same seed the
two trials were nearly identical otherwise (first engage 22.6 vs 22.7 s,
crossing geometry to 0.01), which is the seeding working as intended.

Related observation (not acted on): the confirmation gate does not use
the camera at all — a design question (§7-adjacent) for the user.

## 2026-09-22 — Phase 6 §6.3 gate: PASSED at N = 3, 4, 5, 6, 8 (validation_v1)

80 trials at production defaults (8 bearings × 2 seeds per N): 0 node
exceptions, 0 in-flight control-loop overruns, 0 swarm failsafes, 0 NaN/inf
telemetry, loop p95 ≤ 11.3 ms. Caveat recorded: one 265–340 ms overrun at
node startup (before arming) in 25 of 80 trials — not the loop's own
computation (1.4 ms offline); likely DDS discovery on first publish. The
gate is judged passed because §6.3's purpose (no deadline misses that can
cost offboard control) is met in flight; if the user reads "no overruns"
strictly, this startup transient is the one thing to chase.

Collisions are NOT a §6.3 item but are hard fails in the cost: 14 of 80
trials (all in engagement; 0 on patrol), 7 of 16 at N = 8.

### Finding — risk_trail aborts pursuits at the moment of success
9 of 26 kills landed 0.1–1.0 s after a risk_trail abort (futility 0.13–0.37
at the time). risk_trail during an engagement = max drone distance from
its position when the engagement began (15 m → 0, 60 m → 1, exit at 0.85):
a pursuit that works necessarily accumulates that distance, so the exit
fires just as it succeeds. SPEC §3.2 already flags this layer. Not tuned —
Phase 4 block 2 (thresholds) or a user decision on the definition.

### F-20 (harness) — ground-truth stream stopped mid-trial — GUARDED
1 of 94 attempts; after a collision. `trial_summary.py` now flags ground
truth ending > 5 s before the swarm node: INVALID_SIM unless a real
failure was seen first (WORKLOG §24).

## 2026-09-24 — User decisions before Phase 4

**Optuna:** installed by the user (5.0.0, `pip --user`, numpy held at 1.26.4
by a constraints file; `rclpy`/`px4_msgs` import verified).

**Engagement collisions — guard and avoidance gains are NOT searched.**
User: they are "inherited properties from the overall mission"; the only
option is to look at the cause, and "if there are too many collision with
increase with N that too is a result, and a pretty reasonable and
defendable one". So: closing-speed guard parameters and avoidance gains
(rho_safe, rho_obs_safe, 2.0/5.0) stay fixed in every Phase 4 search;
the cause of attacker-attacker convergence is investigated (no flight-code
change without a separate yes); collision rate vs N is reported as a
finding, not optimised away.

**risk_trail — quantified for the user, decision pending.** validation_v1
(80 trials): 129 risk_trail aborts; nearest drone within 20 m of the enemy
at the abort in 111 (86 %), within 10 m in 55 (43 %), median 10.8 m.
Median enemy distance at engage in those: 70.5 m; the abort fires once
any drone has moved 53.25 m (15 + 0.85·45) from its engage-time position,
i.e. ~7 s at pursuit speed (median abort 7.2 s). The tether is shorter
than the distance to the target. 10 of 26 kills came after an abort, by
momentum. The same quantity also switches PP→DP and cuts the attacker
count to 3 at 0.5 (37.5 m travelled), so every long chase changes tactic
mid-way. Script: scratchpad `rt.py` (ground truth + swarm_node.log).

### risk_trail redefined — APPLIED 2026-09-24 (user's definition, patch 0007)
User: "max distance should be 100 and the denominator should be 85".
`swarm_form()` now returns (d − 15)/85, saturating at 100 m. Abort (0.85)
at 87.25 m travelled (was 53.25 m); PP→DP + 3-attacker switch (0.5) at
57.5 m (was 37.5 m); patrol entry gate (route cross-track) moves the same
way. Not yet flown.

### Finding — futility fires at a fixed ~36 m for a fleeing enemy (NOT acted on)
The enemy's frozen flee law runs directly away from the swarm centroid, so
the heading term ≈ 1 whenever it flees and futility = 0.5·d/60 + 0.4,
which exceeds 0.7 at d > 36 m. validation_v1 confirms: 235 futility
aborts, enemy-to-centroid at abort median 35.6 m (p10 34.9, p90 43.8);
nearest drone within 20 m in 185 of them (median 14.9 m). With the
risk_trail cut-off removed, futility is expected to catch the chases it
used to — to be checked in flight. Also: `dp_switch_enter/exit` in
swarm_config are DEAD keys — `decision_movement()` and
`role_allocation._team_composition()` hardcode 0.5, so searching them
would change nothing.

## 2026-09-24 — Engagement rework (approved by user, patch 0008)

User approvals: futility (a) dist scale → 100, (b) progress term instead
of heading, (c) enter/exit dead-band "is one of the parameters we want to
optimise"; PP/DP switch on range + wire the config; "make the changes for
the wings" (wings exist to block the enemy's escape paths).

**User constraint (standing): "this enemy is just one type of enemy we
should not base our neutralisation on this enemy."** So nothing in the
swarm may encode the SITL enemy's law (flee from centroid, 15 m trigger,
25 m release). Only observed position/velocity. Standoff/timing values
are search parameters, not fitted to this enemy. Phase 4 results against
a single enemy type are therefore at risk of overfitting it — see Open.

What changed (defaults in swarm_config; all searchable):
- futility = 0.5·min(d_centroid/100,1) + 0.4·progress; progress from the
  nearest drone's gap-closing rate over 2 s (closing 2 m/s → 0, constant
  → 0.5, opening 2 m/s → 1). enter 0.7 / exit 0.8.
- PP/DP: DP while nearest attacker > 30 m, back to PP below 20 m.
  `dp_switch_*` (never read) removed. Attacker reduction stays on
  risk_trail (route exposure) via `reduced_team_risk` 0.5.
- Wing blocking: main + wings on evenly spaced stations round the
  enemy's lead point at 20 m (largest bearing gap minimised), wings take
  tangent+arc routes, fakers hold at standoff; close together when in
  place / after 10 s / if the enemy moves > 6 m/s, on an intercept course
  (observed velocity), pure pursuit inside 5 m. `wing_mode: cordon`
  restores the old behaviour.

Kinematic proxy (screening only, NOT evidence): block 8/9 kills vs
cordon 2/9 over 3 enemy laws × N 3/5/8. Real-stack check:
`campaigns/rework_check.yaml` (32 trials, cordon vs block, N 5/8).

Other dead config keys found (NOT wired — needs a yes): `alpha_wing_deg`,
`alpha_faker_deg` (role_allocation constants hardcoded), `cutoff_radius_*`
(clip hardcoded), `formation_margin`, `staging_speed_frac`.

## §7 "found but not requested" items — awaiting approval

Not to be tuned without explicit confirmation (§8). Status: **not yet raised.**

- [ ] `confirm_ticks` dwell duration
- [ ] anchor/support midpoint tactic (`execute_neutralization` role==2 branch)
- [ ] `feint_wavy` vs `feint_return` alternation (hardcoded `drone_idx % 2`)
- [ ] collision-avoidance gains `rho_safe`, `rho_obs_safe`, weights 2.0 / 5.0 — **now urgent: see F-17**
- [ ] `formation_d`

## 2026-09-28 — Smoke search passed; winner confirmation; retry budget (approved by user)

User: keep the full search plan (the ~10-day date is a round figure); keep
the go2/go3/go4 evaluation mix; one enemy per trial (already the case).

**Winner confirmation — option (a), chosen by the user.** The smoke search
showed one swarm collision moves an 8-trial mean by ~0.14 with unchanged
parameters (0.406 vs 0.574), while blocks were won by 0.001–0.03. Options
put to the user: (a) re-fly block winner + incumbent and adopt on the pooled
trials (+1 batch/block, ~+1.5 h per N); (b) accept the noise and rely on
held-out validation. Chosen: (a). Implemented in `optimize.py` run_block.

**Retry budget.** INTERRUPTED attempts no longer count as simulator-fault
retries (`campaign.py`). Approved.

**Harness stray pattern.** `code_enemy_go[0-9]` instead of go2 (`run_trial.sh`). Approved.

## 2026-09-28 — Scoring: F-18 retried; drone lost at intercept is not a flight failure (approved by user)

"fix both, go with a". (1) Armed-but-never-lifted (F-18) as the only
failure → INVALID_SIM, retried: it happens before any searched parameter
acts. (2) A swarm drone that strikes the enemy at a verified kill (within
1.0 m, ±2–3 s, ground truth) is not a FLIGHT_FAIL; the loss is charged as
the resource term `drone_lost_at_intercept` (weight 2). Option (b) — keep
it a flight failure — was declined. Swarm–swarm contacts are unchanged.

## 2026-09-30 — N=8 simulator faults: leave as is (user, option a)

N=8 runs 2 stacks (9 vehicles each); INVALID_SIM ~28–33 % of attempts (RTF
sag, IMU starvation, F-18); one trial exhausted its retries (candidate scored
7/8). Options offered: (a) leave, (b) retries 3 → 5 for N=8, (c) 1 stack.
User: "(a) it is, we already knew 8 would be too many drones but we needed
the proof so let it be there and complete the run." Report: state the N=8
unresolved-trial count and that affected candidates were scored on 7 trials.
