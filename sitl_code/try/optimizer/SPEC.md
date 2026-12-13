# Prompt for Claude Code: Build the Real Outer-Loop Optimizer for the Neutralization Swarm


## 0. What "outer-loop optimizer" means here — read this before writing any code

An outer-loop optimizer wraps the REAL system as a black box:

```
propose params (theta) -> apply to the REAL ROS 2 nodes (SetParameters /
Params class) -> reset the REAL Gazebo world + REAL PX4 SITL instances ->
run a REAL trial, streaming REAL topics -> compute a scalar cost from
that REAL data -> update the search -> repeat
```

**Do not build a hand-rolled Python re-implementation of the swarm/enemy
logic and optimize that instead.** A fast Python proxy of the control
laws is not the same system as the one that will fly — differences in
timing, message plumbing, and real ROS 2/PX4 behavior are exactly the
things an outer-loop optimizer is supposed to catch, and a proxy hides
them by construction. If you build any lightweight proxy at all, it may
only be used for a cheap pre-filter, it must be validated against the
real system on a handful of matched trials before being trusted for
anything, and every optimizer run whose result will actually inform a
parameter change must be against the real ROS 2 + Gazebo + PX4 stack.

**Do not touch mission specs to make the optimizer's numbers look
better.** This has happened before and it was wrong. See Section 2 for
the explicit frozen list. If the swarm structurally cannot achieve good
values on some metric without violating a frozen spec, that is a
finding to report, not a variable to change.

---

## 1. Repo context (verified by direct inspection — don't rediscover this)

Files: `code_swarm_go2.py` (swarm ROS 2 node, `Params.NUM_DRONES = 5`
currently), `code_enemy_go2.py` (enemy ROS 2 node), `role_allocation.py`,
`patrol_behaviour.py`, `Neutralization_Behaviour.py`, `PP_FF.py`,
`Deviated_Pursuit.py`, `camera_cueing.py`, `lidar_perception.py`,
`drone_profiles.py`, `gps_imu_sim.py`. Control loop runs at `DT=0.1s`
(10 Hz) via `self.create_timer(self.p.DT, self.control_loop)`, etc. — this is
a hard real-time budget per tick, referenced repeatedly below.

`Neutralization_Behaviour.execute_neutralization` returns
`(vel_cmds, roles, sub_roles)`. Role codes: `0=transit, 1=attacker,
2=support, 3=anchor`. Movement law is chosen by
`decision_movement(risk_trail)`: `'DP'` (deviated-pursuit / cutoff
geometry, meant to corner) if `risk_trail >= 0.5`, else `'PP'` (pure
pursuit / feints, `PP_FF.py`). Attacker sub-roles (`main`/`wing`/`faker`)
come from `role_allocation.assign_attacker_subroles`.

### 1.1 Two blockers you must fix BEFORE any N-drones sweep can run safely

These are not optional prerequisites — skipping them will produce
either silently-wrong trials or real-time failures that look like bad
tuning results.

**(a) `NUM_DRONES` is not a single source of truth.**
`code_swarm_go2.py` reads `Params.NUM_DRONES`. `code_enemy_go2.py`
independently hardcodes `5` in `swarm_pos` dict comprehension, the
`for i in range(5)` subscription loop, and `dpos_2d = np.column_stack(
[self.swarm_pos[i] for i in range(5)])`. `gps_imu_sim.DRONE_SPAWN_ENU`
has exactly 5 `px4_i` entries + 1 enemy entry. Whatever launch
file/script spawns the actual PX4 SITL instances + Gazebo models
presumably also hardcodes a vehicle count. **Before sweeping N**: make
`NUM_DRONES` a single parameter (e.g. a ROS 2 launch argument or a
shared config file both nodes and the launch script read at startup),
thread it through `code_enemy_go2.py` properly, and make
`gps_imu_sim.DRONE_SPAWN_ENU` generate spawn positions for arbitrary N
instead of a literal dict. Find and parameterize the launch
file(s)/world file(s) that instantiate the PX4 SITL processes — this is
almost certainly the most invasive part of this whole prerequisite and
should be scoped and reported back before proceeding.

**(b) `role_allocation.assign_roles` and
`patrol_behaviour.calculate_dynamic_formation` both brute-force
`itertools.permutations(range(N))` every single tick, at 10 Hz.**
Fine at N=4-5 (24-120 perms). At N=8 (40,320 perms, computed twice per
tick, in Python, inside a 100ms budget) this will very plausibly miss
the control loop's timer deadline, which can cascade into PX4 offboard
heartbeat loss and fail-safe RTL mid-trial — a solver-performance
artifact that would masquerade as "the swarm doesn't corner well at
N=8." Replace both with `scipy.optimize.linear_sum_assignment`
(Hungarian algorithm) — it is an exact optimum for this cost-matrix
assignment problem (not an approximation), and is polynomial instead of
factorial. **Validate the replacement before trusting anything built on
top of it**: at the current N=5 (and at N=4 for a second check), the
new assignment must reproduce the exact same optimal cost as the
existing brute-force code on at least 200 randomized drone/enemy
position trials. Write this as an actual automated check
(`test_assignment_matches_bruteforce.py`) that must pass before the
optimizer is allowed to run, not a one-off manual spot check. Also
measure and log per-tick wall-clock time of `control_loop()` across the
N range you intend to sweep, and treat any N where it exceeds, say, 50%
of the 100ms budget as a hardware/algorithm limit to report, not to
paper over by continuing anyway.

---

## 2. Frozen mission specs — DO NOT SEARCH OR CHANGE THESE

| Spec | Value | Why it's frozen |
|---|---|---|
| `v_max` (drone) | 10.0 m/s | Platform spec. This is a defensive neutralization capability, not a speed contest against the intruder — giving drones a speed edge to improve metrics answers a different, easier question than the one being asked. |
| Enemy `v_max`, `rho_det`, flee/wander behavior | as currently coded | The intruder's behavior is the thing being defended against, not a tunable. |
| `rho_kill` | 2.5 m | Mission-defined lethality/neutralization range, not a tuning knob. |
| Patrol route (`SWARM_CHECKPOINTS`) | as currently coded | Mission-defined patrol mission, independent of the neutralization sub-problem. |
| Arena bounds | as currently coded | Environment spec. |
| `DT` (10 Hz control loop) | 0.1s | Platform/timing spec. |

If a result anywhere in this work would only look good by changing one
of these, stop and report it instead of changing it.

---

## 3. The 7 variable groups to optimize

All of these interact (Section 4) — do not tune them as 7 independent
one-at-a-time sweeps and call it done.

**1. Camera-yaw rate** (`Params.k_yaw`, `Params.omega_max`) — must not
cause the drone to visibly derail from its intended path, must not be
so conservative that confirmation (`confirm_ticks` dwell) wastes usable
engagement time, and per the original report's finding, must not fire
**while the drone is still climbing to hold altitude** — add and tune
against a proper flight-phase gate (yaw cueing only permitted once a
drone is at stable hold altitude within tolerance), and confirm this
against real PX4 altitude/velocity state, not a simulated proxy. Also:
"the yawing is occurring when the swarm is in motion" — clarify and
verify against real telemetry whether cueing should require the swarm
(or the cued drone) to already be in translational motion / stable
patrol or engagement flight, as distinct from the takeoff-phase gate;
treat these as two separate, both-real conditions to check for, not one.

**2. Formation-risk / futility hysteresis** (`risk_trail` thresholds,
`futility_cal` thresholds, `rho_engage`/`rho_disengage`) — decide how
close the enemy must be to commit to neutralization, and when pursuit
should stop. **Both entry and exit thresholds for `risk_trail` and
`futility` must be evaluated and set as a genuine two-sided dead-band**
(separate, stricter entry values vs. looser exit values) — the current
code (`code_swarm_go2.py` lines ~315-329) uses the *same* single-sided
thresholds (`risk_trail >= 0.85`, `futility > 0.7`) for both entering
and exiting, and additionally re-checks the confirm-dwell flag
(`not self._confirmed`) on both the entry AND exit branches, which can
cause the swarm to abort an engagement it just entered. Both of these
are real, currently-unfixed behaviors, not hypothetical — verify them
against live telemetry, then fix. **This must be re-derived per swarm
size, not tuned once at a fixed N** — a 3-drone swarm and an 8-drone
swarm have different achievable engagement geometries and should not
share one hysteresis tuning by default; confirm whether they converge
to similar values or genuinely differ before assuming either answer.

**3. Guidance-law constants** (deviated-pursuit/PP offset angles
`ALPHA_WING`, `ALPHA_FAKER`, cutoff-radius scaling in
`Neutralization_Behaviour.execute_neutralization`
(`cutoff_radius = clip(rho_det_max * 0.15, 4, 12)`), the DP/PP switch
threshold in `decision_movement`) — this is multi-part, address all three:
   - **(a) Pre-attack formation.** Before attackers commit to
     main/wing/faker pursuit, the attacking subgroup should arrive at a
     coherent cornering formation first, rather than each attacker
     independently computing a guidance-law output from raw relative
     geometry and drifting into position as an accident of the math (as
     the current code does — there is no explicit "form up before
     attacking" phase). Design and implement one, sized to the number
     of attackers currently assigned (which itself depends on N —
     Section 4), and verify it actually produces coherent arrival
     rather than more uncoordinated drift.
   - **(b) The deviation angles and cutoff math themselves** —
     `ALPHA_WING`, `ALPHA_FAKER`, `cutoff_radius_scale` — tune these
     against a real encirclement/cornering measure (see Section 5), not
     against raw closing distance or neutralization count.
   - **(c) Best-fit role selection** — verify `_role_cost` and
     `assign_attacker_subroles`'s distance-ranking approach actually
     produces sensible main/wing/faker assignments across the N range,
     including whether the "nearest half of the remainder -> wing"
     split in `assign_attacker_subroles` still makes sense at larger N
     (e.g. is a fixed ~50/50 wing/faker split among non-main attackers
     still right at N=8 attackers vs. N=2?).
   - Flag anything else you find in this guidance-law layer that looks
     like it needs attention, even if not explicitly named above.

**4. Formation the swarm holds in general** — both patrol formation
(`patrol_behaviour.calculate_dynamic_formation`'s n-gon) and
pre-attack/attacking formation (item 3a), and how camera boresight
coverage (`cam_boresights`, currently evenly spaced `2*pi*i/n`) should
depend on both N and which formation is currently held — verify the
boresight distribution still gives good coverage under the attack
formation from 3a, not just the patrol n-gon.

**5. Transition motion into attack formation, pre-commitment** — the
motion the swarm executes moving from patrol formation into attack
formation, before actually committing to neutralization guidance laws.
Tune/verify this is smooth and doesn't overshoot, oscillate, or trigger
spurious collision-avoidance activation during the transition itself.

**6. PP/DP guidance-law switching** — when `decision_movement`'s
`risk_trail >= 0.5` threshold should trigger the switch from pursuit
(PP) to cutoff/cornering (DP) geometry, in each direction, and whether
this too should depend on N.

---

## 4. Why these are coupled, and the search strategy this requires

None of the 7 groups above can be tuned independently and composed —
they interact directly:
- Hysteresis (group 2) determines how much time the swarm gets to
  execute a cornering geometry (group 3) before either neutralizing or
  aborting — too tight a hysteresis window and no guidance-law tuning
  can matter because engagements never last long enough to corner.
- Formation size/shape (groups 4-5) depends on how many attackers
  vs. support/anchor drones exist, which depends on N and on
  `_team_composition`'s risk-based split (group 2's `risk_trail`
  feeding back into group 3's team composition).
- Yaw-rate tuning (group 1) affects how quickly a detection is
  confirmed, which affects how much runway groups 2-3 have before the
  enemy is already close/fleeing.
- All of the above plausibly have different optima at different N
  (explicitly required to check per items 1 and 2).

**Required structure**: an outer sweep over N (item 1's Pareto study),
and for each candidate N, an inner joint/iterative optimization over
groups 1-3+5-6 together — e.g. block-coordinate ascent that cycles
through the groups repeatedly (tune yaw with hysteresis/guidance fixed,
then hysteresis with the new yaw value fixed, then guidance constants,
then back to yaw, for several full cycles) rather than a single
one-shot pass over each group. Report whether the joint optimum at a
given N noticeably differs from doing each group once in isolation —
that comparison is itself a required deliverable, since it's the direct
evidence for whether the coupling actually matters in practice or is
mostly theoretical.

---

## 5. Metrics and cost function requirements

Do not use raw "number of times neutralized" as the primary metric —
it's sparse/binary over a handful of trials and encourages exactly the
speed-cheating mistake from Section 0. Use dense, continuous,
geometry-based metrics computed every tick, e.g.:
- An actual encirclement/cornering measure: the angular spread of
  attacker bearings around the enemy (large gaps = tail chase failure,
  small/even gaps = true cornering) — not just closing distance, which
  can be small even in a pure tail chase.
- Path/formation deviation during transition and engagement.
- Yaw-command saturation and any measurable path derailment correlated
  with it.
- Count and cause of mode-switch transitions (confirms hysteresis
  quality, not just final outcome).
- Formation/inter-drone spacing safety margin throughout.
- **Recoverability**: when neutralization is not achieved and the
  swarm must abort, measure how cleanly and quickly it returns to the
  original patrol mission (time to resume patrol formation, distance/
  time lost relative to where the patrol would have been undisturbed) —
  this is an explicit required metric for item 1's Pareto study, not
  just "did it neutralize."
- Resource use (engaged time, drones committed) for the Pareto front
  against neutralization capability.

---

## 6. Validation requirements — before any real optimization run

1. Confirm the Section 1.1(b) assignment-algorithm replacement matches
   brute force exactly (automated test, not a manual spot check).
2. Confirm `NUM_DRONES` actually propagates consistently across
   `code_swarm_go2.py`, `code_enemy_go2.py`, `gps_imu_sim.py`, and the
   launch/spawn configuration, for at least 3 different N values,
   before starting any N-sweep.
3. Run a small number of dry-run trials at production defaults and
   confirm: no exceptions, no control-loop timer overruns, no PX4
   fail-safe triggers, sensible (non-NaN, non-exploding) telemetry
   throughout.
4. Only then proceed to the actual optimization runs.

---

## 7. Deliverables

- Validation report (Section 6).
- Per-N optimal parameter sets for all 7 groups.
- Pareto front: neutralization capability vs. resource use vs.
  recoverability, across N (item 1).
- Trend graphs: each tuned parameter's optimal value vs. N (to show
  whether/how much groups 2, 3, 4, 6 genuinely depend on swarm size).
- The joint-vs-isolated coupling comparison from Section 4.
- A short written list of anything found in the Neutralization layer
  specifically (independent of the patrol/enemy mission) that looks
  like it would benefit from optimization but wasn't explicitly named
  in Section 3 — **do not silently tune these; list them and stop for
  confirmation before touching them.** Candidates already visible from
  inspection, for reference (not a complete or approved list):
  `confirm_ticks` dwell duration, the anchor/support midpoint tactic in
  `execute_neutralization`'s role==2 branch, `feint_wavy` vs.
  `feint_return` alternation logic (currently a hardcoded
  `drone_idx % 2` split), collision-avoidance gains (`rho_safe`,
  `rho_obs_safe`, and their repulsion weights `2.0`/`5.0`), and
  `formation_d`.

## 8. Explicit do-not list

- Do not change any spec in Section 2's table.
- Do not optimize against a hand-written proxy of the ROS 2 system as
  the primary evidence for a result (Section 0).
- Do not sweep `NUM_DRONES` before completing Section 1.1's two fixes.
- Do not report a single "best" parameter set across all N without the
  per-N breakdown — item 2 explicitly requires checking whether the
  answer depends on swarm size, not assuming one global answer.
- Do not tune anything in Section 7's "found but not requested" list
  without stopping for confirmation first.
