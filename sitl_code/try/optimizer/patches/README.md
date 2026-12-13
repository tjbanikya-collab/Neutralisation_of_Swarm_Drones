# patches/

Diffs of every change made to the existing flight code, kept here so they
can be committed once the repo is under version control.

**The repo is not currently a git repository.** That has already cost
real time twice: when the `_v1` topic regression appeared, and again
when tracing when the offboard mode flags were last touched — both
questions a `git log -S` would have answered instantly. Until `git init`
happens, this folder is the change record.

## Contents

| Patch | Covers |
|---|---|
| `0001-phase1-and-flight-fixes.patch` | Everything from 2026-09-14: SPEC §1.1(a)+(b) prerequisites, and flight bugs F-2 through F-5. |
| `0002-F14-spawn-pose-east-north-order.patch` | F-14: `SWARM_POSE_i` emitted as `east,north,z` (applied 2026-09-21). |
| `0003-enemy-seed.patch` | `ENEMY_SEED` env var seeds the enemy's wander (applied 2026-09-21). |
| `0004-F17-collision-fixes.patch` | F-17: N-scaled ring + ring spawn, virtual-structure patrol, role/sub-role hysteresis, support ring, closing-speed guard (applied 2026-09-21; originals in `backup_pre_0004/`). |
| `0005-disengage-cause-logging.patch` | Phase 3: `Engaging`/`Disengaged` log lines carry the cause and risk_trail/futility values. Logging only (applied 2026-09-22; original in `backup_pre_0005/`). |
| `0006-F19-yawspeed-enu-to-ned.patch` | F-19: cue yaw rate negated at publish (ENU → PX4 NED); cueing previously turned cameras away from the target (applied 2026-09-22; original in `backup_pre_0006/`). |
| `0007-risk-trail-band-15-100.patch` | risk_trail band 15–60 m (/45) → 15–100 m (/85), user's definition (applied 2026-09-24; original in `backup_pre_0007/`). |
| `0008-futility-progress-range-dp-wing-blocking.patch` | Futility: progress term replaces enemy-heading term, dist scale 100, dead-band 0.7/0.8; PP/DP switch on range with dead-band (dead `dp_switch_*` keys removed); team-reduction threshold from config; wing blocking (`wing_mode: block`) with tangent routing + intercept closing; fakers hold during positioning (applied 2026-09-24; originals in `backup_pre_0008/`). |

Baseline is `../../../try_backup_20260914/` — a copy of the code taken
before any edits that day.

## Regenerating

```bash
cd /home/tanjoy/Algorithm/sitl_code
diff -ruN --exclude=__pycache__ --exclude=optimizer --exclude=runs \
     try_backup_20260914 try > try/optimizer/patches/0001-phase1-and-flight-fixes.patch
```

## Applying to a clean checkout

```bash
cd /path/to/clean/try && patch -p1 < 0001-phase1-and-flight-fixes.patch
```

## Once git exists

Recommended commit split, so the bug fixes are reviewable independently
of the refactor:

1. `fix: subscribe to versioned vehicle_local_position_v1` (F-2)
2. `fix: enable position control flag for altitude hold` (F-3)
3. `fix: reject invalid/NaN PX4 position samples` (F-4)
4. `fix: retry arming until VehicleStatus confirms armed` (F-5)
5. `perf: Hungarian assignment instead of brute-force permutations` (§1.1(b))
6. `refactor: single source of truth for NUM_DRONES` (§1.1(a))

Each of 1–4 is an independent bug fix worth keeping separate — they are
the changes most likely to matter to anyone else running this code, and
the ones most at risk of being silently reverted. F-2 in particular has
regressed once already.

## 0010 — F-21: patrol slot assignment re-solved at mission release (2026-10-01, approved by user)

`0010-F21-patrol-assignment-at-release.patch` (backup: `backup_pre_0010/`).
`patrol_behaviour.reset_patrol_assignment()`; `code_swarm_go2.py` calls it
when a drone's flight-phase gate opens and keeps that drone's horizontal
command at zero for that one tick. Before: the assignment was solved on
the first control tick (ground, placeholder positions) and held → drones
crossed at release (WORKLOG §38). Applied AFTER all Phase 4 searches and
validation_opt (user: "do not change it mid test"); every search /
validation result before it carries the bug. Offline: all 256 scrambled
assignments (N=5/6/8) corrected.
Part 2 (same day, approved): the gate also resets `_prev_vel_cmd` to zero
while a drone is not airborne -- the slew limiter had stored the un-gated
(wrong-slot) patrol command during the climb (WORKLOG §41).
