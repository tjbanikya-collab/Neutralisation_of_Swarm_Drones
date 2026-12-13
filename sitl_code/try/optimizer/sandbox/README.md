# F-17 fix sandboxes — PROPOSALS, not the flight code

Full copies of `try/` with a proposed change applied, so it can be flown
in real SITL trials without touching the real flight code (the user's
confirm-before-changes rule). Each has its own `optimizer/` harness;
results land in `<sandbox>/try/optimizer/runs/campaigns/`.

| sandbox | contains |
|---|---|
| `abc/`  | A: N-scaled patrol ring + ring spawn · B: formation lookahead cap · C: slot-assignment hysteresis |
| `abce/` | A+B+C + E: engagement stickiness (roles, sub-roles, flanks) + supports spread on a ring |

Every change is marked `PROPOSED 2026-09-21 (F-17)` in the code, and is
behaviour-neutral at its "off" config value. Once the user decides, the
accepted changes go into `try/` via a patch in `optimizer/patches/` and
these copies can be deleted. See WORKLOG §20 and DECISIONS F-17.

| `vse/`  | A + E + **virtual-structure patrol** (`patrol_mode`) |
| `vsef/` | VSE + **closing-speed guard** — the build in `patches/0004-F17-collision-fixes.PROPOSED.patch` |

Results per build: WORKLOG §20 (tables), comparison script logic in
`trial_summary.py` fields `contacts`, `avoidance`, `role_churn`, `guard_hits`.
