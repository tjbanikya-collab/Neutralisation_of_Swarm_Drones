# results/

Final numbers in machine-readable form. `../RESULTS.md` is the written
summary; this folder holds the data behind it.

Keep the two in sync: every table in `RESULTS.md` should have its source
data here, so a number can be re-checked or re-plotted without re-running
a trial.

## Convention

| File | Contents |
|---|---|
| `<topic>.csv` | tabular data (one row per trial / per N / per parameter set) |
| `<topic>.json` | structured results (optimal parameter sets, Pareto points) |
| `<topic>.md` | provenance: which runs produced it, when, under what config |

Always record **which run directory** in `../runs/` produced a number.
Trials are cheap to re-run but impossible to interpret later without
knowing the config they came from — particularly N, the parameter set,
and whether the trial was Tier 2 (scripted) or Tier 3 (full mission).

## Tier labelling is mandatory

Per SPEC §0, a result's tier determines whether it may be reported:

- **Tier 1** (Python proxy) — screening only, **never reportable**
- **Tier 2** (real stack, scripted engagement) — reportable
- **Tier 3** (real stack, full mission) — reportable

Every row must carry its tier. An unlabelled number is unusable, because
there is no way to tell afterwards whether it is allowed to inform a
decision.

## Current contents

Nothing yet — no optimization has run. The engineering measurements taken
so far live inline in `../RESULTS.md` §2 and are reproducible via
`python3 ../bench_assignment.py`.
