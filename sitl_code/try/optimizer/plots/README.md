# plots/

Graphs and figures, kept for the final write-up.

## Rule: every plot ships with its inference

A figure with no stated conclusion is unusable six weeks later — nobody
remembers what it was supposed to show. So for each `<name>.png` there is
a `<name>.md` saying, in a few lines:

- what is plotted (axes, units, which run it came from)
- what it shows
- what follows from that — the decision or conclusion it supports

If a plot turned out to show nothing useful, say so in its note and keep
it. Knowing a hypothesis was tested and rejected is worth as much as the
result that stuck; several hours today went into re-deriving things that
had already been ruled out informally.

## Naming

```
<topic>_<run-or-N>.png        e.g. solver_cost_vs_n.png
<topic>_<run-or-N>.md         its inference note
```

Reference the source run in `../runs/` by name so the figure can be
regenerated.

## Planned figures

From the SPEC §7 deliverables:

- [ ] Solver cost vs N — brute force vs Hungarian (data already exists in
      `RESULTS.md` §2.1; not yet plotted)
- [ ] Control-loop time vs N, against the 100 ms budget
- [ ] Encirclement angular spread over time, for a successful vs a failed
      engagement
- [ ] Each tuned parameter's optimum vs N (SPEC §7 trend graphs)
- [ ] Pareto front: neutralization capability vs resource use vs
      recoverability
- [ ] Joint vs isolated optimization comparison (SPEC §4)
