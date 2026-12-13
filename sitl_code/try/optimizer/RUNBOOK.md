# Runbook — running the per-N searches (Phase 4)

Written 2026-09-28, after the smoke search passed. Step by step, for the
person at the keyboard. Background: `docs/explainer/optimizer_explainer.pdf` §7, §10.

Each joint search (one N) takes about **9–10 h**. All of them: ~2–2.5 days.
Only **one search at a time**: they share the 4 simulator stacks.

---

## 0. Once: install tmux

tmux keeps the search running when the terminal window is closed.

    sudo apt install tmux

Also stop the PC from sleeping: Settings → Power → Automatic Suspend → Off
(or prefix the run command with `systemd-inhibit --what=sleep:idle`).

## Note: the N=5 run started 2026-09-28 16:46 is NOT in tmux

Claude launched it detached while you were away. Watch and control it with:

    tail -f ~/Algorithm/sitl_code/try/optimizer/runs/opt_n5.log      # live (Ctrl-C only stops tail)
    python3 optimize.py show --n 5                                   # summary
    kill -INT $(pgrep -f "^python3 -u optimize.py")                  # = Ctrl-C (stop cleanly)

Resuming after a stop is the normal step 6 (in tmux this time).

**Chained (user, 2026-09-28):** `runs/chain_rest.sh` waits for N=5 joint to
finish all 10 steps, then runs N=3, 4, 6, 8 joint and N=5 isolated, one after
another (logs `runs/opt_n{N}.log`, `runs/opt_n5_isolated.log`, chain progress
in `runs/chain.log`). It stops at the first run that does not finish. To stop
everything: first `pkill -f chain_rest.sh` (so nothing new starts), then the
`kill -INT` above for the running search.

## 1. Before every start: machine is clean

    pgrep -fa "[p]x4_sitl_default/bin/px4|[g]z sim|[M]icroXRCEAgent|[o]ptimize\.py" || echo clean

Must print `clean`. If not, a previous run is still going (step 5) or left
something behind (step 7).

## 2. Start N = 5

    tmux new -s opt

Inside the tmux window:

    source /opt/ros/humble/setup.bash
    source ~/uav_ws/install/setup.bash
    cd ~/Algorithm/sitl_code/try/optimizer
    python3 optimize.py run --n 5

Within ~1 min you should see `== n5_joint_c1_yaw (step 1/10)` and then
`start slot 1 …` lines, one every 20 s.

**Leave it:** press `Ctrl-b`, then `d`. The search keeps running. You can
close the terminal.

## 3. Check on it (any time, any terminal)

Look at the live window:

    tmux attach -t opt          # leave again with Ctrl-b then d

Or a summary without attaching:

    cd ~/Algorithm/sitl_code/try/optimizer
    python3 optimize.py show --n 5

`show` prints one line per finished block (best cost, incumbent cost,
adopted or not, the confirmation numbers) and the current best parameters
next to their defaults.

What is normal in the live window:
- `INVALID_SIM -> retry` now and then (simulator hiccup; retried automatically).
- `FLIGHT_FAIL … mid-air collision` sometimes — that is a real result, scored.
- `… confirm: best … incumbent …` at the end of a block — the winner being re-flown.
- `ExternalShutdownException` / `RCLError` text in trial logs — normal teardown noise.

What is NOT normal: the same trial failing `INVALID_SIM` 4 times in a row, or
no new `end` line for more than ~10 minutes. Then do step 5 and tell Claude.

## 4. When N = 5 finishes

The window prints a JSON block with `"incumbent_cost"` and the parameters,
and returns to the prompt. Then queue the rest in the same tmux window:

    for n in 3 4 6 8; do python3 optimize.py run --n $n || break; done

(`|| break`: if you stop one with Ctrl-C, the loop stops instead of starting the next N.)

After the last one finishes, the isolated comparison:

    python3 optimize.py run --n 5 --mode isolated

## 5. Stopping (e.g. you need the PC)

Attach (`tmux attach -t opt`) and press **Ctrl-C once**. Wait until the
prompt returns (up to ~30 s — it shuts every stack down). A traceback ending
in `KeyboardInterrupt: campaign … interrupted` is expected. Then step 1 to
confirm clean.

## 6. Resuming

Exactly the same command as before (step 2 lines, then e.g.
`python3 optimize.py run --n 5`). It continues from the saved block and
re-flies only the unfinished trials of the interrupted batch — you should
see `… N already final` in the first campaign line.

## 7. If something was left behind

Only if step 1 does not print `clean` and no search is running:

    pkill -9 -f "unshare --user --map-root-user" ; sleep 5
    pgrep -fa "[p]x4_sitl_default/bin/px4|[g]z sim|[M]icroXRCEAgent" || echo clean

(`unshare` ignores polite signals by design; -9 takes its whole namespace down.)

## Rules while a search runs

- Do not edit flight code, `search_space.yaml`, `optimize.yaml` or
  `cost_weights.yaml`. The comparison against the incumbent assumes the
  system and the evaluation set do not change mid-search.
- Do not start a second search or other simulator runs.
- Reading files, writing the report, and `show` are all fine.

## Where the results are

- `runs/optuna/n{N}_joint_state.json` — history + best parameters per N
  (`show` reads this).
- `runs/optuna/n{N}_joint.db` — every candidate (Optuna SQLite).
- `runs/campaigns/opt/n{N}/` — every trial's raw data.
- After the searches: validation + Pareto + trend graphs (Claude).
