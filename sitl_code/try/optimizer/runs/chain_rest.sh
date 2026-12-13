#!/bin/bash
# Chain after N=5 joint (2026-09-28, user: "chain them"). Waits for the running
# N=5 search, continues only if it completed all 10 steps, then N=3,4,6,8 joint
# and N=5 isolated. Stops at the first run that does not finish (Ctrl-C/crash).
source /opt/ros/humble/setup.bash && source ~/uav_ws/install/setup.bash
cd ~/Algorithm/sitl_code/try/optimizer
done_steps() { python3 -c "import json,sys;print(json.load(open('runs/optuna/n$1_$2_state.json'))['step'])" 2>/dev/null || echo 0; }
echo "[$(date +%T)] chain: waiting for N=5 joint (pid $1)"
while kill -0 "$1" 2>/dev/null; do sleep 30; done
[ "$(done_steps 5 joint)" = "10" ] || { echo "[$(date +%T)] chain: N=5 joint did not finish (step $(done_steps 5 joint)/10) -- stopping"; exit 1; }
for n in 3 4 6 8; do
  echo "[$(date +%T)] chain: start N=$n joint"
  python3 -u optimize.py run --n $n > runs/opt_n$n.log 2>&1 || { echo "[$(date +%T)] chain: N=$n stopped -- chain ends"; exit 1; }
done
echo "[$(date +%T)] chain: start N=5 isolated"
python3 -u optimize.py run --n 5 --mode isolated > runs/opt_n5_isolated.log 2>&1 || { echo "[$(date +%T)] chain: isolated stopped"; exit 1; }
echo "[$(date +%T)] chain: ALL DONE"
