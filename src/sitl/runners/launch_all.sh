#!/usr/bin/env bash
#
# launch_all.sh -- start one complete recording run in one go, WITH the
# Gazebo GUI, and tear everything down again on Ctrl-C.
#
#   ./launch_all.sh rec1_kill_go2          # Gazebo GUI
#   ./launch_all.sh rec1_kill_go2 --view   # + RViz2 live view (live_view.py)
#   ./launch_all.sh rec1_kill_go2 --unseeded  # enemy truly random (differs every run)
#   ./launch_all.sh rec1_kill_go2 --headless  # no Gazebo window (testing)
#   ./launch_all.sh                        # list scenarios
#
# Same start-up sequence as the optimizer harness (optimizer/run_trial.sh),
# which is what produced the trials the scenarios were picked from:
# agent -> PX4 x(N+1) (instance 0 brings up Gazebo) -> NAV_DLL_ACT=0 and
# *_AUTOCAL=0 -> (all with GZ_IP=127.0.0.1) ->
# wait for real telemetry -> settle 8 s -> swarm node + enemy node together.
# Only differences: the Gazebo GUI is shown (HEADLESS unset), and the run
# has no time limit and no stop-on-kill (you stop it with Ctrl-C).
#
# Logs: logs/<time>_<scenario>/  (swarm_node.log, enemy_node.log, px4_*.log)
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WS_SETUP="${WS_SETUP:-$HOME/uav_ws/install/setup.bash}"
SETTLE=8
HEADLESS_RUN=0
WITH_VIEW=0
UNSEEDED=0
SCEN=""
for a in "$@"; do
    case "$a" in
        --qgc)
            # CHANGE 2026-10-08 (approved by user): QGroundControl is refused.
            # With N+1 simulated vehicles it starves the simulator -- every
            # vehicle logs "Accel #0 fail: TIMEOUT!" -> "Attitude failure",
            # tumbles ("beyblading") and is never released. 4 of 4 user runs
            # with --qgc failed, 0 of 25 without; reproduced 2026-10-07 with
            # QGC as the only difference (optimizer WORKLOG §44). Not needed:
            # NAV_DLL_ACT=0 (set below, saved per instance) lets them arm.
            echo "--qgc is disabled: QGroundControl starves the simulator and the drones"
            echo "tumble instead of flying (see README_one_go.txt). Run without it."
            exit 2 ;;
        --headless) HEADLESS_RUN=1 ;;
        --view) WITH_VIEW=1 ;;
        --unseeded) UNSEEDED=1 ;;
        -h|--help) sed -n '3,19p' "$0" | sed 's/^# \?//'; exit 0 ;;
        *) SCEN="$a" ;;
    esac
done
cd "$HERE"
if [[ -z "$SCEN" ]]; then python3 set_scenario.py; exit 0; fi

# CHANGE 2026-10-13 (approved by user): keep Gazebo's message transport on
# the loopback interface. By default gz-transport uses the machine's network
# address (campus LAN) and discovers peers there; after a reboot that path
# delayed the IMU messages from Gazebo to every PX4 -> "Accel #0 fail:
# TIMEOUT!", attitude failure, drones flipping at takeoff and Gazebo's ODE
# abort. Clean parameters: 0/3 runs flew without this, 2/2 with it
# (optimizer WORKLOG §46). Every process below inherits it.
export GZ_IP=127.0.0.1

# Refuse to start on a dirty machine: a leftover gz/PX4/node would be
# attached to / co-command the new vehicles (see optimizer WORKLOG §16).
STRAY_PATTERN='[p]x4_sitl_default/bin/px4|[g]z sim|[M]icroXRCEAgent|[c]ode_swarm_go2|[c]ode_enemy_go[0-9]'
for _ in $(seq 1 10); do pgrep -f "$STRAY_PATTERN" >/dev/null || break; sleep 1; done
if pgrep -f "$STRAY_PATTERN" >/dev/null; then
    echo "FATAL: processes from an earlier run are still alive:"
    pgrep -af "$STRAY_PATTERN" | cut -c1-140 | sed 's/^/   /'
    echo "Close them first:  pkill -f '$STRAY_PATTERN'"
    exit 1
fi

# Scenario -> swarm_config.yaml (+ enemy kind / seed).
eval "$(python3 set_scenario.py "$SCEN" --env)" || exit 1
# --unseeded: no ENEMY_SEED -> the enemy's random choices differ every run
# (same spawn and enemy type, outcome no longer reproducible).
[[ $UNSEEDED -eq 1 ]] && ENEMY_SEED=""
python3 set_scenario.py "$SCEN" | sed -n '1,2p'
LOG="$HERE/logs/$(date +%Y%m%d_%H%M%S)_$SCEN"
mkdir -p "$LOG"
cp swarm_config.yaml "$LOG/"
echo "enemy_kind=$ENEMY_KIND enemy_seed=${ENEMY_SEED:-unseeded}" > "$LOG/scenario.txt"

set +eu
source "$ROS_SETUP"; source "$WS_SETUP"
set -u
eval "$(python3 swarm_config.py --shell)"
N="$SWARM_N"; ENEMY_IDX="$SWARM_ENEMY_INDEX"

PGIDS=(); LABELS=()
set -m      # every background job gets its own process group (clean teardown)
start_bg() { local label="$1" log="$2"; shift 2
    "$@" >"$log" 2>&1 </dev/null & PGIDS+=("$!"); LABELS+=("$label")
    printf '  started %-16s log=%s\n' "$label" "$(basename "$log")"; }

DONE=0
teardown() {
    [[ $DONE -eq 1 ]] && return; DONE=1
    echo; echo "-- shutting down --"
    for (( i=${#PGIDS[@]}-1; i>=0; i-- )); do kill -TERM -- "-${PGIDS[i]}" 2>/dev/null; done
    for _ in $(seq 1 8); do
        alive=0; for p in "${PGIDS[@]}"; do kill -0 -- "-$p" 2>/dev/null && alive=1; done
        (( alive == 0 )) && break; sleep 1
    done
    for p in "${PGIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
    sleep 3
    if pgrep -f "$STRAY_PATTERN" >/dev/null; then
        echo "  some processes survived; clean up with:  pkill -f '$STRAY_PATTERN'"
    else
        echo "  all clean."
    fi
    echo "  logs: $LOG"
}
trap teardown EXIT
trap 'exit 130' INT TERM

wait_for() { local label="$1" t="$2"; shift 2; local w=0
    until "$@" >/dev/null 2>&1; do sleep 1; w=$((w+1))
        (( w >= t )) && { echo "  TIMEOUT waiting for $label"; exit 1; }; done
    printf '  ready   %-16s (%ss)\n' "$label" "$w"; }

echo "[1/4] micro-XRCE-DDS agent"
start_bg xrce-agent "$LOG/xrce_agent.log" MicroXRCEAgent udp4 -p 8888
sleep 2

echo "[2/4] PX4 SITL x $((N+1)) + Gazebo (GUI)"
cd "$PX4_DIR"
if [[ $HEADLESS_RUN -eq 1 ]]; then export HEADLESS=1; else unset HEADLESS; fi
export PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=default
for (( i=0; i<=ENEMY_IDX; i++ )); do
    pv="SWARM_POSE_$i"; label="px4_$i"; [[ $i -eq $ENEMY_IDX ]] && label="px4_$i(enemy)"
    export PX4_GZ_MODEL_POSE="${!pv}" PX4_UXRCE_DDS_NS="px4_$i"
    start_bg "$label" "$LOG/px4_$i.log" ./build/px4_sitl_default/bin/px4 -i "$i" -d
    [[ $i -eq 0 ]] && wait_for "gazebo world" 120 bash -c 'gz topic -l 2>/dev/null | grep -q "^/world/.*/clock$"'
    sleep 2
done
unset PX4_GZ_MODEL_POSE PX4_UXRCE_DDS_NS
# No GCS needed to arm (and QGC must NOT be used -- see --qgc above).
for (( i=0; i<=ENEMY_IDX; i++ )); do
    ./build/px4_sitl_default/bin/px4-param --instance "$i" set NAV_DLL_ACT 0 >/dev/null 2>&1 \
        || echo "  WARNING: could not set NAV_DLL_ACT on px4_$i"
    # CHANGE 2026-10-13 (approved by user): do not save in-flight bias
    # estimates as calibration. PX4 does so at disarm by default; a drone
    # that tumbled saves garbage biases and starts the NEXT run with them
    # ("High Accelerometer Bias", "Compass needs calibration") -> it flips
    # again -> saves more garbage. Same flight on a clean start; only the
    # carry-over between runs is cut (optimizer WORKLOG §46).
    for p in SENS_IMU_AUTOCAL SENS_MAG_AUTOCAL SENS_BAR_AUTOCAL; do
        ./build/px4_sitl_default/bin/px4-param --instance "$i" set "$p" 0 >/dev/null 2>&1 \
            || echo "  WARNING: could not set $p on px4_$i"
    done
done
cd "$HERE"

echo "[3/4] waiting for telemetry"
wait_for "px4_0 topics" 90 bash -c 'ros2 topic list 2>/dev/null | grep -q "^/px4_0/fmu/out/vehicle_local_position"'
wait_for "px4_$ENEMY_IDX topics" 60 bash -c "ros2 topic list 2>/dev/null | grep -q '^/px4_$ENEMY_IDX/fmu/out/vehicle_local_position'"
timeout 20 ros2 topic echo --once /px4_0/fmu/out/vehicle_local_position_v1 >/dev/null 2>&1 \
    || { echo "  FATAL: px4_0 publishes no data (EKF not up) -- see $LOG/px4_0.log"; exit 1; }
if [[ $WITH_VIEW -eq 1 ]]; then
    # RViz2 live view of Gazebo's true poses (passive; see live_view.py).
    start_bg live-view "$LOG/live_view.log" env OPENBLAS_NUM_THREADS=1 python3 live_view.py
    start_bg rviz2 "$LOG/rviz2.log" rviz2 -d live_view.rviz
fi
ev="SWARM_POSE_$ENEMY_IDX"; echo "  spawn: N=$N swarm drones, enemy px4_$ENEMY_IDX at ${!ev}"
echo "  settling ${SETTLE}s (EKF convergence) -- start your screen recording now"
sleep "$SETTLE"

echo "[4/4] control nodes: swarm + enemy_$ENEMY_KIND (seed ${ENEMY_SEED:-none: unseeded, random every run})"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
start_bg swarm-node "$LOG/swarm_node.log" python3 code_swarm_go2.py
if [[ -n "$ENEMY_SEED" ]]; then
    start_bg enemy-node "$LOG/enemy_node.log" env ENEMY_SEED="$ENEMY_SEED" python3 "code_enemy_go$ENEMY_KIND.py"
else
    start_bg enemy-node "$LOG/enemy_node.log" env -u ENEMY_SEED python3 "code_enemy_go$ENEMY_KIND.py"
fi

echo
echo "== running. Key events below (full logs in $LOG). Ctrl-C to stop everything. =="
# Foreground job: Ctrl-C stops the tail, then teardown runs.
tail -n +1 -F "$LOG/swarm_node.log" 2>/dev/null \
    | grep --line-buffered -E "Swarm node up|airborne|WP advanced|Engaging|Disengaged|NEUTRALIZED|ERROR|Traceback|OVERRUN"
exit 0
