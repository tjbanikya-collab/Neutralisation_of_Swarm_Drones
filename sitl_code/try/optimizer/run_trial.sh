#!/usr/bin/env bash
#
# run_trial.sh -- launch one complete headless SITL trial, wait, tear it
# all down again. Replaces the ten manual terminals in readME.txt.
#
# This is the foundation every later optimizer trial runs on, so it is
# built to be re-run thousands of times unattended. Two properties matter
# more than anything else here:
#
#   1. HEADLESS. We set HEADLESS=1 and let PX4 start Gazebo itself: its
#      px4-rc.gzsim launches `gz sim -r -s` (server-only, no rendering)
#      and skips the GUI when HEADLESS is set. Do NOT "improve" this by
#      pre-starting gz here -- see the long note at stage [2/4].
#
#   2. DETERMINISTIC TEARDOWN. Every child is started (via `set -m` job
#      control) into its own process group, and we kill exactly those
#      groups on exit --
#      never a blind `pkill px4`, which would also kill a run you started
#      by hand in another terminal. An orphaned PX4 or gz server silently
#      corrupts the *next* trial (stale topics, a second vehicle already
#      on that namespace), which is the classic way an unattended
#      campaign produces garbage for hours without failing loudly.
#
# Isolation flags (--domain / --partition) exist so several trials can run
# concurrently on one machine later without seeing each other's topics.
#
# Usage:
#   ./run_trial.sh                          # N from swarm_config, 90 s
#   ./run_trial.sh -d 180 -o runs/my_trial
#   ./run_trial.sh -n 3 -d 120              # 3-drone trial
#   ./run_trial.sh -k                       # keep it alive after the run
#   ./run_trial.sh --seed 7                 # deterministic enemy RNG
#   ./run_trial.sh --enemy-spawn 42.4,42.4  # scripted engagement (scenario)
#   ./run_trial.sh --enemy 3                # enemy type: code_enemy_go<X>.py (default 2)
#   ./run_trial.sh --set rho_engage=70      # any config key (repeatable)
#   ./run_trial.sh --stop-on-kill 5         # end 5 s after a neutralization
#
set -euo pipefail

# ── Defaults ─────────────────────────────────────────────────────────────
DURATION=90
OUTDIR=""
NUM_DRONES=""
WORLD="default"
DOMAIN="${ROS_DOMAIN_ID:-0}"
PARTITION=""
KEEP=0
CONFIG=""
SETTLE=8            # seconds to let PX4/EKF settle before nodes start
NO_SWARM=0          # run the enemy alone (vehicle cross-talk isolation test)
SPAWN_CHECK=1       # abort if Gazebo disagrees with the nodes' spawn table (F-14)
SEED=""             # ENEMY_SEED for the enemy node's RNG; empty = unseeded
ENEMY_SPAWN=""      # "E,N" world ENU -- the scripted-engagement scenario
ENEMY_KIND="2"      # enemy type X -> code_enemy_goX.py (2 = original, SPEC §2)
SETS=()             # extra key=value config overrides (--set, repeatable)
STOP_ON_KILL=""     # seconds of grace after ENEMY NEUTRALIZED, then end early

TRY_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WS_SETUP="${WS_SETUP:-$HOME/uav_ws/install/setup.bash}"

usage() {
    sed -n '3,30p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'
    exit "${1:-0}"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -d|--duration)  DURATION="$2"; shift 2 ;;
        -o|--out)       OUTDIR="$2";   shift 2 ;;
        -n|--drones)    NUM_DRONES="$2"; shift 2 ;;
        -w|--world)     WORLD="$2";    shift 2 ;;
        -c|--config)    CONFIG="$2";   shift 2 ;;
        --domain)       DOMAIN="$2";   shift 2 ;;
        --partition)    PARTITION="$2"; shift 2 ;;
        -k|--keep)      KEEP=1;        shift ;;
        -s|--settle)    SETTLE="$2";   shift 2 ;;
        --no-swarm)     NO_SWARM=1;    shift ;;
        --skip-spawn-check) SPAWN_CHECK=0; shift ;;
        --seed)         SEED="$2";     shift 2 ;;
        --enemy-spawn)  ENEMY_SPAWN="$2"; shift 2 ;;
        --enemy)        ENEMY_KIND="$2"; shift 2 ;;
        --set)          SETS+=("$2");  shift 2 ;;
        --stop-on-kill) STOP_ON_KILL="$2"; shift 2 ;;
        -h|--help)      usage 0 ;;
        *) echo "unknown option: $1" >&2; usage 1 ;;
    esac
done

[[ -n "$OUTDIR" ]] || OUTDIR="$TRY_DIR/optimizer/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUTDIR"
OUTDIR="$(cd "$OUTDIR" && pwd)"

export ROS_DOMAIN_ID="$DOMAIN"
[[ -n "$PARTITION" ]] && export GZ_PARTITION="$PARTITION"

# ── Preflight ────────────────────────────────────────────────────────────
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
[[ -x "$PX4_BIN" ]]   || { echo "FATAL: PX4 not built at $PX4_BIN" >&2; exit 1; }
[[ -f "$ROS_SETUP" ]] || { echo "FATAL: no ROS at $ROS_SETUP" >&2; exit 1; }
[[ -f "$WS_SETUP" ]]  || { echo "FATAL: no workspace at $WS_SETUP" >&2; exit 1; }

# ROS's setup.bash reads variables it hasn't defined yet (AMENT_TRACE_SETUP_FILES
# and friends), which trips `set -u`, and some of its internals return
# non-zero harmlessly, which trips `set -e`. Relax both across the sourcing
# only, then restore -- the strictness is worth keeping for our own code.
set +eu
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
set -eu

command -v MicroXRCEAgent >/dev/null || {
    echo "FATAL: MicroXRCEAgent not on PATH after sourcing $WS_SETUP" >&2; exit 1; }
command -v gz >/dev/null || { echo "FATAL: gz not on PATH" >&2; exit 1; }

# Refuse to start on a dirty machine. px4-rc.gzsim ATTACHES to an
# already-running world instead of starting its own, and spawns models
# with allow_renaming:false -- so a leftover gz holding a crashed,
# inverted x500 means the new PX4 silently attaches to that wreck instead
# of getting a fresh airframe. The trial then runs to completion and
# produces confident, meaningless numbers.
#
# Bracket patterns ([p]x4) keep pgrep from matching this script itself.
#
# CHANGE 2026-09-21 (WORKLOG §16): widened beyond px4/gz. The original
# guard could not see an orphaned CONTROL NODE, and an orphaned swarm or
# enemy node is worse than a stale world: it keeps publishing setpoints
# and arm commands at 10 Hz into the NEXT trial's vehicles, so each
# vehicle has two controllers fighting over it. The run that motivated
# this (clean_z0) had every vehicle flip on takeoff; the identical config
# on a freshly booted machine flew perfectly. Also covers the XRCE agent
# (a second agent on :8888 splits the DDS bridge) and leftover
# `gz topic`/`gz model` CLI subscribers. NOTE: parallel trials will need
# this scoped per domain/partition -- today it assumes one trial at a time.
#
# Grace period first: PX4 from a just-finished trial can take ~10 s to exit.
# CHANGE 2026-09-28 (approved by user): enemy pattern go2 -> go[0-9], so a
# leftover go1/go3/go4 enemy node (--enemy X) is caught too.
STRAY_PATTERN='[p]x4_sitl_default/bin/px4|[g]z sim|[g]z topic|[g]z model|[M]icroXRCEAgent|[c]ode_swarm_go2|[c]ode_enemy_go[0-9]|[r]ecord_trial\.py|[r]ecord_groundtruth\.py|[t]akeoff_probe\.py'
for _ in $(seq 1 15); do
    pgrep -f "$STRAY_PATTERN" >/dev/null 2>&1 || break
    sleep 1
done
if pgrep -f "$STRAY_PATTERN" >/dev/null 2>&1; then
    echo "FATAL: processes from an earlier run are still alive:" >&2
    pgrep -af "$STRAY_PATTERN" | sed 's/^/         /' | cut -c1-140 >&2
    echo "       A new trial would attach to that stale world and/or be" >&2
    echo "       co-commanded by an orphaned node, producing plausible" >&2
    echo "       garbage. Clear them first:" >&2
    echo "         pkill -f '$STRAY_PATTERN'" >&2
    exit 1
fi

# If a swarm size was requested, write a config for it. Otherwise use
# whatever swarm_config already resolves to. Either way EVERY process
# below inherits the same SWARM_CONFIG, so the nodes and the spawn poses
# cannot disagree about N (SPEC.md §1.1(a)).
#
# CHANGE 2026-09-21: every per-trial override (-n, --enemy-spawn, --set)
# is merged onto the base config (-c, if any) by make_config.py and
# VALIDATED by swarm_config.load() before anything starts -- a typo'd or
# §2-frozen key aborts here instead of running a trial that silently
# ignored it.
OVERRIDES=()
[[ -n "$NUM_DRONES" ]]  && OVERRIDES+=("num_drones=$NUM_DRONES")
[[ -n "$ENEMY_SPAWN" ]] && OVERRIDES+=("enemy_spawn=[$ENEMY_SPAWN]")
OVERRIDES+=("${SETS[@]}")
if [[ ${#OVERRIDES[@]} -gt 0 ]]; then
    MERGED="$OUTDIR/swarm_config.yaml"
    python3 "$TRY_DIR/optimizer/make_config.py" --out "$MERGED" \
        ${CONFIG:+--base "$CONFIG"} "${OVERRIDES[@]}" || exit 1
    CONFIG="$MERGED"
fi
if [[ -n "$CONFIG" ]]; then
    CONFIG_ABS="$(cd "$(dirname "$CONFIG")" && pwd)/$(basename "$CONFIG")"
    export SWARM_CONFIG="$CONFIG_ABS"
fi

cd "$TRY_DIR"

# Spawn table straight from the single source of truth.
eval "$(python3 swarm_config.py --shell)"
N="$SWARM_N"
ENEMY_IDX="$SWARM_ENEMY_INDEX"

python3 swarm_config.py > "$OUTDIR/config_resolved.txt"
# CHANGE 2026-09-22 (Phase 3): EVERY parameter the trial runs with, not just
# the overrides in swarm_config.yaml. Summaries used to refill the rest from
# the defaults current at SUMMARY time -- silently wrong for any trial run
# before a default changed (F-17 changed several). metrics.py reads this.
python3 -c 'import json, swarm_config; print(json.dumps(swarm_config.load().as_dict(), indent=1, default=float))' \
    > "$OUTDIR/config_full.json"

echo "=============================================================="
echo " trial      : $(basename "$OUTDIR")"
echo " drones     : $N swarm + 1 enemy (px4_$ENEMY_IDX) = $((N+1)) vehicles"
echo " duration   : ${DURATION}s"
echo " world      : $WORLD (headless, server-only)"
echo " ROS domain : $ROS_DOMAIN_ID${PARTITION:+   gz partition: $PARTITION}"
echo " config     : ${SWARM_CONFIG:-built-in defaults}"
echo " enemy seed : ${SEED:-unseeded}"
echo " logs       : $OUTDIR"
echo "=============================================================="

# ── Child tracking + teardown ────────────────────────────────────────────
PGIDS=()
LABELS=()

# Job control ON: with `set -m`, every background job below is placed in
# its OWN process group whose PGID equals the job's PID, so `kill -- -PID`
# reliably reaches the job and everything it forked.
#
# This replaces an earlier `setsid` approach that silently did not work:
# setsid exits the moment it forks, so the recorded $! was already dead by
# teardown, `kill -0` reported "gone", and PX4 instances were never
# actually signalled -- they only exited later, incidentally. For a
# campaign of thousands of unattended trials a leaked simulator is the
# difference between a clean result and hours of contaminated ones.
set -m

start_bg() {  # start_bg <label> <logfile> <cmd...>
    local label="$1" log="$2"; shift 2
    "$@" >"$log" 2>&1 </dev/null &
    local pid=$!
    PGIDS+=("$pid")
    LABELS+=("$label")
    printf '  started %-22s pid=%-7s log=%s\n' "$label" "$pid" "$(basename "$log")"
}

TORN_DOWN=0
teardown() {
    [[ $TORN_DOWN -eq 1 ]] && return
    TORN_DOWN=1
    echo
    echo "-- teardown --"
    # Reverse order: nodes first, simulator last, so PX4 doesn't spew
    # errors about a world that vanished underneath it.
    #
    # CHANGE 2026-09-21 (WORKLOG §16): liveness is tested on the whole
    # process GROUP (`kill -0 -- -PGID`), never on the leader alone.
    # px4-rc.gzsim starts `gz sim` inside PX4 instance 0's group; PX4 exits
    # promptly on TERM but gz often does NOT (it needed SIGKILL when
    # checked by hand). The old `kill -0 $pid` saw the dead PX4 leader,
    # concluded the group was gone, skipped the KILL -- and left gz alive,
    # re-parented to systemd, holding the world the NEXT trial attaches to.
    for (( idx=${#PGIDS[@]}-1 ; idx>=0 ; idx-- )); do
        local pid="${PGIDS[idx]}" label="${LABELS[idx]}"
        if kill -0 -- "-$pid" 2>/dev/null || kill -0 "$pid" 2>/dev/null; then
            kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
            printf '  TERM %s (pgid %s)\n' "$label" "$pid"
        fi
    done
    local waited=0
    while (( waited < 8 )); do
        local alive=0
        for pid in "${PGIDS[@]}"; do kill -0 -- "-$pid" 2>/dev/null && alive=1; done
        (( alive == 0 )) && break
        sleep 1; waited=$((waited + 1))
    done
    for (( idx=${#PGIDS[@]}-1 ; idx>=0 ; idx-- )); do
        local pid="${PGIDS[idx]}" label="${LABELS[idx]}"
        if kill -0 -- "-$pid" 2>/dev/null || kill -0 "$pid" 2>/dev/null; then
            kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
            printf '  KILL %s (group survived TERM for %ss)\n' "$label" "$waited"
        fi
    done

    # Verify nothing of ours outlived the kill. Reported, not pkill'd --
    # a stray here means the next trial is contaminated and we want to
    # know loudly rather than paper over it. The wait is generous because
    # PX4 takes a few seconds to unwind; checking too eagerly reports
    # false strays that are merely mid-shutdown.
    sleep 6
    # Same pattern as the pre-flight guard (2026-09-21): orphaned nodes and
    # agents contaminate the next trial just as surely as a stale world.
    if pgrep -f "$STRAY_PATTERN" >/dev/null 2>&1; then
        echo "  WARNING: processes survived teardown -- the NEXT trial would be contaminated:"
        pgrep -af "$STRAY_PATTERN" | sed 's/^/             /' | cut -c1-140
        echo "           If you have no other SITL running by hand, clean up with:"
        echo "             pkill -f '$STRAY_PATTERN'"
    fi
    echo "-- logs in $OUTDIR --"
}
trap teardown EXIT INT TERM

wait_for() {  # wait_for <label> <timeout_s> <test-cmd...>
    local label="$1" timeout="$2"; shift 2
    local waited=0
    until "$@" >/dev/null 2>&1; do
        sleep 1; waited=$((waited+1))
        if (( waited >= timeout )); then
            echo "  TIMEOUT waiting for $label after ${timeout}s" >&2
            return 1
        fi
    done
    printf '  ready   %-22s (%ss)\n' "$label" "$waited"
}

# ── 1. micro-XRCE-DDS agent (PX4 <-> ROS 2 bridge) ───────────────────────
echo
echo "[1/4] micro-XRCE-DDS agent"
start_bg xrce-agent "$OUTDIR/xrce_agent.log" MicroXRCEAgent udp4 -p 8888
sleep 2

# ── 2. PX4 SITL instances (instance 0 brings Gazebo up with it) ──────────
#
# We deliberately do NOT pre-start `gz sim` ourselves. PX4's own
# px4-rc.gzsim already starts the server as `gz sim -r -s` -- server-only,
# no rendering -- and adds a GUI *only* when HEADLESS is unset. So
# HEADLESS=1 gets us a headless sim through the supported path, and every
# instance after the first detects the running world and attaches to it.
#
# Pre-starting gz by hand was tried and is a trap: PX4 sources
# build/.../rootfs/gz_env.sh before launching the server, which sets
# GZ_SIM_SYSTEM_PLUGIN_PATH (PX4's sensor + motor plugins) and
# GZ_SIM_SERVER_CONFIG_PATH. A gz server started without those loads the
# x500 model but none of its plugins: no IMU, no barometer, no GPS, so the
# EKF never initialises and vehicle_local_position is never published at
# all. The failure is silent and looks exactly like a topic-name problem --
# `ros2 topic list` shows the topics, because the DDS writers register
# regardless, but nothing is ever written to them.
echo
echo "[2/4] PX4 SITL x $((N+1)) (+ headless gazebo)"
cd "$PX4_DIR"
export HEADLESS=1
export PX4_SYS_AUTOSTART=4001
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD="$WORLD"
for (( i=0; i<=ENEMY_IDX; i++ )); do
    pose_var="SWARM_POSE_$i"
    pose="${!pose_var}"
    label="px4_$i"
    [[ $i -eq $ENEMY_IDX ]] && label="px4_${i}(enemy)"
    # Exported rather than prefixed onto the command, because start_bg is
    # a shell function and `env VAR=x func` cannot invoke one.
    export PX4_GZ_MODEL_POSE="$pose"
    export PX4_UXRCE_DDS_NS="px4_$i"
    start_bg "$label" "$OUTDIR/px4_$i.log" "$PX4_BIN" -i "$i" -d
    if [[ $i -eq 0 ]]; then
        # Instance 0 owns the world; everyone else must see it exist
        # before they try to spawn into it.
        wait_for "gazebo world" 90 bash -c \
            'gz topic -l 2>/dev/null | grep -q "^/world/.*/clock$"'
    fi
    sleep 2
done
unset PX4_GZ_MODEL_POSE PX4_UXRCE_DDS_NS

# ── Headless arming prerequisites ────────────────────────────────────────
# NAV_DLL_ACT=0 disables the data-link-loss failsafe, which otherwise
# blocks arming with "Preflight Fail: No connection to the GCS".
#
# That check exists because readME.txt's manual workflow runs
# QGroundControl in terminal 1 -- QGC *is* the GCS satisfying it. Running
# headless there is no GCS by design, so the check can never pass and
# every vehicle is denied arming: the trial then runs its full duration
# with all six vehicles sitting on the ground, looking merely "quiet".
#
# This is a SITL-harness setting, not a mission-spec change: it disables
# a failsafe for a datalink that does not exist in this configuration. It
# does not touch flight dynamics or anything in SPEC.md §2.
echo
echo "  configuring vehicles for headless arming (NAV_DLL_ACT=0)"
PX4_PARAM="$PX4_DIR/build/px4_sitl_default/bin/px4-param"
for (( i=0; i<=ENEMY_IDX; i++ )); do
    if "$PX4_PARAM" --instance "$i" set NAV_DLL_ACT 0 >/dev/null 2>&1; then
        printf '    px4_%s NAV_DLL_ACT=0\n' "$i"
    else
        echo "    WARNING: could not set NAV_DLL_ACT on px4_$i -- it may refuse to arm" >&2
    fi
done
cd "$TRY_DIR"

# PX4 v1.17 publishes the VERSIONED topic name: vehicle_local_position_v1.
# The unversioned name in dds_topics.yaml is what the message is called,
# not what appears on the wire. Matching a prefix rather than an exact
# name so this keeps working if the suffix bumps to _v2.
wait_for "px4_0 telemetry" 90 bash -c \
    'ros2 topic list 2>/dev/null | grep -q "^/px4_0/fmu/out/vehicle_local_position"'
wait_for "px4_${ENEMY_IDX} telemetry" 60 bash -c \
    "ros2 topic list 2>/dev/null | grep -q '^/px4_${ENEMY_IDX}/fmu/out/vehicle_local_position'"

# Record the real topic list once, as trial evidence. Cheap, and it is
# what distinguishes "wrong topic name" from "right name, no publisher".
ros2 topic list > "$OUTDIR/ros_topics.txt" 2>&1 || true

# A registered DDS writer is NOT proof of data (see the gz-plugin trap
# above). Confirm actual samples arrive before starting the control
# nodes, otherwise the trial runs to completion on frozen telemetry and
# looks merely "quiet" rather than broken.
echo
echo "[3/4] verifying telemetry actually flows"
if timeout 20 ros2 topic echo --once /px4_0/fmu/out/vehicle_local_position_v1 \
        > "$OUTDIR/first_sample.txt" 2>&1; then
    echo "  ready   px4_0 publishing real samples"
else
    echo "  FATAL: /px4_0/fmu/out/vehicle_local_position_v1 exists but no data" >&2
    echo "         (EKF not initialised -- check px4_0.log for 'Accel Sensor 0 missing')" >&2
    exit 1
fi

# ── 4. Control nodes ─────────────────────────────────────────────────────
# ── Spawn verification (F-14, added 2026-09-21) ──────────────────────────
# Ask Gazebo -- ground truth -- where every vehicle actually is, and
# compare with the spawn table the nodes will use to convert every local
# position to world frame. A mismatch silently corrupts spacing,
# collision avoidance, encirclement and the kill check itself (F-14 once
# produced a "neutralization" with the nearest real drone 8.7 m away).
echo
echo "  verifying spawn poses against the nodes' table"
if python3 optimizer/verify_spawn.py --tol 0.5 > "$OUTDIR/spawn_check.txt" 2>&1; then
    sed 's/^/    /' "$OUTDIR/spawn_check.txt" | tail -1
elif [[ $SPAWN_CHECK -eq 1 ]]; then
    sed 's/^/    /' "$OUTDIR/spawn_check.txt" >&2
    echo "FATAL: spawn check failed -- this trial's world-frame results would be wrong." >&2
    echo "       (--skip-spawn-check runs it anyway, for flight-health diagnostics ONLY)" >&2
    exit 1
else
    sed 's/^/    /' "$OUTDIR/spawn_check.txt"
    echo "  !! --skip-spawn-check: DIAGNOSTIC RUN. Flight health is meaningful;"
    echo "  !! every world-frame quantity (spacing, geometry, kills) is NOT."
    echo "DIAGNOSTIC: spawn check failed and was skipped" > "$OUTDIR/DIAGNOSTIC_ONLY"
fi

# Let the stack settle before the control nodes start commanding.
# PX4's EKF needs time to converge after the vehicle spawns, and the
# manual workflow in readME.txt has always had this gap built in --
# a human takes several seconds to switch terminals and start the
# scripts. Automation removed that pause without anyone noticing, so
# the nodes were arming into a still-converging estimator.
echo
echo "  settling for ${SETTLE}s before starting control nodes"
sleep "$SETTLE"

echo
echo "[4/4] control nodes"
# CHANGE 2026-09-21 (WORKLOG §16): single-threaded BLAS for every Python
# process below. numpy here is OpenBLAS sized to all 28 hardware threads;
# importing it burned 3.1 s of CPU in 0.19 s of wall time (1586%), and the
# three nodes starting together spiked to ~24 cores for ~2 s -- right as
# the vehicles sit armed-and-ready. With 1 thread: 0.18 s CPU, same wall
# time. Matrices here are at most (N+1)x(N+1), far below any size
# OpenBLAS would parallelise, so results are unchanged -- this only
# removes the spike, which matters doubly once trials run in parallel
# and one stack's startup would land on another stack mid-flight.
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
# Deterministic enemy RNG (added 2026-09-21, approved patch 0003): the
# same seed gives the same wander targets, jitter and patrol dwell, so
# parameter candidates can be compared on common random numbers.
if [[ -n "$SEED" ]]; then
    export ENEMY_SEED="$SEED"
    echo "enemy_seed: $SEED" >> "$OUTDIR/config_resolved.txt"
else
    unset ENEMY_SEED
fi
start_bg recorder   "$OUTDIR/recorder.log" \
    python3 optimizer/record_trial.py --out "$OUTDIR/telemetry.csv" --rate 10
# Gazebo ground truth (added 2026-09-21): true poses for the metrics that
# live in decimetres -- inter-drone separation and the kill check --
# where the estimators' per-vehicle origins are not precise enough.
start_bg groundtruth "$OUTDIR/groundtruth.log" \
    python3 optimizer/record_groundtruth.py --out "$OUTDIR/groundtruth.csv" \
        --world "$WORLD" --rate 10
if [[ $NO_SWARM -eq 0 ]]; then
    start_bg swarm-node "$OUTDIR/swarm_node.log" python3 code_swarm_go2.py
else
    # Isolation test: enemy alone, no swarm node commanding anything.
    # If the enemy still tumbles with no other controller on the bus,
    # cross-talk between vehicles is ruled out as a cause.
    echo "  --no-swarm: swarm node NOT started (isolation test)"
fi
# CHANGE 2026-09-24: enemy type selectable (user: "change one letter in the
# run and get different enemies"). go1 oblivious, go2 original (SPEC §2),
# go3 flee-nearest, go4 lure-and-juke.
ENEMY_SCRIPT="code_enemy_go${ENEMY_KIND}.py"
[[ -f "$TRY_DIR/$ENEMY_SCRIPT" ]] || { echo "no enemy script $ENEMY_SCRIPT" >&2; exit 2; }
echo "$ENEMY_KIND" > "$OUTDIR/enemy_kind.txt"
start_bg enemy-node "$OUTDIR/enemy_node.log" python3 "$ENEMY_SCRIPT"

# Sample Gazebo's real-time factor during the run. PX4 runs in LOCKSTEP
# with gz: if physics can't keep up, PX4's IMU stream starves, which shows
# up as `Accel #0 fail: TIMEOUT!`, then EKF divergence, then
# `Preflight Fail: Attitude failure` and denied arming. That whole chain
# reads like a control bug and is actually the simulator running out of
# headroom -- so measure it every trial rather than inferring it.
( for _ in $(seq 1 6); do
      sleep $(( DURATION / 6 > 0 ? DURATION / 6 : 1 ))
      gz topic -e -t /world/"$WORLD"/stats -n 1 2>/dev/null \
          | tr '\n' ' ' | sed 's/  */ /g'
      echo
  done ) > "$OUTDIR/gz_stats.txt" 2>&1 &
PGIDS+=("$!"); LABELS+=("gz-stats")

# CPU snapshot every 2 s (added 2026-09-21, WORKLOG §16). gz's RTF alone
# cannot show a starved PX4: with Gazebo there is no hard lockstep, so gz
# keeps stepping at RTF 1.0 while a PX4 instance that fell behind simply
# misses IMU samples. Per-process CPU is what can.
( while true; do date +%s; top -b -n1 -w 200 | sed -n '8,24p'; sleep 2; done ) \
    > "$OUTDIR/cpu.log" 2>&1 &
PGIDS+=("$!"); LABELS+=("cpu-sampler")

echo
echo "-- running for ${DURATION}s --"
SECONDS=0
KILL_SEEN_AT=""
while (( SECONDS < DURATION )); do
    sleep 5
    # --stop-on-kill (added 2026-09-21): a Tier-2 scripted engagement has
    # answered its question once the enemy is down; keep GRACE seconds of
    # aftermath for the metrics, then stop instead of patrolling on.
    if [[ -n "$STOP_ON_KILL" ]]; then
        if [[ -z "$KILL_SEEN_AT" ]] && grep -q "ENEMY NEUTRALIZED" "$OUTDIR/swarm_node.log" 2>/dev/null; then
            KILL_SEEN_AT=$SECONDS
            echo; echo "  neutralization seen at ${SECONDS}s -- ending in ${STOP_ON_KILL}s"
        fi
        if [[ -n "$KILL_SEEN_AT" ]] && (( SECONDS - KILL_SEEN_AT >= STOP_ON_KILL )); then
            break
        fi
    fi
    # Bail out early rather than burn the full duration if a node died.
    for label in swarm-node enemy-node; do
        for (( idx=0; idx<${#LABELS[@]}; idx++ )); do
            if [[ "${LABELS[idx]}" == "$label" ]] && ! kill -0 "${PGIDS[idx]}" 2>/dev/null; then
                echo "  !! $label exited early at ${SECONDS}s -- ending trial"
                # Structural crash marker (2026-09-21): trial_summary.py
                # treats this as FLIGHT_FAIL whatever the traceback says, so
                # a real mid-flight crash can never be excused as one of
                # rclpy's teardown shutdown races.
                echo "$label exited early at ${SECONDS}s" >> "$OUTDIR/NODE_DIED_EARLY"
                break 3
            fi
        done
    done
    printf '\r  %ss / %ss' "$SECONDS" "$DURATION"
done
echo

if [[ $KEEP -eq 1 ]]; then
    echo
    echo "--keep given: leaving everything running. Tear down with Ctrl-C."
    trap - EXIT
    trap teardown INT TERM
    wait
fi

teardown
trap - EXIT

# ── Summary ──────────────────────────────────────────────────────────────
echo
echo "=============================== SUMMARY ==============================="
S="$OUTDIR/swarm_node.log"
if [[ -f "$S" ]]; then
    echo "-- swarm node --"
    grep -m1 "Swarm node up"  "$S" || echo "  (!) never printed startup banner"
    grep -m1 "GPS-IMU init"   "$S" || echo "  (!) never initialised waypoint"
    printf '  WP advances     : %s\n' "$(grep -c "WP advanced"  "$S" || true)"
    printf '  engagements     : %s\n' "$(grep -c "Engaging enemy" "$S" || true)"
    printf '  disengagements  : %s\n' "$(grep -c "Disengaged"     "$S" || true)"
    printf '  neutralizations : %s\n' "$(grep -c "NEUTRALIZED"    "$S" || true)"
    echo "  last timing     :"
    grep "\[TIMING\]" "$S" | tail -1 | sed 's/^/     /' || echo "     (none)"
    OVER=$(grep -c "CONTROL LOOP OVERRUN" "$S" || true)
    printf '  loop overruns   : %s%s\n' "$OVER" \
        "$([[ "$OVER" -gt 0 ]] && echo '   <-- REAL-TIME BUDGET MISSED' || echo '')"
    # ExternalShutdownException is what rclpy raises when WE send SIGTERM
    # at teardown. It is expected on every clean run and must not be
    # counted as a trial failure.
    ERRS=$(grep -cE "Mode-switch error|Traceback" "$S" || true)
    # rclpy can instead die with "RCLError: failed to initialize wait set:
    # the given context is not valid" when SIGTERM lands between spin
    # iterations -- the same shutdown, just a different race (seen in
    # repeat_1, 2026-09-21). Counted as expected alongside the other.
    SHUTDOWN=$(grep -cE "ExternalShutdownException|context is not valid|rcl_shutdown already called|context is invalid" "$S" || true)
    REAL_ERRS=$(( ERRS - SHUTDOWN ))
    (( REAL_ERRS < 0 )) && REAL_ERRS=0
    printf '  errors          : %s%s\n' "$REAL_ERRS" \
        "$([[ "$SHUTDOWN" -gt 0 ]] && echo "   (+$SHUTDOWN expected shutdown exception)" || echo '')"
    # `[[ cond ]] && cmd` takes cmd's exit status, so a grep that matches
    # nothing aborts the whole summary under `set -e`. Guard explicitly.
    if [[ "$REAL_ERRS" -gt 0 ]]; then
        grep -E "Mode-switch error" "$S" | head -3 | sed 's/^/     /' || true
    fi

    # Position-data health. The swarm node's own watchdog fires when a
    # drone's position goes stale, so a large count here means the node
    # is flying on frozen/absent telemetry -- exactly the versioned-topic
    # mismatch found on 2026-09-14. Cheap to check, and it is the single
    # failure most likely to silently invalidate a whole campaign.
    STALE=$(grep -c "No position update" "$S" || true)
    if [[ "$STALE" -gt 0 ]]; then
        printf '  stale-position  : %s   <-- SWARM IS NOT RECEIVING TELEMETRY\n' "$STALE"
        echo   "                    (check topic names against: ros_topics.txt)"
    else
        printf '  stale-position  : 0\n'
    fi
fi
# Arming is the single most common silent failure: a denied vehicle sits
# on the ground for the whole trial while every other health signal looks
# fine. Surface it per-vehicle.
echo "-- vehicles --"
DENIED_TOTAL=0
for f in "$OUTDIR"/px4_*.log; do
    [[ -f "$f" ]] || continue
    v=$(basename "$f" .log)
    # `grep -c` exits 1 on zero matches and `set -o pipefail` turns that
    # into a script abort mid-summary -- hence the explicit `|| true`.
    denied=$(grep -c "Arming denied" "$f" 2>/dev/null || true)
    accel=$(grep -c "Accel #0 fail" "$f" 2>/dev/null || true)
    gcs=$(grep -c "No connection to the GCS" "$f" 2>/dev/null || true)
    DENIED_TOTAL=$(( DENIED_TOTAL + denied ))
    status='ok'
    [[ "$denied" -gt 0 ]] && status='ARMING DENIED'
    printf '  %-8s %-14s accel_timeouts=%s gcs_fail=%s\n' "$v" "$status" "$accel" "$gcs"
done
[[ "$DENIED_TOTAL" -gt 0 ]] && \
    echo "  (!) $DENIED_TOTAL vehicle(s) never armed -- trial result is not meaningful"

E="$OUTDIR/enemy_node.log"
if [[ -f "$E" ]]; then
    echo "-- enemy node --"
    grep -m1 "\[Enemy\] N=" "$E" || echo "  (!) never printed startup banner"
    grep "\[Enemy\] mode=" "$E" | tail -1 | sed 's/^/  /' || echo "  (no status lines)"
fi
echo "======================================================================="
# Machine-readable verdict for the campaign runner (added 2026-09-21).
# Never allowed to fail the trial: the raw logs are the record.
echo "-- verdict --"
python3 "$TRY_DIR/optimizer/trial_summary.py" "$OUTDIR" 2>&1 | sed 's/^/  /' || true
echo "full logs: $OUTDIR"
