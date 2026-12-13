#!/usr/bin/env bash
# One-vehicle takeoff probe (WORKLOG §16). Clean machine -> XRCE agent ->
# one PX4 + headless Gazebo -> takeoff_probe.py in the chosen mode ->
# teardown. Also samples Gazebo's GROUND-TRUTH pose every 0.5 s, because
# when the estimator is the thing in doubt, its own numbers can't referee.
#
#   optimizer/probe_takeoff.sh <label> <pose "n,e,z"> <probe args...>
#   e.g. optimizer/probe_takeoff.sh native0 "0,0,0" --mode native
#
#   EXTRA=k  also start k IDLE vehicles (instances 1..k, trial spawn poses
#            from swarm_config) that never arm -- tests whether merely
#            sharing the world with other stacks degrades vehicle 0.
#            The probe still flies only instance 0.
#   FLY_ALL=1  with EXTRA: fly EVERY instance simultaneously, one probe
#            process each (probe_<i>.csv) -- simultaneous multi-vehicle
#            takeoff with none of our mission nodes involved.
#
# Output: optimizer/runs/probe_<label>/{px4.log,probe.csv,probe.log,gt_pose.log}
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LABEL="$1"; POSE="$2"; shift 2
OUT="$HERE/runs/probe_$LABEL"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
mkdir -p "$OUT"

# Refuse a dirty machine: px4-rc.gzsim attaches to an already-running world
# with allow_renaming=false, so a leftover gz hands us somebody's wreck
# (WORKLOG §13). Bracketed patterns so pgrep doesn't match this shell.
# Grace period first: a previous run's PX4 can take ~10 s to finish exiting.
for _ in $(seq 1 15); do
    pgrep -f "[p]x4_sitl_default/bin/px4|[g]z sim|[M]icroXRCEAgent" >/dev/null || break
    sleep 1
done
if pgrep -f "[p]x4_sitl_default/bin/px4" >/dev/null || pgrep -f "[g]z sim" >/dev/null \
   || pgrep -f "[M]icroXRCEAgent" >/dev/null; then
    echo "FATAL: stray px4/gz/agent running -- clean up first:" >&2
    echo "  pkill -f '[p]x4_sitl_default/bin/px4'; pkill -f '[g]z sim'; pkill -f '[M]icroXRCEAgent'" >&2
    exit 1
fi

set +eu; source /opt/ros/humble/setup.bash; source "$HOME/uav_ws/install/setup.bash"; set -u
set -m   # each background job gets its own process group (see run_trial.sh)

MicroXRCEAgent udp4 -p 8888 >"$OUT/agent.log" 2>&1 </dev/null & AGENT=$!
sleep 1
( cd "$PX4_DIR" && HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
    PX4_GZ_WORLD=default PX4_GZ_MODEL_POSE="$POSE" PX4_UXRCE_DDS_NS=px4_0 \
    exec "$PX4_BIN" -i 0 -d ) >"$OUT/px4.log" 2>&1 </dev/null & PX4=$!

EXTRA="${EXTRA:-0}"
EXTRA_PGS=()
if (( EXTRA > 0 )); then
    eval "$(cd "$HERE/.." && python3 swarm_config.py --shell)"
    # Vehicle 0 must own the world before the others attach to it.
    for _ in $(seq 1 30); do grep -q "gz_bridge" "$OUT/px4.log" 2>/dev/null && break; sleep 1; done
    for i in $(seq 1 "$EXTRA"); do
        pv="SWARM_POSE_$i"
        ( cd "$PX4_DIR" && HEADLESS=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
            PX4_GZ_WORLD=default PX4_GZ_MODEL_POSE="${!pv}" PX4_UXRCE_DDS_NS="px4_$i" \
            exec "$PX4_BIN" -i "$i" -d ) >"$OUT/px4_$i.log" 2>&1 </dev/null &
        EXTRA_PGS+=($!)
        sleep 2
    done
fi
# CPU snapshot every 2 s: which processes are hot while this runs.
( while true; do date +%s; top -b -n1 -w 200 | sed -n '8,22p'; sleep 2; done ) \
    >"$OUT/cpu.log" 2>&1 </dev/null & CPU=$!

for _ in $(seq 1 60); do
    grep -q "Ready for takeoff" "$OUT/px4.log" 2>/dev/null && break
    sleep 1
done
if ! grep -q "Ready for takeoff" "$OUT/px4.log"; then
    echo "WARN: no 'Ready for takeoff' within 60 s" >&2
fi
"$PX4_DIR/build/px4_sitl_default/bin/px4-param" --instance 0 set NAV_DLL_ACT 0 >/dev/null 2>&1 \
    || echo "WARN: NAV_DLL_ACT not set" >&2
sleep 5   # settle

# Ground truth from the simulator itself.
( while true; do
      printf '%s ' "$(date +%s.%N)"
      gz model -m x500_0 -p 2>/dev/null | tr '\n' ' '
      echo
      sleep 0.5
  done ) >"$OUT/gt_pose.log" 2>&1 </dev/null & GT=$!

if [[ "${FLY_ALL:-0}" == 1 ]]; then
    for i in $(seq 1 "$EXTRA"); do
        "$PX4_DIR/build/px4_sitl_default/bin/px4-param" --instance "$i" set NAV_DLL_ACT 0 >/dev/null 2>&1 || true
    done
    PROBES=()
    for i in $(seq 1 "$EXTRA"); do
        python3 "$HERE/takeoff_probe.py" --ns "px4_$i" --sysid $((i + 1)) \
            --out "$OUT/probe_$i.csv" "$@" >"$OUT/probe_$i.log" 2>&1 &
        PROBES+=($!)
    done
fi
python3 "$HERE/takeoff_probe.py" --out "$OUT/probe.csv" "$@" >"$OUT/probe.log" 2>&1
grep VERDICT "$OUT/probe.log" || { echo "probe produced no verdict:"; tail -5 "$OUT/probe.log"; }
if [[ "${FLY_ALL:-0}" == 1 ]]; then
    for pid in "${PROBES[@]}"; do wait "$pid"; done
    for i in $(seq 1 "$EXTRA"); do
        printf 'px4_%s ' "$i"; grep VERDICT "$OUT/probe_$i.log" || echo "(no verdict)"
    done
fi

for pg in $CPU $GT "${EXTRA_PGS[@]}" $PX4 $AGENT; do kill -TERM -- "-$pg" 2>/dev/null || true; done
sleep 4
for pg in $CPU $GT "${EXTRA_PGS[@]}" $PX4 $AGENT; do kill -KILL -- "-$pg" 2>/dev/null || true; done
# gz is spawned by px4-rc.gzsim and may sit outside PX4's group.
pkill -f "[g]z sim" 2>/dev/null || true
sleep 3
if pgrep -f "[p]x4_sitl_default/bin/px4" >/dev/null || pgrep -f "[g]z sim" >/dev/null; then
    echo "WARN: strays survived teardown" >&2
fi
echo "--- accel timeouts: vehicle0=$(grep -c 'Accel #0 fail' "$OUT/px4.log")" \
     "others=$(cat "$OUT"/px4_[0-9]*.log 2>/dev/null | grep -c 'Accel #0 fail')"
echo "--- px4 events"
grep -E "Armed|Disarm|Takeoff|Attitude|Compass|ailsafe|Landing|Landed|mode|Preflight" "$OUT/px4.log" \
    | sed 's/\x1b\[[0-9;]*m//g' | head -25
