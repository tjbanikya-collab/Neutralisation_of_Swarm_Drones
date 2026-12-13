#!/usr/bin/env bash
#
# run_isolated.sh -- run one complete trial inside its own Linux
# namespaces, so several can run side by side on one machine.
#
#   optimizer/run_isolated.sh <stack-id> [run_trial.sh args...]
#   e.g. optimizer/run_isolated.sh 1 -d 90 -o runs/par_s1
#
# Added 2026-09-21 (WORKLOG §17). Why namespaces rather than offsetting
# PX4 instance numbers per stack:
#
#   * PX4 hard-codes `/tmp/px4-sock-<instance>` and `/tmp/px4_lock-*`, its
#     MAVLink UDP ports are 14540+i / 18570+i / ..., the XRCE client talks
#     to 127.0.0.1:8888, and every instance keeps parameters and logs in
#     build/px4_sitl_default/rootfs/<instance>. Two stacks both using
#     instances 0..N collide on ALL of these.
#   * Offsetting instances (stack s uses 10s+i) fixes the collisions but
#     moves MAV_SYS_ID to 10s+i+1, which commander reads once at
#     construction -- and the nodes hard-code target_system = i+1, so every
#     command would be rejected. Changing that is a flight-code change.
#
# Instead, each stack gets:
#   --net    its own loopback: ports cannot collide; DDS and gz-transport
#            discovery cannot see another stack at all
#   --mount  private /tmp and /dev/shm (PX4 sockets/locks, FastDDS shared
#            memory), and a private, FRESH PX4 rootfs bind-mounted over the
#            shared one -- so parameters and logs never leak between stacks
#            OR between consecutive trials
#   --pid    its own process table: run_trial.sh's stray guard sees only
#            this stack, and when run_trial.sh (PID 1 here) exits, the
#            kernel kills everything left in the namespace. Nothing can
#            outlive its trial, whatever teardown does.
#   --user   unprivileged: all of the above without root. Processes are
#            "root" inside, tanjoy outside; files written are tanjoy's.
#
# Zero changes to run_trial.sh's logic and none to flight code: inside
# the namespace it is simply a machine with nothing else running.
set -eu

S="${1:?usage: run_isolated.sh <stack-id> [run_trial.sh args...]}"; shift
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
SHARED_ROOTFS="$PX4_DIR/build/px4_sitl_default/rootfs"
STACK_DIR="$HERE/stacks/stack_$S"

# The namespace gets a private /tmp, which hides everything under the
# real /tmp -- including this script's own checkout if it lives there
# (found 2026-09-21: a sandbox copy in the session scratchpad could not
# even find run_trial.sh). Refuse clearly instead of failing obscurely.
case "$HERE" in
    /tmp/*) echo "FATAL: run_isolated.sh cannot run from under /tmp ($HERE):" >&2
            echo "       the stack's private /tmp would hide this checkout." >&2
            exit 3 ;;
esac

# Taken BEFORE the wipe below, so a second trial on a busy slot cannot
# delete a running stack's files. One trial per stack slot at a time, even across separate campaign
# processes: fd 9 holds an exclusive lock and is inherited through exec
# into the namespace, so it is released only when the trial is gone.
mkdir -p "$HERE/stacks"
exec 9>"$HERE/stacks/stack_$S.lock"
if ! flock -n 9; then
    echo "FATAL: stack slot $S is already in use by another trial" >&2
    exit 3
fi

# Fresh per-stack rootfs every run: the top-level shared pieces (etc,
# gz_env.sh, ...) copied as-is, the per-instance directories left for PX4
# to create -- which it does, from the airframe defaults, on first boot.
rm -rf "$STACK_DIR"
mkdir -p "$STACK_DIR/rootfs"
for f in "$SHARED_ROOTFS"/*; do
    [[ "$(basename "$f")" =~ ^[0-9]+$ ]] && continue
    cp -a "$f" "$STACK_DIR/rootfs/"
done

export STACK_ID="$S" STACK_DIR SHARED_ROOTFS HERE
# Distinct ids as well, belt and braces (the netns already isolates them).
export ROS_DOMAIN_ID=$(( 10 + S ))
export GZ_PARTITION="stack$S"
export GZ_IP=127.0.0.1

# --kill-child: if this unshare process dies for any reason (the campaign
# runner timing a trial out, Ctrl-C), its child -- PID 1 of the namespace
# -- is SIGKILLed, and the kernel then kills everything else inside. A
# runaway trial is stopped by signalling ONE process.
exec unshare --user --map-root-user --net --mount --pid --fork --kill-child --mount-proc \
    bash -c '
        set -e
        ip link set lo up
        ip link set lo multicast on
        # Discovery for both DDS (239.255.0.1) and gz-transport
        # (239.255.0.7) is multicast; with only a loopback it needs a route.
        ip route add 224.0.0.0/4 dev lo
        # Bind the private rootfs BEFORE hiding /tmp: if this checkout lives
        # under /tmp (a sandbox copy did), the tmpfs below would otherwise
        # hide the bind source. Found 2026-09-21, sandbox F-17 campaign.
        mount --bind "$STACK_DIR/rootfs" "$SHARED_ROOTFS"
        mount -t tmpfs tmpfs /tmp
        mount -t tmpfs tmpfs /dev/shm
        echo "[isolated stack $STACK_ID] netns/mountns/pidns up | ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION"
        exec "$HERE/run_trial.sh" --domain "$ROS_DOMAIN_ID" --partition "$GZ_PARTITION" "$@"
    ' _ "$@"
