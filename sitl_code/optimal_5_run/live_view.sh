#!/usr/bin/env bash
# live_view.sh -- open the RViz2 live view of a RUNNING simulation.
# Start it any time after the PX4s are up (manual mode: in its own terminal;
# launch_all.sh --view starts it for you). Ctrl-C closes it; the
# simulation is not affected (the view only reads Gazebo's poses).
#   ./live_view.sh [--scale 5] [--trail 15]
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE"
set +u
source /opt/ros/humble/setup.bash
source "${WS_SETUP:-$HOME/uav_ws/install/setup.bash}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
# Must match the simulation: Gazebo transport on loopback (see launch_all.sh).
export GZ_IP=127.0.0.1
python3 live_view.py "$@" &
VIEW=$!
rviz2 -d live_view.rviz >/dev/null 2>&1 &
RVIZ=$!
trap 'kill $VIEW $RVIZ 2>/dev/null; wait 2>/dev/null' EXIT INT TERM
wait $RVIZ
