#!/bin/bash
# Source ROS 2 and the workspace, then run the headless SITL smoke test
# (default), the SITL V&V scenarios (vnv-sitl), or any other command.
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /ws/install/setup.bash

if [ "$1" = "smoke-test" ]; then
  shift
  test_file="$(ros2 pkg prefix px4_offboard_bringup)/share/px4_offboard_bringup/test/test_sitl_hover.py"
  exec launch_test "$test_file" "$@"
fi
if [ "$1" = "vnv-sitl" ]; then
  # One seed per scenario. Everything goes to $OUT: the raw run logs (runs/, the
  # evidence the matrix points to), pytest evidence, debriefs and the matrix.
  export OUT="${VNV_OUT:-/ws/vnv_out}"; export RUNS="$OUT/runs" SEEDS="${SEEDS:-1}" \
    STEP_SEEDS="${STEP_SEEDS:-1}"
  cd /ws
  scripts/run_vnv.sh sitl scenario analyzer matrix
  exit 0
fi
exec "$@"
