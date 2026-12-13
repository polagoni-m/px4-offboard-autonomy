#!/bin/bash
# Source ROS 2 and the workspace, then either run the headless SITL smoke test
# (default) or any other command.
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /ws/install/setup.bash

if [ "$1" = "smoke-test" ]; then
  shift
  test_file="$(ros2 pkg prefix px4_offboard_bringup)/share/px4_offboard_bringup/test/test_sitl_hover.py"
  exec launch_test "$test_file" "$@"
fi
exec "$@"
