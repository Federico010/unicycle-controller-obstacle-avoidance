#!/usr/bin/env bash
# ROS 2 Humble packages (ROS apt repository needed), build, and the two evaluation tests.
set -euo pipefail
cd "$(dirname "$0")"
if command -v apt-get >/dev/null; then sudo apt-get update && xargs -a apt-packages.txt sudo apt-get install -y; fi
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
bash sim_test/run_and_log.sh test_controller /tmp/test_controller
bash sim_test/run_and_log.sh test_controller_ca /tmp/test_controller_ca
