#!/bin/bash
# Runs an evaluation test (test_controller or test_controller_ca) and logs poses + path: run_and_log.sh <test> <out_prefix>
# Run from the workspace root after `colcon build` and `source install/setup.bash`.
HERE=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-83} ROS_LOCALHOST_ONLY=1
python3 "$HERE/pose_logger.py" "$2" & L=$!
timeout 120 ros2 run rp_eval "$1" --ros-args -p "base_link_ns":="robot_1" -p "laser_ns":="laser_1" \
  -p "image":="assets/diag_small.png" -p resolution:="0.1" > "$2.log" 2>&1
kill -INT $L; wait $L 2>/dev/null
grep -E "Goal reached|Timeout" "$2.log"; echo "collisions: $(grep -c Collision "$2.log")"
