# Path following and obstacle avoidance for a unicycle robot (C++, ROS 2)

<p align="center">
  <img src="docs/media/controller.gif" width="820" alt="A differential-drive robot following a planned path, and avoiding obstacles that are not in the planner's map"/>
</p>

<p align="center"><sub>Replayed from the robot poses logged during the two evaluation tests. Right: the planner sees an empty corridor, while the simulator (and the laser) contain small obstacles on the path.</sub></p>

![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Eigen](https://img.shields.io/badge/Eigen-3-555555)
![Tests](https://img.shields.io/badge/evaluation-2%2F2%20goal%20reached-2E7D32)

Second midterm of the Robot Programming course at Sapienza University of Rome (2024/25): a controller for a
differential-drive (unicycle) robot that follows the path of a grid planner, and an obstacle-avoidance layer for
obstacles that the planner does not know about. The navigation stack around it (simulator, map server, Dijkstra
planner, localizer, evaluation) is the course framework.

## 🧭 The controller

[`differential_drive_controller.cpp`](src/rp_controller/src/differential_drive_controller.cpp), called at 10 Hz by
the ROS 2 node in [`node.cpp`](src/rp_controller/src/node.cpp):

- **Path following.** The current waypoint is expressed in the robot frame (distance ρ, bearing α). The robot cruises
  at the maximum speed along the path, scaled by cos α so that it slows down while turning, and approaches the last
  waypoint proportionally to its distance; ω = k·α. A waypoint closer than 0.2 m is reached and the next one is taken.
- **Obstacle avoidance** with the 2D laser:
  - every laser point closer than 1 m in the front half-plane pushes the robot away. The push grows as 1/d and is
    strongest straight ahead (cos θ), and the side with more points decides the direction when the obstacle is dead
    ahead;
  - the speed is scaled down by the closest frontal obstacle, and the robot stops and turns below 0.4 m (its radius
    is 0.2 m);
  - waypoints lying on an unexpected obstacle (a laser point within 0.3 m) are skipped, so the planner's path
    through the obstacle does not pull the robot into it.
- **Limits.** Linear and angular velocities are clamped to their maxima.

## 📊 Results

The two official tests of the assignment, run headless with [`sim_test/run_and_log.sh`](sim_test/run_and_log.sh):

| Test | Result | Time | Mean / max distance from the planned path | Collisions |
|---|---|---|---|---|
| `test_controller` (path following) | Goal reached | 9.6 s | 0.09 m / 0.20 m | 0 |
| `test_controller_ca` (unexpected obstacles) | Goal reached | 22.9 s | 0.15 m / 0.60 m (around the obstacles) | 0 |

Both tests passed in 3 runs out of 3. The 0.2 m peak in the first test is the waypoint tolerance: the robot switches
to the next waypoint 0.2 m before reaching the current one.

**What changed in this public version.** In the original submission the obstacle avoidance was left empty and the
laser callback never passed the scan to the controller, so `test_controller_ca` ended against an obstacle with a
timeout. Both are now implemented, together with the cruise speed and the velocity limits, and both tests pass.

## 🗂️ Repository layout

```
src/rp_controller/     the controller (this work): node.cpp, differential_drive_controller.{h,cpp}
src/rp_eval/           the two evaluation tests (course)
src/rp_simulator/      2D simulator of the unicycle and the laser (course)
src/rp_planner/        Dijkstra planner on the grid map (course)
src/rp_map_server/, src/rp_localizer/, src/rp_commons/, src/rp_teleop/   course framework
assets/                maps: diag_small.png (planner), diag_small_obstacles.png (simulator)
sim_test/              headless runs with pose logging, path deviation, GIF rendering
```

## ▶️ Run it

```bash
./install.sh                  # apt packages, colcon build, both tests
# or step by step, from the workspace root
colcon build && source install/setup.bash
bash sim_test/run_and_log.sh test_controller_ca /tmp/ca     # prints "Goal reached!" and the collision count
python3 sim_test/path_deviation.py /tmp/ca
ros2 run rviz2 rviz2 -d rviz_configs/eval_assignment_2.rviz  # to watch a run
```

A [pixi](https://pixi.sh) environment (`pixi.toml`) is also provided by the course.

## 🙏 Credits

- **Federico Urbini**: the controller and the obstacle avoidance (`src/rp_controller`).
- Navigation framework, simulator and evaluation: Robot Programming course, Sapienza University of Rome
  (framework by Emanuele Giacomini).
