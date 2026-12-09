#include "rp_controller/differential_drive_controller.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace {
// Obstacle avoidance parameters [m]
constexpr float kInfluence = 1.0f;   // laser points closer than this push the robot away
constexpr float kStop = 0.40f;       // frontal obstacle closer than this: stop and turn (robot radius 0.2 m)
constexpr float kRepulsion = 0.50f;  // gain of the repulsive angular velocity
constexpr float kBlocked = 0.30f;    // a waypoint this close to a laser point lies on an obstacle
}  // namespace

void DiffDriveController::update(const Eigen::Isometry2f& current_pose) {
  if (_done) {
    return;
  }

  // Target waypoint expressed in the robot frame: distance and bearing
  Eigen::Vector2f target_in_robot = current_pose.inverse() * _waypoints[_current_waypoint].translation();

  //***************  Begin of obstacle avoidance procedure ***************//
  float repulsion = 0.0f, front_min = kInfluence;
  int left = 0, right = 0;
  if (_obstacle_avoidance) {
    // waypoints lying on an unexpected obstacle cannot be reached: skip them
    auto blocked = [&](const Eigen::Vector2f& w) {
      for (const auto& p : _measurements)
        if ((p - w).norm() < kBlocked) return true;
      return false;
    };
    while (_current_waypoint + 1 < _waypoints.size() && blocked(target_in_robot)) {
      _current_waypoint++;
      target_in_robot = current_pose.inverse() * _waypoints[_current_waypoint].translation();
    }
    for (const auto& p : _measurements) {
      const float d = p.norm();
      const float theta = std::atan2(p.y(), p.x());
      if (d >= kInfluence || d < 1e-3f || std::fabs(theta) > M_PI_2) continue;
      // push away from the obstacle, more when it is close and straight ahead
      const float weight = (1.0f / d - 1.0f / kInfluence) * std::cos(theta);
      repulsion += (theta >= 0.0f ? -1.0f : 1.0f) * weight;
      (theta >= 0.0f ? left : right)++;
      if (std::fabs(theta) < M_PI / 4) front_min = std::min(front_min, d);
    }
  }
  //***************  End of obstacle avoidance procedure ***************//

  const float rho = target_in_robot.norm();
  const float alpha = std::atan2(target_in_robot.y(), target_in_robot.x());

  // Unicycle law: cruise at the maximum speed along the path (the waypoints are a few cm apart), slow down while
  // the waypoint is not in front, and approach the last one proportionally to its distance
  const bool last = _current_waypoint + 1 == _waypoints.size();
  _output_v = (last ? _k_rho * rho : _max_v) * std::max(0.0f, std::cos(alpha));
  _output_w = _k_w * alpha;

  if (left + right > 0) {
    // obstacle right ahead: the side with fewer points decides where to go
    if (std::fabs(repulsion) < 1e-3f) repulsion = (right > left) ? 1.0f : -1.0f;
    _output_w += kRepulsion * repulsion / static_cast<float>(left + right) * 10.0f;
    _output_v *= std::clamp((front_min - kStop) / (kInfluence - kStop), 0.0f, 1.0f);
  }

  _output_v = std::clamp(_output_v, 0.0f, _max_v);
  _output_w = std::clamp(_output_w, -_max_w, _max_w);

  // Close enough to the waypoint: move to the next one
  if (rho < _tolerance) {
    _current_waypoint++;
    std::cerr << "New waypoint" << std::endl;
    if (_current_waypoint >= _waypoints.size()) {
      std::cerr << "Completed path" << std::endl;
      _done = true;
      _output_v = 0.0f;
      _output_w = 0.0f;
    }
  }
}
