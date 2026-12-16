#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "omni_mission/field/odometry_calibrator.hpp"
#include "omni_mission/rules/roi_verifier.hpp"
#include "omni_mission/vision/camera_projection.hpp"

namespace omni_mission
{

struct BlueDetour
{
  bool active{false};
  Pose2D side_step{};
  Pose2D pass{};
};

// 在去安全区的直线上找最近的阻挡蓝块；先侧移离开其横向范围，再沿原方向越过。
// 只返回本次运送的局部绕行点，不维护地图。
inline BlueDetour planBlueDetour(
  const CameraProjection & camera,
  const std::vector<NormDetection> & detections,
  const std::string & blue_class_id,
  double min_confidence,
  const Pose2D & robot_pose,
  double goal_x,
  double goal_y,
  double goal_yaw,
  double clearance_m,
  double lookahead_m)
{
  BlueDetour plan;
  const double dx = goal_x - robot_pose.x_m;
  const double dy = goal_y - robot_pose.y_m;
  const double length = std::hypot(dx, dy);
  if (length < 1e-6) {
    return plan;
  }
  const double ux = dx / length;
  const double uy = dy / length;
  const double vx = -uy;
  const double vy = ux;
  const double cosine = std::cos(robot_pose.yaw_rad);
  const double sine = std::sin(robot_pose.yaw_rad);

  bool found = false;
  double nearest_along = 0.0;
  double nearest_lateral = 0.0;
  for (const auto & det : detections) {
    if (!std::isfinite(det.score) || det.score < min_confidence ||
      det.class_id != blue_class_id)
    {
      continue;
    }
    double body_x = 0.0;
    double body_y = 0.0;
    if (!camera.imageToBody(det.cx, det.cy, body_x, body_y)) {
      continue;
    }
    const double rx = cosine * body_x - sine * body_y;
    const double ry = sine * body_x + cosine * body_y;
    const double along = rx * ux + ry * uy;
    const double lateral = rx * vx + ry * vy;
    if (along <= 0.0 || along > length || along > lookahead_m) {
      continue;
    }
    if (std::fabs(lateral) >= clearance_m) {
      continue;
    }
    if (!found || along < nearest_along) {
      found = true;
      nearest_along = along;
      nearest_lateral = lateral;
    }
  }
  if (!found) {
    return plan;
  }

  const double side = nearest_lateral > 0.0 ? -1.0 : 1.0;
  const double via_lateral = nearest_lateral + side * clearance_m;
  const double pass_along = std::min(length, nearest_along + clearance_m);
  plan.active = true;
  plan.side_step = {
    robot_pose.x_m + vx * via_lateral,
    robot_pose.y_m + vy * via_lateral,
    goal_yaw,
    true
  };
  plan.pass = {
    robot_pose.x_m + ux * pass_along + vx * via_lateral,
    robot_pose.y_m + uy * pass_along + vy * via_lateral,
    goal_yaw,
    true
  };
  return plan;
}

}  // namespace omni_mission
