#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "omni_control/mission/field/odometry_calibrator.hpp"
#include "omni_control/mission/rules/roi_verifier.hpp"
#include <omni_interfaces/common/core/camera_projection.hpp>

namespace omni_control_mission
{

struct BlueDetour
{
  bool active{false};
  bool blocked{false};
  Pose2D side_step{};
  Pose2D pass{};
};

// 在去安全区的直线上找最近的阻挡蓝块；先侧移离开其横向范围，再沿原方向越过。
// 只返回本次运送的局部绕行点，不维护地图。
inline BlueDetour planBlueDetour(
  const rescue::CameraProjection & camera,
  const std::vector<NormDetection> & detections,
  const std::string & blue_class_id,
  double min_confidence,
  const Pose2D & robot_pose,
  double goal_x,
  double goal_y,
  double goal_yaw,
  double clearance_m,
  double lookahead_m,
  double arena_half_extent_m = 1.35)
{
  BlueDetour plan;
  if (!std::isfinite(robot_pose.x_m) || !std::isfinite(robot_pose.y_m) ||
    !std::isfinite(robot_pose.yaw_rad) || !std::isfinite(goal_x) ||
    !std::isfinite(goal_y) || !std::isfinite(goal_yaw) ||
    !std::isfinite(clearance_m) || !std::isfinite(lookahead_m) ||
    !std::isfinite(min_confidence) || clearance_m <= 0.0 || lookahead_m <= 0.0)
  {
    return plan;
  }
  const double dx = goal_x - robot_pose.x_m;
  const double dy = goal_y - robot_pose.y_m;
  const double length = std::hypot(dx, dy);
  if (!std::isfinite(length) || length < 1e-6) {
    return plan;
  }
  const double ux = dx / length;
  const double uy = dy / length;
  const double vx = -uy;
  const double vy = ux;
  const double cosine = std::cos(robot_pose.yaw_rad);
  const double sine = std::sin(robot_pose.yaw_rad);
  const double max_along = std::min(length, lookahead_m);

  struct ProjectedObstacle
  {
    double along{0.0};
    double lateral{0.0};
  };
  std::vector<ProjectedObstacle> obstacles;
  obstacles.reserve(detections.size());

  bool found = false;
  std::size_t nearest_idx = 0U;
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
    if (!std::isfinite(along) || !std::isfinite(lateral) ||
      along <= -clearance_m || along > max_along)
    {
      continue;
    }
    const std::size_t idx = obstacles.size();
    obstacles.push_back({along, lateral});
    if (along > 0.0 && std::fabs(lateral) < clearance_m && (!found || along < nearest_along)) {
      found = true;
      nearest_idx = idx;
      nearest_along = along;
      nearest_lateral = lateral;
    }
  }
  if (!found) {
    return plan;
  }

  const double pass_along = std::min(length, nearest_along + clearance_m);
  const double conflict_along_limit = std::min(length, pass_along + clearance_m);
  const double side = nearest_lateral > 0.0 ? -1.0 : 1.0;
  auto inside_arena = [&](double x, double y) {
    return std::isfinite(x) && std::isfinite(y) &&
           (!std::isfinite(arena_half_extent_m) || arena_half_extent_m <= 0.0 ||
            (std::fabs(x) <= arena_half_extent_m && std::fabs(y) <= arena_half_extent_m));
  };
  struct CandidatePlan
  {
    Pose2D step{};
    Pose2D pass{};
    bool inside{false};
    std::size_t conflicts{0U};
  };
  auto evaluate_side = [&](double dir) {
    const double via_lat = nearest_lateral + dir * clearance_m;
    const Pose2D step{
      robot_pose.x_m + vx * via_lat,
      robot_pose.y_m + vy * via_lat,
      goal_yaw,
      true
    };
    const Pose2D pass{
      robot_pose.x_m + ux * pass_along + vx * via_lat,
      robot_pose.y_m + uy * pass_along + vy * via_lat,
      goal_yaw,
      true
    };
    std::size_t conflicts = 0U;
    for (std::size_t i = 0; i < obstacles.size(); ++i) {
      if (i == nearest_idx) {
        continue;
      }
      const auto & obstacle = obstacles[i];
      const bool crosses_step = std::fabs(obstacle.along) < clearance_m &&
        obstacle.lateral >= std::min(0.0, via_lat) && obstacle.lateral <= std::max(0.0, via_lat);
      const bool crosses_pass = obstacle.along <= conflict_along_limit &&
        std::fabs(obstacle.lateral - via_lat) < clearance_m - 1e-9;
      if (crosses_step || crosses_pass) {
        ++conflicts;
      }
    }
    const bool inside =
      inside_arena(step.x_m, step.y_m) && inside_arena(pass.x_m, pass.y_m);
    return CandidatePlan{step, pass, inside, conflicts};
  };
  auto chosen = evaluate_side(side);
  const auto alt = evaluate_side(-side);
  if ((!chosen.inside && alt.inside) ||
    (chosen.inside == alt.inside && alt.conflicts < chosen.conflicts))
  {
    chosen = alt;
  }
  if (!chosen.inside || chosen.conflicts != 0U) {
    plan.blocked = true;
    return plan;
  }
  plan.active = true;
  plan.side_step = chosen.step;
  plan.pass = chosen.pass;
  return plan;
}

}  // namespace omni_control_mission
