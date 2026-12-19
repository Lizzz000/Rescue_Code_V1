#pragma once

#include <cmath>
#include <omni_interfaces/common/core/polygon.hpp>
#include "omni_control/mission/vision/camera_projection.hpp"

namespace omni_control_mission::field_geometry
{

// 远边端点按图像宽高分别归一化。还原成像素后再求夹角，保留图像 y 向下的符号。
template<class Point>
double farEdgeYawErrorRad(
  const Point & top_left, const Point & top_right, double image_width, double image_height)
{
  return std::atan2(
    (static_cast<double>(top_left.y) - static_cast<double>(top_right.y)) * image_height,
    (static_cast<double>(top_right.x) - static_cast<double>(top_left.x)) * image_width);
}

// 场地远边在地面上。先把图像端点反投影到车体系 z=0，再求远端左右连线相对车体的偏角；
// 返回值即纠偏方向。只有反投影不可用时才退回像素斜率。
template<class Point>
double farEdgeYawErrorRad(
  const CameraProjection & camera, const Point & top_left, const Point & top_right)
{
  double left_x = 0.0;
  double left_y = 0.0;
  double right_x = 0.0;
  double right_y = 0.0;
  if (camera.imageToBodyAt(
      static_cast<double>(top_left.x), static_cast<double>(top_left.y), 0.0, left_x, left_y) &&
    camera.imageToBodyAt(
      static_cast<double>(top_right.x), static_cast<double>(top_right.y), 0.0, right_x, right_y))
  {
    return std::atan2(right_x - left_x, left_y - right_y);
  }
  return farEdgeYawErrorRad(
    top_left, top_right, camera.image_width_px, camera.image_height_px);
}

template<class Points>
bool inImagePlane(const Points & points)
{
  for (const auto & point : points) {
    if (point.z != 0) {
      return false;
    }
  }
  return true;
}

template<class Observation>
bool validObservation(const Observation & value)
{
  const auto valid_or_empty = [](const auto & points) {
    return points.empty() || (PolygonValidation::convexQuad(points) && inImagePlane(points));
  };
  const auto same_point = [](const auto & a, const auto & b) {
    return std::fabs(static_cast<double>(a.x) - static_cast<double>(b.x)) <= 1e-6 &&
           std::fabs(static_cast<double>(a.y) - static_cast<double>(b.y)) <= 1e-6;
  };
  const bool have_left = !value.left_region.empty();
  const bool have_right = !value.right_region.empty();
  const bool incomplete_bev_size = (value.bev_width == 0) != (value.bev_height == 0);
  if (!value.valid || !value.committed || incomplete_bev_size ||
    !valid_or_empty(value.corners) || !valid_or_empty(value.left_region) ||
    !valid_or_empty(value.right_region))
  {
    return false;
  }
  if (!have_left && !have_right) {
    return !value.corners.empty() && value.split_line.empty();
  }
  if (value.split_line.size() != 2 || !inImagePlane(value.split_line)) {
    return false;
  }
  const auto & top = value.split_line[0];
  const auto & bottom = value.split_line[1];
  if (same_point(top, bottom)) {
    return false;
  }
  const double dx = static_cast<double>(bottom.x) - top.x;
  const double dy = static_cast<double>(bottom.y) - top.y;
  const auto sideOfDivider = [&](const auto & outer) {
    const double outer_x = static_cast<double>(outer.x) - top.x;
    const double outer_y = static_cast<double>(outer.y) - top.y;
    return dx * outer_y - dy * outer_x;
  };
  return (!have_left || (same_point(top, value.left_region[1]) &&
    same_point(bottom, value.left_region[2]) && sideOfDivider(value.left_region[0]) > 0)) &&
    (!have_right || (same_point(top, value.right_region[0]) &&
    same_point(bottom, value.right_region[3]) && sideOfDivider(value.right_region[1]) < 0));
}

template<class Observation>
void sanitizeCenters(Observation & value)
{
  const auto sanitize = [&](auto & center, const auto & polygon) {
    if (value.valid && value.committed && !polygon.empty() && center.valid &&
      center.x >= 0 && center.x <= 1 && center.y >= 0 && center.y <= 1)
    {
      return;
    }
    center.valid = false;
    center.x = 0;
    center.y = 0;
  };
  sanitize(value.whole_center, value.corners);
  sanitize(value.left_center, value.left_region);
  sanitize(value.right_center, value.right_region);
}

}  // namespace omni_control_mission::field_geometry
