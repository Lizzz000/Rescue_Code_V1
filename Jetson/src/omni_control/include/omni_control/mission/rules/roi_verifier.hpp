#pragma once

// 夹爪 ROI 确认。只看本帧检测，不访问 ROS，也不推进任务状态。

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "omni_interfaces/common/core/cargo.hpp"
#include "omni_interfaces/common/core/recognition.hpp"
#include "omni_control/mission/rules/cargo_policy.hpp"
#include "omni_control/mission/vision/camera_projection.hpp"

namespace omni_control_mission
{

struct NormDetection
{
  double cx{0.0};
  double cy{0.0};
  double w{0.0};
  double h{0.0};
  std::string class_id;
  double score{0.0};
};

struct RoiVerdict
{
  bool passed{false};
  DropSide drop_side{DropSide::None};
  std::uint32_t supply_count{0U};
  const char * reason{nullptr};
  bool blue_present{false};
};

// 夹爪在车体系下的有效范围。入口由图像投影到物块中心高度后匹配。
struct GripperRegion
{
  double x_min_m{0.08};
  double x_max_m{0.20};
  double half_width_m{0.045};
};

struct RoiVerifier
{
  // 目标类（绿/黑/橙）必须同时在像素窗口内且投影落在物理夹区；蓝/未知沿用原像素窗口判定。
  static RoiVerdict verifyGripperRoi(
    const std::vector<NormDetection> & detections,
    const NormalizedRoi & roi,
    const CameraProjection & camera,
    const GripperRegion & gripper,
    double min_confidence,
    const CargoIds & ids,
    TripPhase trip_phase,
    bool first_trip_single_green,
    std::uint32_t delivered_supply_count,
    std::uint32_t max_supply_count,
    std::uint32_t max_targets_per_trip,
    std::uint32_t delivered_total_count,
    std::uint32_t max_total_deliveries)
  {
    cargo::Counts counts;
    for (const auto & det : detections) {
      if (!std::isfinite(det.score) || det.score < min_confidence ||
        !std::isfinite(det.cx) || !std::isfinite(det.cy) ||
        !std::isfinite(det.w) || !std::isfinite(det.h))
      {
        continue;
      }
      const bool center_inside = det.cx >= roi.x && det.cx <= roi.x + roi.width &&
        det.cy >= roi.y && det.cy <= roi.y + roi.height;
      const bool target_class = det.class_id == ids.green || det.class_id == ids.black ||
        det.class_id == ids.orange;
      if (target_class) {
        if (!center_inside) {
          continue;
        }
        double body_x = 0.0;
        double body_y = 0.0;
        if (!camera.imageToBody(det.cx, det.cy, body_x, body_y) ||
          body_x < gripper.x_min_m || body_x > gripper.x_max_m ||
          std::fabs(body_y) > gripper.half_width_m)
        {
          continue;
        }
      } else if (!center_inside && overlapRatio(det, roi) < 0.25) {
        continue;
      }
      if (det.class_id == ids.green) {
        ++counts.green;
      } else if (det.class_id == ids.blue) {
        ++counts.blue;
      } else if (det.class_id == ids.black) {
        ++counts.black;
      } else if (det.class_id == ids.orange) {
        ++counts.orange;
      } else {
        ++counts.other;
      }
    }

    if (const char * rejection = cargo::combinationRejection(counts)) {
      return {false, DropSide::None, 0U, rejection, counts.blue > 0U};
    }

    const std::uint32_t supply = counts.green + counts.black;
    if (trip_phase == TripPhase::First) {
      if (counts.orange != 0U || counts.black != 0U) {
        return {false, DropSide::None, 0U, "first trip only green"};
      }
      if (first_trip_single_green) {
        if (counts.green != 1U) {
          return {false, DropSide::None, 0U, "first trip requires one green"};
        }
      } else if (counts.green < 1U) {
        return {false, DropSide::None, 0U, "first trip requires green"};
      }
      // 首趟颜色合格后，仍需检查本趟数量和剩余配额。
    }

    if (counts.orange == 0U) {
      // 单趟件数先于全场配额。橙色独占已在组合检查里拒绝，这里只限绿加黑。
      if (!cargo::withinSupplyLimit(counts, max_targets_per_trip)) {
        return {false, DropSide::None, 0U, "per-trip target limit exceeded"};
      }
      if (delivered_supply_count > max_supply_count ||
        supply > max_supply_count - delivered_supply_count)
      {
        return {false, DropSide::None, 0U, "supply quota exceeded"};
      }
    }
    // 总投放额度按整爪件数把关：绿黑按件，橙色每爪算一件。
    const std::uint64_t delivery_count = cargo::totalCount(counts);
    if (delivered_total_count > max_total_deliveries ||
      delivery_count > static_cast<std::uint64_t>(
        max_total_deliveries - delivered_total_count))
    {
      return {false, DropSide::None, 0U, "total delivery quota exceeded"};
    }
    if (counts.orange == 0U) {
      return {true, DropSide::Left, supply, nullptr};
    }
    return {true, DropSide::Right, 0U, nullptr};
  }

private:
  static double overlapRatio(const NormDetection & det, const NormalizedRoi & roi)
  {
    if (!std::isfinite(det.cx) || !std::isfinite(det.cy) ||
      !std::isfinite(det.w) || !std::isfinite(det.h) ||
      !(det.w > 0.0) || !(det.h > 0.0))
    {
      return 0.0;
    }
    const double box_x0 = det.cx - det.w * 0.5;
    const double box_x1 = det.cx + det.w * 0.5;
    const double box_y0 = det.cy - det.h * 0.5;
    const double box_y1 = det.cy + det.h * 0.5;
    const double ix0 = box_x0 > roi.x ? box_x0 : roi.x;
    const double iy0 = box_y0 > roi.y ? box_y0 : roi.y;
    const double roi_x1 = roi.x + roi.width;
    const double roi_y1 = roi.y + roi.height;
    const double ix1 = box_x1 < roi_x1 ? box_x1 : roi_x1;
    const double iy1 = box_y1 < roi_y1 ? box_y1 : roi_y1;
    if (ix1 <= ix0 || iy1 <= iy0) {
      return 0.0;
    }
    return ((ix1 - ix0) * (iy1 - iy0)) / (det.w * det.h);
  }
};

}  // namespace omni_control_mission
