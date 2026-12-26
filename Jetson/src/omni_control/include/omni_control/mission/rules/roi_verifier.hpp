#pragma once

// 夹爪 ROI 确认。只看本帧检测，不访问 ROS，也不推进任务状态。

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "omni_interfaces/common/core/cargo.hpp"
#include "omni_interfaces/common/core/recognition.hpp"
#include "omni_control/mission/rules/cargo_policy.hpp"
#include <omni_interfaces/common/core/camera_projection.hpp>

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

struct RoiVerifier
{
  // 目标类（绿/黑/橙）必须同时在像素窗口内且投影落在物理夹区；蓝/未知沿用原像素窗口判定。
  static RoiVerdict verifyGripperRoi(
    const std::vector<NormDetection> & detections,
    const NormalizedRoi & roi,
    const rescue::CameraProjection & camera,
    const rescue::GripperRegion & gripper,
    double min_confidence,
    const CargoIds & ids,
    TripPhase trip_phase,
    bool first_trip_single_green,
    std::uint32_t max_targets_per_trip)
  {
    cargo::Counts counts;
    cargo::Counts edge{};
    for (const auto & det : detections) {
      if (!std::isfinite(det.score) || det.score < min_confidence || det.score > 1.0 ||
        !std::isfinite(det.cx) || !std::isfinite(det.cy) ||
        !std::isfinite(det.w) || !std::isfinite(det.h) ||
        det.w <= 0.0 || det.h <= 0.0)
      {
        continue;
      }
      const bool target_class = det.class_id == ids.green || det.class_id == ids.black ||
        det.class_id == ids.orange;
      if (target_class) {
        double body_x, body_y;
        if (!camera.imageToBody(det.cx, det.cy, body_x, body_y) ||
          body_x < gripper.x_min_m || body_x > gripper.x_max_m)
        {
          continue;
        }
        if (std::abs(body_y) > gripper.half_width_m) {
          // 多块并排会把外侧块心挤出夹区。压在夹口上的边框只用于判超载，不能计入交付。
          const double depth = camera.opticalDepth(body_x, camera.plane_z_m);
          if (std::isfinite(depth) && depth > 0.0 &&
            std::isfinite(camera.fx_px) && camera.fx_px > 0.0 &&
            std::isfinite(camera.image_width_px) && camera.image_width_px > 0.0)
          {
            const double half_width_m = 0.5 * det.w * camera.image_width_px * depth / camera.fx_px;
            if (std::abs(body_y) < gripper.half_width_m + half_width_m &&
              roi.coversObstacle(det.cx, det.cy, det.w, det.h))
            {
              if (det.class_id == ids.green) {
                ++edge.green;
              } else if (det.class_id == ids.black) {
                ++edge.black;
              } else if (det.class_id == ids.orange) {
                ++edge.orange;
              }
            }
          }
          continue;
        }
        if (!roi.contains(det.cx, det.cy)) {continue;}
      } else if (!roi.coversObstacle(det.cx, det.cy, det.w, det.h)) {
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

    const auto * rejection = cargo::pickupRejection(
      counts, trip_phase == TripPhase::First, first_trip_single_green, max_targets_per_trip,
      edge);
    if (rejection) {
      return {false, DropSide::None, 0U, rejection, counts.blue > 0U};
    }
    const auto side = counts.orange == 0U ? DropSide::Left : DropSide::Right;
    return {true, side, static_cast<std::uint32_t>(cargo::supplyCount(counts)), nullptr};
  }
};

}  // namespace omni_control_mission
