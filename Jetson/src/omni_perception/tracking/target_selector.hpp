#pragma once
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <omni_interfaces/common/core/camera_projection.hpp>
#include <omni_interfaces/common/core/recognition.hpp>

// 图像与底盘共用夹取目标、相机标定和闭爪空间。所有地面距离均为米。
struct SelectionPolicy
{
  rescue::CameraProjection camera{};
  rescue::GripperRegion gripper{};
  NormalizedRoi roi{0.35, 0.66, 0.30, 0.32};
  double target_x{0.50};
  double target_y{0.80};
  double align_tol_y{0.025};
  double lateral_gate_norm{0.10};
  double advance_m{0.18 * 0.12};
  std::int64_t orange_class{3};
  std::uint32_t capacity{3U};
  bool first_single_green{true};
};

// 首帧蓝块直接参与夹口检查，过滤规则与跟踪器一致。
inline bool eligibleBlueObstacle(const RecognitionDetection & detection, float threshold)
{
  return detection.hypothesis && RecognitionValueValidation::axisAlignedBox(detection.box) &&
         RecognitionValueValidation::hypothesis(*detection.hypothesis) &&
         static_cast<float>(detection.hypothesis->score) >= threshold;
}

class TargetSelector
{
public:
  TargetSelector(
    std::int64_t width, std::int64_t height,
    const std::vector<std::int64_t> & candidate_class_ids, std::int64_t blue_class_id,
    SelectionPolicy policy = {}, const std::vector<double> & candidate_class_points = {});

  // 只返回本帧中实际观测到的轨迹索引。新出现的蓝块无需等待跟踪确认。
  std::optional<std::size_t> select(
    const RecognitionDetections & tracks, const std::vector<PixelBox> & fresh_blues = {});
  bool setLaterTransports(bool later);
  void setFirstClass(const std::string & class_id);
  void reset();

private:
  struct CargoClass
  {
    std::string id;
    double points;
  };
  struct Candidate
  {
    std::size_t index;
    std::string id;
    double forward, left;
    double offset_x;
    double confidence, points;
    bool green, orange, selectable, unknown;
  };
  struct Position {double forward, left;};

  struct Obstacle
  {
    double forward, left;
    double width_m, height_m;
  };

  void acceptDetection(const RecognitionDetection & detection, bool include_blue);
  void acceptBlue(const PixelBox & box);
  bool blockedByBlue(const Candidate & candidate) const;
  std::optional<double> pickupCost(const Candidate & candidate) const;

  double image_width_, image_height_;
  std::vector<CargoClass> candidate_classes_;
  std::string blue_class_, orange_class_, first_class_{"0"}, locked_id_;
  SelectionPolicy policy_;
  Position target_{};
  // 从满足对准条件到进爪结束，夹口可能扫过的最大前移距离。
  double ingress_m_{};
  bool later_transports_{true};
  std::uint32_t missed_frames_{0U};
  std::vector<Candidate> cargo_;
  std::vector<Obstacle> blues_;
};
