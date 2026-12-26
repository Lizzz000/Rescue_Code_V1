#pragma once
// ROS 参数读取边界。相机和检测器的配置在工作线程启动前完成。
#include "camera/camera.hpp"
#include "node/detector.hpp"
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace omni_perception {
struct DetectParams
{
  void declareParameters(rclcpp_lifecycle::LifecycleNode & node);
  void loadParameters(rclcpp_lifecycle::LifecycleNode & node);
  DetectorConfig loadDetectorConfig(const rclcpp_lifecycle::LifecycleNode & node) const;

  DetectorConfig detector_config;
  double seg_rate{0};
  double field_rate{0};
  bool parameters_declared{false};
  bool publish_masks{false};
  bool publish_field_results{true};
  bool publish_raw{true};
  bool publish_processed{true};
  double raw_max_fps{120.0};
  CameraConfig camera_config;
  bool publish_timing{true};
  bool publish_status{true};
  std::string frame_id{"camera"};

};
}  // namespace omni_perception
