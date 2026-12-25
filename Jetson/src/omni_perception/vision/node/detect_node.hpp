#pragma once

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "camera/camera.hpp"
#include "node/detector.hpp"
#include "runtime/frame_rate_limiter.hpp"
#include "runtime/runtime_log.hpp"

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "omni_interfaces/msg/detector_status.hpp"
#include "omni_interfaces/msg/field_observation.hpp"
#include "omni_interfaces/msg/inference_timing.hpp"
#include "omni_interfaces/msg/vision_task_state.hpp"

class DetectRuntime;
struct DetectFrame;

namespace omni_perception
{

// 参数和 ROS 消息适配。相机与工作线程由独立会话持有，受 ROS 2 Lifecycle 托管。
class DetectNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit DetectNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~DetectNode() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void declareParameters();
  void loadParameters();
  DetectorConfig loadDetectorConfig() const;
  std::optional<DetectorConfig> initializeDetector();
  void createRosOutputs();
  void createStageService();
  void releaseResources();
  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> & parameters);

  bool publishSeg(const DetectFrame & frame, const SegRun & run);
  bool publishField(const DetectFrame & frame, const FieldResult & run);
  void publishRaw(const DetectFrame & frame);
  void publishStatus();
  std::unique_ptr<sensor_msgs::msg::Image> prepareProcessed(
    const DetectFrame & frame, const std_msgs::msg::Header & header);
  bool previewReady();
  template<class Overlay>
  void publishPreview(
    const DetectFrame & frame, const std_msgs::msg::Header & header,
    int task, const Overlay & overlay);

  bool applyActiveTask(const std::string & value, std::string & reason);
  void applyModeParameters();
  void publishTaskState(int mask, std::int64_t stamp_ns, std::uint64_t epoch);

  bool parameters_declared_{false};
  bool publish_masks_{false};
  bool publish_field_results_{true};
  bool publish_raw_{true};
  bool publish_processed_{true};
  double raw_max_fps_{120.0};
  CameraConfig camera_config_;
  bool publish_timing_{true};
  bool publish_status_{true};
  std::string frame_id_{"camera"};

  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr raw_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr processed_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_pub_;
  FrameRateLimiter preview_limiter_;
  rclcpp_lifecycle::LifecyclePublisher<vision_msgs::msg::Detection2DArray>::SharedPtr seg_det_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Image>::SharedPtr seg_mask_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::InferenceTiming>::SharedPtr
    seg_timing_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::FieldObservation>::SharedPtr
    field_results_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::InferenceTiming>::SharedPtr
    field_timing_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::DetectorStatus>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::VisionTaskState>::SharedPtr mode_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_field_service_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  RuntimeLog runtime_log_;
  std::unique_ptr<DetectRuntime> runtime_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr mode_param_cb_;
};

}  // namespace omni_perception
