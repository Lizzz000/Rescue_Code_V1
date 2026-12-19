#pragma once

// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include "tracking/selector.hpp"
#include "tracking/tracking.hpp"

#include <omni_interfaces/common/core.hpp>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <omni_interfaces/msg/mission_status.hpp>
#include <omni_interfaces/msg/vision_task_state.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

namespace omni_perception
{

// 融合多目标跟踪（OC-SORT）与运输资格选择（TargetSelector）的 Lifecycle 节点。
// 零 ROS 序列化跳转：一次接收检测后同步更新轨迹、选择单目标并分别发布 ~/seg/tracks 与 ~/target。
class TargetTrackerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit TargetTrackerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~TargetTrackerNode() override = default;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  struct Settings
  {
    std::string detections_topic;
    std::string active_task_topic;
    std::string mission_status_topic;
    double reset_timeout_s{1.0};
    TrackerParameters tracker{};
    std::int64_t image_width{1920};
    std::int64_t image_height{1080};
    double blue_distance_ratio{0.10};
    std::vector<std::int64_t> candidate_classes;
    std::vector<double> candidate_class_points;
    std::int64_t blue_class{1};
    std::int64_t first_class{0};
    std::vector<std::int64_t> supply_classes;
    std::int64_t max_supply_count{12};
  };

  void declareAndLoadParameters();
  void createRosInterfaces();
  void releaseResources();

  void detectionsCallback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr & msg);
  void modeCallback(const omni_interfaces::msg::VisionTaskState::ConstSharedPtr & msg);
  void missionCallback(const omni_interfaces::msg::MissionStatus::ConstSharedPtr & msg);
  void checkTimeout();
  void clearOutputs(const builtin_interfaces::msg::Time & stamp);

  bool parameters_declared_{false};
  Settings settings_{};
  std::unique_ptr<SegTracker> tracker_;
  std::unique_ptr<TargetSelector> selector_;
  std::optional<recognition::TaskSession> session_;
  bool active_{false};
  bool enabled_{false};
  std::int64_t mission_stamp_ns_{0};
  std::optional<std::uint8_t> mission_state_;
  std_msgs::msg::Header last_header_;
  FrameGate frame_gate_;

  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::Subscription<omni_interfaces::msg::VisionTaskState>::SharedPtr mode_sub_;
  rclcpp::Subscription<omni_interfaces::msg::MissionStatus>::SharedPtr mission_sub_;
  rclcpp_lifecycle::LifecyclePublisher<vision_msgs::msg::Detection2DArray>::SharedPtr tracks_pub_;
  rclcpp_lifecycle::LifecyclePublisher<vision_msgs::msg::Detection2DArray>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;
};

}  // namespace omni_perception
