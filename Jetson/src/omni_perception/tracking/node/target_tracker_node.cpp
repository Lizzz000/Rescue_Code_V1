// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include "tracking/node/target_tracker_node.hpp"
#include "tracking/node/track_ros_conversion.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

#include <omni_interfaces/common/ros/ros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace omni_perception
{

// 目标跟踪与选择生命周期节点：输出跟踪轨迹与最优待抓取物块。
TargetTrackerNode::TargetTrackerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("target_tracker_node", options)
{
}

TargetTrackerNode::CallbackReturn TargetTrackerNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    declareAndLoadParameters();
    frame_gate_.setTimeout(settings_.reset_timeout_s);
    tracker_ = std::make_unique<SegTracker>(settings_.tracker);
    selector_ = std::make_unique<TargetSelector>(
      settings_.image_width, settings_.image_height,
      settings_.blue_distance_ratio, settings_.candidate_classes, settings_.blue_class,
      SelectionPolicy{}, settings_.candidate_class_points);
    selector_->setFirstClass(std::to_string(settings_.first_class));
    selector_->setSupplyClasses(settings_.supply_classes);
    selector_->setLaterTransports(false);
    selector_->setSupplyQuotaReached(settings_.max_supply_count == 0);
    createRosInterfaces();
    RCLCPP_INFO(
      get_logger(), "target_tracker_node configured: %s -> ~/seg/tracks & ~/target",
      settings_.detections_topic.c_str());
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "target_tracker_node configure failed: %s", error.what());
    releaseResources();
    return CallbackReturn::FAILURE;
  }
}

TargetTrackerNode::CallbackReturn TargetTrackerNode::on_activate(
  const rclcpp_lifecycle::State & state)
{
  auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
  if (ret != CallbackReturn::SUCCESS) {
    return ret;
  }
  active_ = true;
  timeout_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    [this] {checkTimeout();});
  RCLCPP_INFO(get_logger(), "target_tracker_node activated");
  return CallbackReturn::SUCCESS;
}

TargetTrackerNode::CallbackReturn TargetTrackerNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  active_ = false;
  timeout_timer_.reset();
  if (tracker_) {tracker_->reset();}
  if (selector_) {selector_->reset();}
  last_header_ = std_msgs::msg::Header();
  frame_gate_.clear(0);
  RCLCPP_INFO(get_logger(), "target_tracker_node deactivated");
  return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
}

TargetTrackerNode::CallbackReturn TargetTrackerNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  releaseResources();
  RCLCPP_INFO(get_logger(), "target_tracker_node cleaned up");
  return CallbackReturn::SUCCESS;
}

TargetTrackerNode::CallbackReturn TargetTrackerNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  releaseResources();
  return CallbackReturn::SUCCESS;
}

void TargetTrackerNode::releaseResources()
{
  timeout_timer_.reset();
  detections_sub_.reset();
  mode_sub_.reset();
  mission_sub_.reset();
  tracks_pub_.reset();
  target_pub_.reset();
  tracker_.reset();
  selector_.reset();
  session_.reset();
  active_ = false;
  enabled_ = false;
  mission_stamp_ns_ = 0;
  mission_state_.reset();
  last_header_ = std_msgs::msg::Header();
}

void TargetTrackerNode::declareAndLoadParameters()
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  const auto detections_topic = rescue::declareRequired<std::string>(
    *this, "detections_topic", descriptor);
  const auto active_task_topic = rescue::declareRequired<std::string>(
    *this, "active_task_topic", descriptor);
  const auto mission_topic = rescue::declareRequired<std::string>(
    *this, "mission_status_topic", descriptor);
  const double threshold = rescue::declareRequired<double>(
    *this, "det_threshold", descriptor);
  const double iou = rescue::declareRequired<double>(
    *this, "iou_threshold", descriptor);
  const double inertia = rescue::declareRequired<double>(
    *this, "inertia", descriptor);
  const auto max_age = rescue::declareRequired<std::int64_t>(*this, "max_age", descriptor);
  const auto min_hits = rescue::declareRequired<std::int64_t>(*this, "min_hits", descriptor);
  const auto delta_t = rescue::declareRequired<std::int64_t>(*this, "delta_t", descriptor);
  const bool use_byte = rescue::declareRequired<bool>(*this, "use_byte", descriptor);
  const auto reset_timeout_s = rescue::declareRequired<double>(
    *this, "reset_timeout_s", descriptor);

  const auto image_width = rescue::declareRequired<std::int64_t>(*this, "image_width", descriptor);
  const auto image_height = rescue::declareRequired<std::int64_t>(
    *this, "image_height", descriptor);
  const auto ratio = rescue::declareRequired<double>(
    *this, "blue_min_distance_ratio", descriptor);
  const auto classes = rescue::declareRequired<std::vector<std::int64_t>>(
    *this, "candidate_class_ids", descriptor);
  std::vector<double> points;
  if (has_parameter("candidate_class_points")) {
    get_parameter("candidate_class_points", points);
  } else if (!parameters_declared_) {
    points = declare_parameter<std::vector<double>>(
      "candidate_class_points", std::vector<double>{}, descriptor);
  }
  parameters_declared_ = true;
  const auto blue = rescue::declareRequired<std::int64_t>(*this, "blue_class_id", descriptor);
  const auto first_class = rescue::declareRequired<std::int64_t>(
    *this, "first_class_id", descriptor);
  const auto supply_classes = rescue::declareRequired<std::vector<std::int64_t>>(
    *this, "supply_class_ids", descriptor);
  const auto max_supply_count = rescue::declareRequired<std::int64_t>(
    *this, "max_supply_count", descriptor);

  if (max_supply_count < 0 ||
    max_supply_count > static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()))
  {
    throw rescue::ConfigurationError("max_supply_count must be in [0, UINT32_MAX]");
  }
  if (first_class < 0 || first_class == blue ||
    std::find(classes.begin(), classes.end(), first_class) == classes.end() ||
    mission_topic.empty() || mission_topic.find_first_of(" \t\n\r\f\v") != std::string::npos)
  {
    throw rescue::ConfigurationError("first class must be a non-blue candidate");
  }

  try {
    settings_ = {
      detections_topic,
      active_task_topic,
      mission_topic,
      reset_timeout_s,
      TrackerParameters::validated(threshold, max_age, min_hits, iou, delta_t, inertia, use_byte),
      image_width,
      image_height,
      ratio,
      classes,
      points,
      blue,
      first_class,
      supply_classes,
      max_supply_count
    };
  } catch (const std::invalid_argument & error) {
    throw rescue::ConfigurationError(error.what());
  }
}

void TargetTrackerNode::createRosInterfaces()
{
  tracks_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>(
    "~/seg/tracks", rescue::qos::sensorDataQos(1));
  target_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>(
    "~/target", rescue::qos::sensorDataQos(1));

  mode_sub_ = create_subscription<omni_interfaces::msg::VisionTaskState>(
    settings_.active_task_topic,
    rescue::qos::transientLocalQos(1),
    [this](omni_interfaces::msg::VisionTaskState::ConstSharedPtr msg) {modeCallback(msg);},
    rescue::qos::noIntraProcessSubOptions());

  mission_sub_ = create_subscription<omni_interfaces::msg::MissionStatus>(
    settings_.mission_status_topic,
    rescue::qos::transientLocalQos(1),
    [this](omni_interfaces::msg::MissionStatus::ConstSharedPtr msg) {missionCallback(msg);},
    rescue::qos::noIntraProcessSubOptions());

  detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    settings_.detections_topic,
    rescue::qos::sensorDataQos(1),
    [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {detectionsCallback(msg);});
}

void TargetTrackerNode::modeCallback(
  const omni_interfaces::msg::VisionTaskState::ConstSharedPtr & msg)
{
  std::int64_t source_stamp;
  if (!RecognitionValidation::sourceTime(msg->header.stamp, now().nanoseconds(), source_stamp)) {
    return;
  }
  recognition::TaskSession next{msg->task, msg->epoch, source_stamp};
  if (!recognition::isNewSession(session_, next)) {return;}
  session_ = std::move(next);
  enabled_ = session_->task == omni_interfaces::msg::VisionTaskState::TASK_SEG;
  frame_gate_.clear(source_stamp);
  clearOutputs(msg->header.stamp);
}

void TargetTrackerNode::missionCallback(
  const omni_interfaces::msg::MissionStatus::ConstSharedPtr & msg)
{
  using omni_interfaces::msg::MissionStatus;
  if (!selector_) {return;}
  std::int64_t stamp;
  if (!RecognitionValidation::sourceTime(msg->header.stamp, now().nanoseconds(), stamp) ||
    !RecognitionValidation::missionStatusEnums(*msg))
  {
    return;
  }
  if (stamp < mission_stamp_ns_) {return;}
  mission_stamp_ns_ = stamp;
  const bool state_changed = !mission_state_ || *mission_state_ != msg->state;
  mission_state_ = msg->state;
  const bool later = msg->trip_phase == MissionStatus::TRIP_SUBSEQUENT;
  const bool later_changed = selector_->setLaterTransports(later);
  const bool quota_reached =
    msg->delivered_supply_count >= static_cast<std::uint32_t>(settings_.max_supply_count);
  const bool quota_changed = selector_->setSupplyQuotaReached(quota_reached);
  if (!state_changed && !later_changed && !quota_changed) {return;}
  frame_gate_.clear(stamp);
  clearOutputs(msg->header.stamp);
}

void TargetTrackerNode::detectionsCallback(
  const vision_msgs::msg::Detection2DArray::ConstSharedPtr & msg)
{
  if (!active_ || !enabled_ || !tracker_ || !selector_) {return;}
  const auto current = now().nanoseconds();
  std::int64_t stamp;
  if (!RecognitionValidation::sourceTime(msg->header.stamp, current, stamp)) {return;}
  if (!frame_gate_.accepts(stamp, current)) {return;}
  const auto arrival = FrameGate::Clock::now();
  if (frame_gate_.historyChanged(stamp, msg->header.frame_id) || frame_gate_.expired(arrival)) {
    tracker_->reset();
    selector_->reset();
  }

  auto tracks = tracker_->update(msg->detections.size(), [&msg](std::size_t i) {
      return RecognitionRosConversion::detection(msg->detections[i], i);
    });
  const auto selected = selector_->select(tracks);
  auto target_msg = TrackRosConversion::selected(tracks, selected, msg->header);

  if (tracks_pub_ && tracks_pub_->is_activated() && tracks_pub_->get_subscription_count() > 0) {
    tracks_pub_->publish(TrackRosConversion::tracked(std::move(tracks), msg->header));
  }
  if (target_pub_ && target_pub_->is_activated()) {
    target_pub_->publish(std::move(target_msg));
  }

  last_header_ = msg->header;
  frame_gate_.record(stamp, msg->header.frame_id, arrival);
}

void TargetTrackerNode::clearOutputs(const builtin_interfaces::msg::Time & stamp)
{
  if (tracker_) {tracker_->reset();}
  if (selector_) {selector_->reset();}
  if (!active_) {return;}
  vision_msgs::msg::Detection2DArray empty;
  empty.header = last_header_;
  empty.header.stamp = stamp;
  if (tracks_pub_ && tracks_pub_->is_activated() && tracks_pub_->get_subscription_count() > 0) {
    tracks_pub_->publish(empty);
  }
  if (target_pub_ && target_pub_->is_activated()) {
    target_pub_->publish(empty);
  }
}

void TargetTrackerNode::checkTimeout()
{
  if (frame_gate_.expired(FrameGate::Clock::now())) {
    const auto cutoff = now();
    clearOutputs(static_cast<builtin_interfaces::msg::Time>(cutoff));
    frame_gate_.clear(cutoff.nanoseconds());
  }
}

}  // namespace omni_perception

RCLCPP_COMPONENTS_REGISTER_NODE(omni_perception::TargetTrackerNode)
