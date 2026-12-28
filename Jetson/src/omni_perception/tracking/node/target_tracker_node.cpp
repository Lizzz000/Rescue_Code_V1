// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include "tracking/node/target_tracker_node.hpp"
#include "tracking/node/track_ros_convert.hpp"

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
      settings_.candidate_classes, settings_.blue_class,
      settings_.selection, settings_.candidate_class_points);
    selector_->setFirstClass(std::to_string(settings_.first_class));
    selector_->setLaterTransports(false);
    blue_id_ = std::to_string(settings_.blue_class);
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
  const auto cutoff = now();
  frame_gate_.clear(cutoff.nanoseconds());
  active_ = true;
  clearOutputs(cutoff);
  timeout_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    [this] {checkTimeout();});
  RCLCPP_INFO(get_logger(), "target_tracker_node activated");
  return CallbackReturn::SUCCESS;
}

TargetTrackerNode::CallbackReturn TargetTrackerNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  timeout_timer_.reset();
  clearOutputs(now());
  active_ = false;
  last_header_ = std_msgs::msg::Header();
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
  if (active_) {clearOutputs(now());}
  active_ = false;
  tracker_.reset();
  selector_.reset();
  tracks_pub_.reset();
  target_pub_.reset();
  session_.reset();
  enabled_ = false;
  mission_stamp_ns_ = 0;
  mission_state_.reset();
  frame_gate_ = FrameGate{};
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
  const auto classes = rescue::declareRequired<std::vector<std::int64_t>>(
    *this, "candidate_class_ids", descriptor);
  const auto points = rescue::declareRequired<std::vector<double>>(
    *this, "candidate_class_points", descriptor);
  const auto blue = rescue::declareRequired<std::int64_t>(*this, "blue_class_id", descriptor);
  const auto first_class = rescue::declareRequired<std::int64_t>(
    *this, "first_class_id", descriptor);
  SelectionPolicy selection;
  rescue::declarePickupGeometry(*this, selection.camera, selection.gripper, selection.roi, descriptor);
  selection.camera.image_width_px = image_width;
  selection.camera.image_height_px = image_height;
  selection.target_x = rescue::declareRequired<double>(*this, "cargo_target_x", descriptor);
  selection.target_y = rescue::declareRequired<double>(*this, "cargo_target_y", descriptor);
  selection.align_tol_y = rescue::declareRequired<double>(*this, "cargo_align_tol_y", descriptor);
  selection.lateral_gate_norm = rescue::declareRequired<double>(
    *this, "cargo_lateral_gate_norm", descriptor);
  const double speed = rescue::declareRequired<double>(*this, "grasp_advance_speed_mps", descriptor);
  const double duration = rescue::declareRequired<double>(*this, "grasp_advance_duration_s", descriptor);
  if (!std::isfinite(speed) || speed < 0.0) {
    throw rescue::ConfigurationError("grasp_advance_speed_mps must be finite and nonnegative");
  }
  if (!std::isfinite(duration) || duration < 0.0) {
    throw rescue::ConfigurationError("grasp_advance_duration_s must be finite and nonnegative");
  }
  selection.advance_m = speed * duration;
  selection.orange_class = rescue::declareRequired<std::int64_t>(*this, "orange_class_id", descriptor);
  selection.first_single_green = rescue::declareRequired<bool>(
    *this, "first_trip_single_green", descriptor);
  const auto capacity = rescue::declareRequired<std::int64_t>(*this, "max_targets_per_trip", descriptor);
  if (capacity < 0 || capacity > std::numeric_limits<std::uint32_t>::max()) {
    throw rescue::ConfigurationError("max_targets_per_trip must fit uint32");
  }
  selection.capacity = static_cast<std::uint32_t>(capacity);
  if (first_class < 0 || first_class == blue ||
    std::find(classes.begin(), classes.end(), first_class) == classes.end())
  {
    throw rescue::ConfigurationError("first class must be a non-blue candidate");
  }
  if (selection.orange_class < 0 || selection.orange_class == blue ||
    selection.orange_class == first_class)
  {
    throw rescue::ConfigurationError("orange_class_id must differ from blue and first class");
  }
  const auto checkTopic = [](const std::string & topic, const char * name) {
      if (topic.empty() || topic.find_first_of(" \t\n\r\f\v") != std::string::npos) {
        throw rescue::ConfigurationError(std::string(name) + " must be nonempty and contain no whitespace");
      }
    };
  checkTopic(mission_topic, "mission_status_topic");
  checkTopic(detections_topic, "detections_topic");
  checkTopic(active_task_topic, "active_task_topic");

  try {
    settings_ = {
      detections_topic,
      active_task_topic,
      mission_topic,
      reset_timeout_s,
      TrackerParameters::validated(threshold, max_age, min_hits, iou, delta_t, inertia, use_byte),
      image_width,
      image_height,
      classes,
      points,
      blue,
      first_class,
      selection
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
  if (!state_changed && !later_changed) {return;}
  frame_gate_.clear(stamp);
  clearOutputs(msg->header.stamp);
}

void TargetTrackerNode::detectionsCallback(
  const vision_msgs::msg::Detection2DArray::ConstSharedPtr & msg)
{
  if (!rclcpp::ok(get_node_base_interface()->get_context())) {
    clearOutputs(builtin_interfaces::msg::Time{});
    return;
  }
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

  fresh_blues_.clear();
  auto tracks = tracker_->update(msg->detections.size(), [this, &msg](std::size_t i) {
      auto detection = RecognitionRosConversion::detection(msg->detections[i], i);
      // 蓝块首次出现就参与本帧夹口检查，不能等轨迹累计到 min_hits。
      if (detection.hypothesis &&
        RecognitionValueValidation::classId(*detection.hypothesis) == blue_id_)
      {
        if (eligibleBlueObstacle(detection, settings_.tracker.detection_threshold)) {
          fresh_blues_.push_back(detection.box);
        } else {
          detection.hypothesis.reset();
        }
      }
      return detection;
    });
  const auto selected = selector_->select(tracks, fresh_blues_);
  auto target_msg = TrackRosConversion::selected(tracks, selected, msg->header);

  if (rescue::qos::hasSubscribers(tracks_pub_)) {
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
  if (!active_ || !rclcpp::ok(get_node_base_interface()->get_context())) {return;}
  vision_msgs::msg::Detection2DArray empty;
  empty.header = last_header_;
  empty.header.stamp = stamp;
  if (rescue::qos::hasSubscribers(tracks_pub_)) {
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
