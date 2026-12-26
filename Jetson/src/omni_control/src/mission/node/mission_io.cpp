#include "omni_control/mission/node/mission_node.hpp"

#include <cmath>
#include <utility>
#include <omni_interfaces/common/ros/ros.hpp>
#include "omni_control/mission/field/field_geometry.hpp"

namespace omni_control
{

using omni_control_mission::GripperFeedback;
using omni_control_mission::MissionControlCmd;
using omni_control_mission::NormDetection;

namespace
{
bool acceptObservation(
  omni_control_mission::ObservationWindow & window, const std_msgs::msg::Header & header,
  std::int64_t now_ns, double arrival_s)
{
  std::int64_t stamp_ns;
  return RecognitionValidation::sourceTime(header.stamp, now_ns, stamp_ns) &&
         window.accept(stamp_ns, now_ns, arrival_s);
}
}  // namespace

void MissionNode::createInterfaces()
{
  autonomy_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel/autonomy", 1);
  status_pub_ = create_publisher<omni_interfaces::msg::MissionStatus>(
    "/mission/status", rescue::qos::transientLocalQos(10),
    rescue::qos::noIntraProcessPubOptions());

  vision_client_ = create_client<std_srvs::srv::SetBool>(params_.vision_srv);
  mode_client_ = create_client<omni_interfaces::srv::SetDriveMode>("/chassis/request_mission_mode");
  gripper_client_ = create_client<omni_interfaces::srv::GripperCommand>(
    "/chassis/gripper_command");
  clear_wd_client_ = create_client<std_srvs::srv::Trigger>("/chassis/clear_watchdog");

  telemetry_sub_ = create_subscription<omni_interfaces::msg::ChassisTelemetry>(
    "/chassis/telemetry", 20,
    [this](const omni_interfaces::msg::ChassisTelemetry::SharedPtr msg) {
      const double now_s = monotonicNowSeconds();
      last_telemetry_rx_s_ = now_s;
      input_.link_online = msg->link_online;
      input_.imu_ready = msg->imu_ready;
      input_.yaw_rate_rad_s = msg->gyro_z_rad_s;
      input_.watchdog_latched = msg->watchdog_latched;
      input_.motor_fault = msg->motor_fault;
      const bool pose_finite = std::isfinite(msg->odom_x_m) &&
        std::isfinite(msg->odom_y_m) && std::isfinite(msg->yaw_rad);
      // 驱动在重启帧先发布离线快照，时间戳归零也必须使旧场地标定失效。
      odom_.observe(msg->stm32_stamp_ms, msg->link_online && pose_finite,
        msg->odom_x_m, msg->odom_y_m, now_s);
      input_.raw_robot_pose = {
        pose_finite ? msg->odom_x_m : 0.0,
        pose_finite ? msg->odom_y_m : 0.0,
        pose_finite ? msg->yaw_rad : 0.0,
        msg->link_online && pose_finite};
      chassis_drive_mode_ = msg->drive_mode;
      // 外部遥控在 AUTO 下仍有速度优先权。接管期间不能继续累计进爪或退坡时间。
      const bool manual = msg->operator_override || msg->active_source == msg->SOURCE_TELEOP;
      if (!msg->link_online || manual || msg->watchdog_latched ||
        msg->motor_fault || odom_.pending)
      {
        feedback_.reset();
      } else {
        feedback_.observe(msg->stm32_stamp_ms, now_s,
          {msg->vx_mps, msg->vy_mps, msg->wz_rad_s}, msg->gyro_z_rad_s, msg->imu_ready,
          msg->stm32_enabled && msg->active_source == msg->SOURCE_AUTONOMY);
      }
      // 同一周期可能先后收到急停与解除快照，接管边沿即暂停，不能等下次定时器。
      if (manual && !input_.operator_override) {
        fsm_.handleControl(MissionControlCmd::Pause, now_s);
        stopResidualMotion();
      }
      input_.operator_override = manual;
      gripper_.observe(msg->last_gripper_req_id, msg->last_gripper_ack_status, input_);
    });

  task_sub_ = create_subscription<omni_interfaces::msg::VisionTaskState>(
    params_.task_topic,
    rescue::qos::transientLocalQos(1),
    [this](const omni_interfaces::msg::VisionTaskState::SharedPtr msg) {
      std::int64_t cutoff = 0;
      if (!RecognitionValidation::sourceTime(msg->header.stamp, now().nanoseconds(), cutoff)) {
        return;
      }
      const recognition::TaskSession next{msg->task, msg->epoch, cutoff};
      if (!recognition::isNewSession(vision_session_, next)) {
        return;
      }
      field_window_.clear(cutoff);
      target_window_.clear(cutoff);
      detections_window_.clear(cutoff);
      input_.whole_valid = false;
      input_.left_valid = false;
      input_.right_valid = false;
      input_.target_valid = false;
      input_.raw_detections_fresh = false;
      input_.raw_detections.clear();
      vision_session_ = next;
      input_.active_vision_task = msg->task;
    },
    rescue::qos::noIntraProcessSubOptions());

  field_sub_ = create_subscription<omni_interfaces::msg::FieldObservation>(
    params_.field_topic, rescue::qos::sensorDataQos(1),
    [this](const omni_interfaces::msg::FieldObservation::SharedPtr msg) {
      if (!acceptObservation(field_window_, msg->header, now().nanoseconds(), monotonicNowSeconds())) {
        return;
      }
      ++input_.field_seq;
      if (!omni_control_mission::field_geometry::validObservation(*msg)) {
        input_.whole_valid = false;
        input_.left_valid = false;
        input_.right_valid = false;
        return;
      }
      auto clean = *msg;
      omni_control_mission::field_geometry::sanitizeCenters(clean);
      const auto & edge = !clean.corners.empty() ? clean.corners :
        (!clean.left_region.empty() ? clean.left_region : clean.right_region);
      const auto yaw_err = omni_control_mission::field_geometry::farEdgeYawErrorRad(
        params_.config.camera, edge[0], edge[1]);
      if (!yaw_err) {
        input_.whole_valid = input_.left_valid = input_.right_valid = false;
        return;
      }
      input_.field_yaw_error_rad = *yaw_err;
      input_.whole_valid = clean.whole_center.valid;
      input_.whole_norm_x = clean.whole_center.x;
      input_.whole_norm_y = clean.whole_center.y;
      input_.left_valid = clean.left_center.valid;
      input_.left_norm_x = clean.left_center.x;
      input_.left_norm_y = clean.left_center.y;
      input_.right_valid = clean.right_center.valid;
      input_.right_norm_x = clean.right_center.x;
      input_.right_norm_y = clean.right_center.y;
    });

  target_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    params_.target_topic, rescue::qos::sensorDataQos(1),
    [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
      if (!acceptObservation(target_window_, msg->header, now().nanoseconds(), monotonicNowSeconds())) {
        return;
      }
      ++input_.target_seq;
      if (msg->detections.size() != 1U || params_.image_width <= 0 || params_.image_height <= 0) {
        input_.target_valid = false;
        return;
      }
      const auto & d = msg->detections.front();
      const double cx = d.bbox.center.position.x;
      const double cy = d.bbox.center.position.y;
      if (!RecognitionValidation::axisAlignedBox(d.bbox) || d.results.empty() ||
        !RecognitionValueValidation::hypothesis(d.results.front().hypothesis.class_id,
          d.results.front().hypothesis.score))
      {
        input_.target_valid = false;
        return;
      }
      input_.target_valid = true;
      input_.target_track_id = d.id;
      input_.target_norm_x = cx / static_cast<double>(params_.image_width);
      input_.target_norm_y = cy / static_cast<double>(params_.image_height);
      input_.target_class_id = RecognitionValueValidation::classId(d.results.front().hypothesis.class_id);
    });

  detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    params_.detections_topic, rescue::qos::sensorDataQos(1),
    [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
      if (!acceptObservation(detections_window_, msg->header, now().nanoseconds(), monotonicNowSeconds())) {
        return;
      }
      ++input_.raw_detections_seq;
      input_.raw_detections.clear();
      input_.raw_detections_fresh = false;
      if (params_.image_width <= 0 || params_.image_height <= 0) {
        return;
      }
      const double width = static_cast<double>(params_.image_width);
      const double height = static_cast<double>(params_.image_height);
      input_.raw_detections.reserve(msg->detections.size());
      for (const auto & detection : msg->detections) {
        const double cx = detection.bbox.center.position.x;
        const double cy = detection.bbox.center.position.y;
        if (!RecognitionValidation::axisAlignedBox(detection.bbox) || detection.results.empty()) {
          continue;
        }
        const auto & hypothesis = detection.results.front().hypothesis;
        if (!RecognitionValueValidation::hypothesis(hypothesis.class_id, hypothesis.score)) {continue;}
        NormDetection item;
        item.cx = cx / width;
        item.cy = cy / height;
        item.w = detection.bbox.size_x / width;
        item.h = detection.bbox.size_y / height;
        item.class_id = RecognitionValueValidation::classId(hypothesis.class_id);
        item.score = hypothesis.score;
        input_.raw_detections.push_back(std::move(item));
      }
      input_.raw_detections_fresh = true;
    });

  control_srv_ = create_service<omni_interfaces::srv::MissionControl>(
    "/mission/control",
    [this](
      const omni_interfaces::srv::MissionControl::Request::SharedPtr req,
      omni_interfaces::srv::MissionControl::Response::SharedPtr res) {
      if (!step_timer_) {
        res->accepted = false;
        res->state = static_cast<std::uint8_t>(fsm_.state());
        res->message = "mission node inactive";
        return;
      }
      if (req->command < omni_interfaces::srv::MissionControl::Request::CMD_START ||
        req->command > omni_interfaces::srv::MissionControl::Request::CMD_CLEAR_FAULT)
      {
        res->accepted = false;
        res->state = static_cast<std::uint8_t>(fsm_.state());
        res->message = "invalid command";
        return;
      }
      if (input_.operator_override &&
        req->command == omni_interfaces::srv::MissionControl::Request::CMD_START)
      {
        res->accepted = false;
        res->state = static_cast<std::uint8_t>(fsm_.state());
        res->message = "select AUTO before START";
        return;
      }
      res->accepted = fsm_.handleControl(
        static_cast<MissionControlCmd>(req->command), monotonicNowSeconds());
      res->state = static_cast<std::uint8_t>(fsm_.state());
      res->message = fsm_.stateName();
      if (res->accepted && req->command == omni_interfaces::srv::MissionControl::Request::CMD_CLEAR_FAULT) {
        feedback_.reset();
      }
      if (req->command == omni_interfaces::srv::MissionControl::Request::CMD_START && res->accepted) {
        last_drive_mode_ = 255U;
      }
      if (req->command == omni_interfaces::srv::MissionControl::Request::CMD_RESET) {
        gripper_ = {};
        odom_ = {};
        input_.odom_reset = false;
        input_.gripper_ack_seq = 0U;
        input_.gripper_state = GripperFeedback::Idle;
        const auto reset_cutoff = now().nanoseconds();
        field_window_.clear(reset_cutoff);
        target_window_.clear(reset_cutoff);
        detections_window_.clear(reset_cutoff);
        input_.whole_valid = false;
        input_.left_valid = false;
        input_.right_valid = false;
        input_.target_valid = false;
        input_.raw_detections_fresh = false;
        input_.raw_detections.clear();
        last_requested_vision_task_.clear();
        last_vision_req_s_ = -1.0;
      }
      if (req->command == omni_interfaces::srv::MissionControl::Request::CMD_PAUSE ||
        req->command == omni_interfaces::srv::MissionControl::Request::CMD_RESET)
      {
        stopResidualMotion();
      }
      publishStatus("control_cmd");
    });
}
}  // namespace omni_control
