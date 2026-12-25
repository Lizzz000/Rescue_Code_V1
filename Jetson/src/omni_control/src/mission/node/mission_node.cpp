#include "omni_control/mission/node/mission_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <omni_interfaces/common/ros/ros.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "omni_control/mission/field/field_geometry.hpp"

namespace omni_control
{

using omni_control_mission::GripperFeedback;
using omni_control_mission::MissionConfig;
using omni_control_mission::MissionControlCmd;
using omni_control_mission::NormDetection;
using omni_control_mission::OmniMissionStateMachine;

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

// 任务节点实现：汇总底盘/视觉输入，周期步进状态机并调度底层服务。
MissionNode::MissionNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("mission_node", options)
{
}

double MissionNode::monotonicNowSeconds() const
{
  if (use_sim_time_) {
    return now().seconds();
  }
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now() - steady_epoch_).count();
}

MissionNode::CallbackReturn MissionNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    use_sim_time_ = has_parameter("use_sim_time") ? get_parameter("use_sim_time").as_bool() : false;
    steady_epoch_ = std::chrono::steady_clock::now();

    // 声明并加载必填任务参数（与 config_loader.py 双向校验一致）
    MissionConfig cfg;
    cfg.auto_start = rescue::declareRequired<bool>(*this, "auto_start");
    cfg.max_targets_per_trip = static_cast<std::uint32_t>(
      rescue::declareRequired<int>(*this, "max_targets_per_trip"));
    cfg.first_trip_single_green = rescue::declareRequired<bool>(*this, "first_trip_single_green");
    cfg.operator_clear_required = rescue::declareRequired<bool>(*this, "operator_clear_required");
    cfg.gripper_wait_timeout_s = rescue::declareRequired<double>(*this, "gripper_wait_timeout_s");
    cfg.arena_half_extent_m = rescue::declareRequired<double>(*this, "arena_half_extent_m");
    cfg.avoid_opponent_safe_zone = rescue::declareRequired<bool>(
      *this, "avoid_opponent_safe_zone");
    cfg.cargo_ids.green = std::to_string(rescue::declareRequired<int>(*this, "green_class_id"));
    cfg.cargo_ids.blue = std::to_string(rescue::declareRequired<int>(*this, "blue_class_id"));
    cfg.cargo_ids.black = std::to_string(rescue::declareRequired<int>(*this, "black_class_id"));
    cfg.cargo_ids.orange = std::to_string(rescue::declareRequired<int>(*this, "orange_class_id"));
    cfg.start_pose.x_m = rescue::declareRequired<double>(*this, "start_x_m");
    cfg.start_pose.y_m = rescue::declareRequired<double>(*this, "start_y_m");
    cfg.start_pose.yaw_rad = rescue::declareRequired<double>(*this, "start_yaw_rad");
    cfg.start_pose.valid = true;
    cfg.initial_speed_mps = rescue::declareRequired<double>(*this, "initial_speed_mps");
    cfg.initial_duration_s = rescue::declareRequired<double>(*this, "initial_duration_s");
    cfg.pile_x_m = rescue::declareRequired<double>(*this, "pile_x_m");
    cfg.pile_y_m = rescue::declareRequired<double>(*this, "pile_y_m");
    cfg.center_search_standoff_m = rescue::declareRequired<double>(
      *this, "center_search_standoff_m");
    cfg.safe_zone_pose.x_m = rescue::declareRequired<double>(*this, "safe_zone_x_m");
    cfg.safe_zone_pose.y_m = rescue::declareRequired<double>(*this, "safe_zone_y_m");
    cfg.safe_zone_pose.yaw_rad = rescue::declareRequired<double>(*this, "safe_zone_yaw_rad");
    cfg.safe_zone_pose.valid = true;
    cfg.left_half_lateral_offset_m = rescue::declareRequired<double>(
      *this, "left_half_lateral_offset_m");
    cfg.right_half_lateral_offset_m = rescue::declareRequired<double>(
      *this, "right_half_lateral_offset_m");
    cfg.scatter_enabled = rescue::declareRequired<bool>(*this, "scatter_enabled");
    cfg.scatter_spin_angle_rad = rescue::declareRequired<double>(*this, "scatter_spin_angle_rad");
    cfg.scatter_spin_wz_rad_s = rescue::declareRequired<double>(*this, "scatter_spin_wz_rad_s");
    cfg.scatter_spin_vx_mps = rescue::declareRequired<double>(*this, "scatter_spin_vx_mps");
    cfg.scatter_timeout_s = rescue::declareRequired<double>(*this, "scatter_timeout_s");
    gripper_open_deg_ = rescue::declareRequired<double>(*this, "gripper_open_deg");
    gripper_close_deg_ = rescue::declareRequired<double>(*this, "gripper_close_deg");
    const int gripper_cmd_timeout_ms = rescue::declareRequired<int>(*this, "gripper_cmd_timeout_ms");
    if (gripper_cmd_timeout_ms < 0 || gripper_cmd_timeout_ms > 65535) {
      throw rescue::ConfigurationError("gripper_cmd_timeout_ms must be in [0, 65535]");
    }
    gripper_timeout_ms_ = static_cast<std::uint16_t>(gripper_cmd_timeout_ms);
    cfg.keep_closed_while_moving = rescue::declareRequired<bool>(
      *this, "keep_closed_while_moving");
    cfg.grasp_advance_speed_mps = rescue::declareRequired<double>(
      *this, "grasp_advance_speed_mps");
    cfg.grasp_advance_duration_s = rescue::declareRequired<double>(
      *this, "grasp_advance_duration_s");
    rescue::declarePickupGeometry(*this, cfg.camera, cfg.gripper_region, cfg.roi);
    cfg.blue_avoid_enabled = rescue::declareRequired<bool>(*this, "blue_avoid_enabled");
    cfg.blue_avoid_clearance_m = rescue::declareRequired<double>(*this, "blue_avoid_clearance_m");
    cfg.blue_avoid_lookahead_m = rescue::declareRequired<double>(*this, "blue_avoid_lookahead_m");
    cfg.blue_avoid_min_confidence = rescue::declareRequired<double>(
      *this, "blue_avoid_min_confidence");
    cfg.roi_min_confidence = rescue::declareRequired<double>(*this, "roi_min_confidence");
    cfg.roi_confirm_frames = static_cast<std::uint32_t>(
      rescue::declareRequired<int>(*this, "roi_confirm_frames"));
    cfg.roi_min_pass_frames = static_cast<std::uint32_t>(
      rescue::declareRequired<int>(*this, "roi_min_pass_frames"));
    cfg.roi_timeout_s = rescue::declareRequired<double>(*this, "roi_timeout_s");
    cfg.roi_fail_retreat_speed_mps = rescue::declareRequired<double>(
      *this, "roi_fail_retreat_speed_mps");
    cfg.roi_fail_retreat_duration_s = rescue::declareRequired<double>(
      *this, "roi_fail_retreat_duration_s");
    cfg.roi_fail_turn_away_rad = rescue::declareRequired<double>(*this, "roi_fail_turn_away_rad");
    cfg.whole_target_x = rescue::declareRequired<double>(*this, "whole_target_x");
    cfg.whole_target_y = rescue::declareRequired<double>(*this, "whole_target_y");
    cfg.left_half_target_x = rescue::declareRequired<double>(*this, "left_half_target_x");
    cfg.left_half_target_y = rescue::declareRequired<double>(*this, "left_half_target_y");
    cfg.right_half_target_x = rescue::declareRequired<double>(*this, "right_half_target_x");
    cfg.right_half_target_y = rescue::declareRequired<double>(*this, "right_half_target_y");
    cfg.zone_align_tol_x = rescue::declareRequired<double>(*this, "zone_align_tol_x");
    cfg.zone_align_tol_y = rescue::declareRequired<double>(*this, "zone_align_tol_y");
    cfg.zone_align_confirm_frames = static_cast<std::uint32_t>(
      rescue::declareRequired<std::int64_t>(*this, "zone_align_confirm_frames"));
    cfg.zone_parallel_tol_rad = rescue::declareRequired<double>(*this, "zone_parallel_tol_rad");
    if (!(cfg.zone_parallel_tol_rad > 0.0 && cfg.zone_parallel_tol_rad <= 0.174533)) {
      throw std::invalid_argument("zone_parallel_tol_rad must be in (0, 10 degrees]");
    }
    cfg.zone_align_timeout_s = rescue::declareRequired<double>(*this, "zone_align_timeout_s");
    cfg.release_speed_mps = rescue::declareRequired<double>(*this, "release_speed_mps");
    cfg.release_advance_m = rescue::declareRequired<double>(*this, "release_advance_m");
    cfg.retreat_speed_mps = rescue::declareRequired<double>(*this, "retreat_speed_mps");
    cfg.retreat_duration_s = rescue::declareRequired<double>(*this, "retreat_duration_s");
    cfg.realign_update_yaw = rescue::declareRequired<bool>(*this, "realign_update_yaw");
    cfg.nav_kp_xy = rescue::declareRequired<double>(*this, "nav_kp_xy");
    cfg.command_delay_s = rescue::declareRequired<double>(*this, "command_delay_s");
    cfg.load_boost_limit = rescue::declareRequired<double>(*this, "load_boost_limit");
    if (!(cfg.command_delay_s >= 0.0 && cfg.command_delay_s <= 0.15 &&
      cfg.load_boost_limit >= 0.0 && cfg.load_boost_limit <= 0.15))
    {
      throw std::invalid_argument("command_delay_s and load_boost_limit must be in [0, 0.15]");
    }
    cfg.nav_max_speed_mps = rescue::declareRequired<double>(*this, "nav_max_speed_mps");
    cfg.nav_kp_yaw = rescue::declareRequired<double>(*this, "nav_kp_yaw");
    cfg.nav_max_wz_rad_s = rescue::declareRequired<double>(*this, "nav_max_wz_rad_s");
    cfg.nav_pos_tol_m = rescue::declareRequired<double>(*this, "nav_pos_tol_m");
    cfg.nav_yaw_tol_rad = rescue::declareRequired<double>(*this, "nav_yaw_tol_rad");
    cfg.cargo_target_x = rescue::declareRequired<double>(*this, "cargo_target_x");
    cfg.cargo_target_y = rescue::declareRequired<double>(*this, "cargo_target_y");
    cfg.cargo_align_tol_x = rescue::declareRequired<double>(*this, "cargo_align_tol_x");
    cfg.cargo_align_tol_y = rescue::declareRequired<double>(*this, "cargo_align_tol_y");
    cfg.cargo_align_confirm_frames = static_cast<std::uint32_t>(
      rescue::declareRequired<int>(*this, "cargo_align_confirm_frames"));
    cfg.servo_kp_zone = rescue::declareRequired<double>(*this, "servo_kp_zone");
    cfg.servo_max_zone_mps = rescue::declareRequired<double>(*this, "servo_max_zone_mps");
    cfg.servo_kp_cargo = rescue::declareRequired<double>(*this, "servo_kp_cargo");
    cfg.servo_max_cargo_mps = rescue::declareRequired<double>(*this, "servo_max_cargo_mps");
    cfg.safe_search_half_angle_rad = rescue::declareRequired<double>(
      *this, "safe_search_half_angle_rad");
    cfg.safe_search_wz_rad_s = rescue::declareRequired<double>(*this, "safe_search_wz_rad_s");
    cfg.scan_wz_rad_s = rescue::declareRequired<double>(*this, "scan_wz_rad_s");
    cfg.scan_half_sector_rad = rescue::declareRequired<double>(*this, "scan_half_sector_rad");
    cfg.cargo_lateral_gate_norm = rescue::declareRequired<double>(
      *this, "cargo_lateral_gate_norm");
    cfg.cargo_servo_timeout_s = rescue::declareRequired<double>(*this, "cargo_servo_timeout_s");
    cfg.search_patrol_period_s = rescue::declareRequired<double>(*this, "search_patrol_period_s");
    cfg.roi_fail_strafe_speed_mps = rescue::declareRequired<double>(
      *this, "roi_fail_strafe_speed_mps");
    departure_zone_ = rescue::declareRequired<std::string>(*this, "active_departure_zone");
    image_width_ = rescue::declareRequired<int>(*this, "image_width");
    image_height_ = rescue::declareRequired<int>(*this, "image_height");
    if (image_width_ <= 0 || image_height_ <= 0) {
      throw rescue::ConfigurationError("image_width and image_height must be positive");
    }
    cfg.camera.image_width_px = static_cast<double>(image_width_);
    cfg.camera.image_height_px = static_cast<double>(image_height_);
    camera_ = cfg.camera;
    fsm_ = OmniMissionStateMachine(cfg);

    const auto task_topic = rescue::declareRequired<std::string>(*this, "vision_task_topic");
    const auto field_topic = rescue::declareRequired<std::string>(*this, "field_topic");
    const auto target_topic = rescue::declareRequired<std::string>(*this, "target_topic");
    const auto vision_srv = rescue::declareRequired<std::string>(*this, "vision_service");
    const auto detections_topic = rescue::declareRequired<std::string>(*this, "detections_topic");

    autonomy_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel/autonomy", 1);
    status_pub_ = create_publisher<omni_interfaces::msg::MissionStatus>(
      "/mission/status", rescue::qos::transientLocalQos(10),
      rescue::qos::noIntraProcessPubOptions());

    vision_client_ = create_client<std_srvs::srv::SetBool>(vision_srv);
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
        input_.yaw_rate_rad_s = msg->imu_ready ? msg->gyro_z_rad_s : msg->wz_rad_s;
        input_.watchdog_latched = msg->watchdog_latched;
        input_.motor_fault = msg->motor_fault;
        const bool pose_finite = std::isfinite(msg->odom_x_m) &&
          std::isfinite(msg->odom_y_m) && std::isfinite(msg->yaw_rad);
        // 驱动在重启帧先发布离线快照，时间戳归零也必须使旧场地标定失效。
        const auto stamp_delta = static_cast<std::int32_t>(msg->stm32_stamp_ms - last_stm32_stamp_ms_);
        if (has_stm32_stamp_ && (stamp_delta < -50 || (stamp_delta < 0 && msg->stm32_stamp_ms == 0U))) {
          pending_odom_reset_ = true;
          has_stm32_stamp_ = false;
        }
        if (pose_finite && msg->link_online) {
          const bool pose_jump = has_raw_pose_ && last_pose_rx_s_ >= 0.0 &&
            (now_s - last_pose_rx_s_) < 0.25 &&
            std::hypot(msg->odom_x_m - last_raw_x_m_, msg->odom_y_m - last_raw_y_m_) > 0.50;
          if (pose_jump) {
            pending_odom_reset_ = true;
          }
          last_stm32_stamp_ms_ = msg->stm32_stamp_ms;
          has_stm32_stamp_ = true;
          last_raw_x_m_ = msg->odom_x_m;
          last_raw_y_m_ = msg->odom_y_m;
          has_raw_pose_ = true;
          last_pose_rx_s_ = now_s;
        }
        input_.raw_robot_pose = {
          pose_finite ? msg->odom_x_m : 0.0,
          pose_finite ? msg->odom_y_m : 0.0,
          pose_finite ? msg->yaw_rad : 0.0,
          msg->link_online && pose_finite};
        chassis_drive_mode_ = msg->drive_mode;
        // 外部遥控在 AUTO 下仍有速度优先权。接管期间不能继续累计进爪或退坡时间。
        const bool manual = msg->operator_override || msg->active_source == msg->SOURCE_TELEOP;
        if (!msg->link_online || manual || msg->watchdog_latched ||
          msg->motor_fault || pending_odom_reset_)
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
        last_tlm_gripper_req_id_ = msg->last_gripper_req_id;
        last_tlm_gripper_ack_status_ = msg->last_gripper_ack_status;
        if (active_gripper_req_id_ != 0U && msg->last_gripper_req_id == active_gripper_req_id_) {
          input_.gripper_ack_seq = inflight_gripper_seq_;
          input_.gripper_state = static_cast<GripperFeedback>(msg->last_gripper_ack_status);
        }
      });

    task_sub_ = create_subscription<omni_interfaces::msg::VisionTaskState>(
      task_topic,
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
      field_topic, rescue::qos::sensorDataQos(1),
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
          camera_, edge[0], edge[1]);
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
      target_topic, rescue::qos::sensorDataQos(1),
      [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
        if (!acceptObservation(target_window_, msg->header, now().nanoseconds(), monotonicNowSeconds())) {
          return;
        }
        ++input_.target_seq;
        if (msg->detections.size() != 1U || image_width_ <= 0 || image_height_ <= 0) {
          input_.target_valid = false;
          return;
        }
        const auto & d = msg->detections.front();
        const double cx = d.bbox.center.position.x;
        const double cy = d.bbox.center.position.y;
        if (!std::isfinite(cx) || !std::isfinite(cy)) {
          input_.target_valid = false;
          return;
        }
        input_.target_valid = true;
        input_.target_track_id = d.id;
        input_.target_norm_x = cx / static_cast<double>(image_width_);
        input_.target_norm_y = cy / static_cast<double>(image_height_);
        if (d.results.empty()) {
          input_.target_class_id.clear();
        } else {
          const auto & raw_id = d.results.front().hypothesis.class_id;
          const auto canonical = RecognitionValueValidation::classId(raw_id);
          input_.target_class_id = canonical.empty() ? raw_id : canonical;
        }
      });

    detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detections_topic, rescue::qos::sensorDataQos(1),
      [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
        if (!acceptObservation(detections_window_, msg->header, now().nanoseconds(), monotonicNowSeconds())) {
          return;
        }
        ++input_.raw_detections_seq;
        input_.raw_detections.clear();
        input_.raw_detections_fresh = false;
        if (image_width_ <= 0 || image_height_ <= 0) {
          return;
        }
        const double width = static_cast<double>(image_width_);
        const double height = static_cast<double>(image_height_);
        input_.raw_detections.reserve(msg->detections.size());
        for (const auto & detection : msg->detections) {
          const double cx = detection.bbox.center.position.x;
          const double cy = detection.bbox.center.position.y;
          const double sx = detection.bbox.size_x;
          const double sy = detection.bbox.size_y;
          if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(sx) || !std::isfinite(sy)) {
            continue;
          }
          NormDetection item;
          item.cx = cx / width;
          item.cy = cy / height;
          item.w = sx / width;
          item.h = sy / height;
          if (!detection.results.empty()) {
            const double score = detection.results.front().hypothesis.score;
            if (!std::isfinite(score)) {
              continue;
            }
            const auto & raw_id = detection.results.front().hypothesis.class_id;
            const auto canonical = RecognitionValueValidation::classId(raw_id);
            item.class_id = canonical.empty() ? raw_id : canonical;
            item.score = score;
          }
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
          active_gripper_req_id_ = 0U;
          inflight_gripper_seq_ = 0U;
          dispatched_gripper_seq_ = 0U;
          last_tlm_gripper_req_id_ = 0U;
          last_tlm_gripper_ack_status_ = 0U;
          last_stm32_stamp_ms_ = 0U;
          has_stm32_stamp_ = false;
          last_raw_x_m_ = 0.0;
          last_raw_y_m_ = 0.0;
          has_raw_pose_ = false;
          last_pose_rx_s_ = -1.0;
          pending_odom_reset_ = false;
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

    RCLCPP_INFO(
      get_logger(), "mission_node configured: zone=%s target=%s",
      departure_zone_.c_str(), target_topic.c_str());
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "mission_node configure failed: %s", error.what());
    releaseResources();
    return CallbackReturn::FAILURE;
  }
}

MissionNode::CallbackReturn MissionNode::on_activate(const rclcpp_lifecycle::State & state)
{
  auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
  if (ret != CallbackReturn::SUCCESS) {
    return ret;
  }
  last_drive_mode_ = 255U;
  chassis_drive_mode_ = 255U;
  last_drive_mode_req_s_ = -1.0;
  last_requested_vision_task_.clear();
  if (use_sim_time_) {
    step_timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(20),
      [this]() { onStepTimer(); });
  } else {
    step_timer_ = create_wall_timer(
      std::chrono::milliseconds(20),
      [this]() { onStepTimer(); });
  }
  RCLCPP_INFO(get_logger(), "mission_node activated");
  return CallbackReturn::SUCCESS;
}

MissionNode::CallbackReturn MissionNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  step_timer_.reset();
  stopResidualMotion();
  fsm_.handleControl(MissionControlCmd::Pause, monotonicNowSeconds());
  RCLCPP_INFO(get_logger(), "mission_node deactivated");
  return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
}

MissionNode::CallbackReturn MissionNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  releaseResources();
  RCLCPP_INFO(get_logger(), "mission_node cleaned up");
  return CallbackReturn::SUCCESS;
}

MissionNode::CallbackReturn MissionNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  releaseResources();
  return CallbackReturn::SUCCESS;
}

void MissionNode::releaseResources()
{
  step_timer_.reset();
  control_srv_.reset();
  vision_client_.reset();
  mode_client_.reset();
  gripper_client_.reset();
  clear_wd_client_.reset();
  telemetry_sub_.reset();
  task_sub_.reset();
  field_sub_.reset();
  target_sub_.reset();
  detections_sub_.reset();
  autonomy_pub_.reset();
  status_pub_.reset();
  feedback_.reset();
  input_ = {};
  last_telemetry_rx_s_ = -1.0;
  target_window_ = {};
  field_window_ = {};
  detections_window_ = {};
  vision_session_.reset();
  last_requested_vision_task_.clear();
  last_vision_req_s_ = -1.0;
  last_clear_wd_req_s_ = -1.0;
  last_drive_mode_ = 255U;
  chassis_drive_mode_ = 255U;
  last_drive_mode_req_s_ = -1.0;
  dispatched_gripper_seq_ = 0U;
  inflight_gripper_seq_ = 0U;
  active_gripper_req_id_ = 0U;
  last_tlm_gripper_req_id_ = 0U;
  last_tlm_gripper_ack_status_ = 0U;
  last_stm32_stamp_ms_ = 0U;
  has_stm32_stamp_ = false;
  last_raw_x_m_ = 0.0;
  last_raw_y_m_ = 0.0;
  has_raw_pose_ = false;
  last_pose_rx_s_ = -1.0;
  pending_odom_reset_ = false;
  last_status_pub_s_ = -1.0;
  last_pub_state_ = 255U;
  last_pub_detail_.clear();
  last_pub_delivered_ = 0U;
  last_pub_holding_ = false;
  last_pub_vision_task_.clear();
  was_moving_ = false;
}

void MissionNode::onStepTimer()
{
  const double t_now = monotonicNowSeconds();
  input_.now_s = t_now;
  if (last_telemetry_rx_s_ < 0.0 || (t_now - last_telemetry_rx_s_) >= 0.25 ||
    feedback_.expired(t_now))
  {
    input_.link_online = false;
    input_.raw_robot_pose.valid = false;
  }
  if (!target_window_.fresh(t_now)) {
    input_.target_valid = false;
  }
  if (!field_window_.fresh(t_now)) {
    input_.whole_valid = false;
    input_.left_valid = false;
    input_.right_valid = false;
  }
  if (!detections_window_.fresh(t_now)) {
    input_.raw_detections_fresh = false;
  }

  input_.odom_reset = pending_odom_reset_;
  pending_odom_reset_ = false;
  const auto previous_state = fsm_.state();
  auto out = fsm_.step(input_);
  if (previous_state != fsm_.state() &&
    (previous_state == omni_control_mission::MissionState::FaultRecovery ||
    fsm_.state() == omni_control_mission::MissionState::FaultRecovery))
  {
    feedback_.reset();
  }
  out.twist = feedback_.apply(out.publish_twist ? out.twist : omni_control_mission::Twist2D{},
    previous_state, fsm_.holdingCargo(), t_now, fsm_.config());
  if (previous_state == omni_control_mission::MissionState::GraspCargo &&
    fsm_.state() == omni_control_mission::MissionState::ConfirmCargoRoi)
  {
    // 闭爪前采集、闭爪后才送达的分割帧不能用于验收。
    detections_window_.clear(now().nanoseconds());
    input_.raw_detections_fresh = false;
  }
  input_.odom_reset = false;

  const bool moving = out.publish_twist &&
    (out.twist.vx != 0.0 || out.twist.vy != 0.0 || out.twist.wz != 0.0);
  if (out.publish_twist && autonomy_pub_ && autonomy_pub_->is_activated()) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = out.twist.vx;
    twist.linear.y = out.twist.vy;
    twist.angular.z = out.twist.wz;
    autonomy_pub_->publish(twist);
  }
  if (moving) {
    was_moving_ = true;
  } else if (was_moving_) {
    publishZeroTwist();
    was_moving_ = false;
  }

  if (out.gripper_cmd_seq != 0U && out.gripper_cmd_seq != dispatched_gripper_seq_ &&
    gripper_client_ && gripper_client_->service_is_ready())
  {
    const auto seq = out.gripper_cmd_seq;
    const bool open = out.request_gripper_open;
    dispatched_gripper_seq_ = seq;
    active_gripper_req_id_ = 0U;
    input_.gripper_ack_seq = 0U;
    input_.gripper_state = GripperFeedback::Moving;
    auto req = std::make_shared<omni_interfaces::srv::GripperCommand::Request>();
    req->action = open ?
      omni_interfaces::srv::GripperCommand::Request::ACTION_OPEN :
      omni_interfaces::srv::GripperCommand::Request::ACTION_CLOSE;
    req->target_deg = static_cast<float>(open ? gripper_open_deg_ : gripper_close_deg_);
    req->timeout_ms = gripper_timeout_ms_;
    gripper_client_->async_send_request(
      req, [this, seq](rclcpp::Client<omni_interfaces::srv::GripperCommand>::SharedFuture fut) {
        if (seq != dispatched_gripper_seq_) {
          return;
        }
        const auto res = fut.get();
        if (!res || !res->accepted) {
          input_.gripper_ack_seq = seq;
          input_.gripper_state = GripperFeedback::Rejected;
          return;
        }
        active_gripper_req_id_ = res->req_id;
        inflight_gripper_seq_ = seq;
        if (last_tlm_gripper_req_id_ == active_gripper_req_id_) {
          input_.gripper_ack_seq = seq;
          input_.gripper_state = static_cast<GripperFeedback>(last_tlm_gripper_ack_status_);
        }
      });
  }

  if (out.request_clear_watchdog && clear_wd_client_ && clear_wd_client_->service_is_ready() &&
    (last_clear_wd_req_s_ < 0.0 || (t_now - last_clear_wd_req_s_) >= 0.50))
  {
    clear_wd_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    last_clear_wd_req_s_ = t_now;
  }

  const bool vision_request_due = out.desired_vision_task != last_requested_vision_task_ ||
    (input_.active_vision_task != out.desired_vision_task &&
    (last_vision_req_s_ < 0.0 || (t_now - last_vision_req_s_) >= 0.30));
  if (vision_request_due && vision_client_ && vision_client_->service_is_ready()) {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = (out.desired_vision_task == "field");
    vision_client_->async_send_request(req);
    last_requested_vision_task_ = out.desired_vision_task;
    last_vision_req_s_ = t_now;
  }

  const bool mode_request_due = out.desired_drive_mode != last_drive_mode_ ||
    (chassis_drive_mode_ != out.desired_drive_mode &&
    (last_drive_mode_req_s_ < 0.0 || (t_now - last_drive_mode_req_s_) >= 0.30));
  if (!input_.operator_override && mode_request_due && mode_client_ && mode_client_->service_is_ready()) {
    const auto requested = out.desired_drive_mode;
    auto req = std::make_shared<omni_interfaces::srv::SetDriveMode::Request>();
    req->mode = requested;
    last_drive_mode_ = requested;
    last_drive_mode_req_s_ = t_now;
    mode_client_->async_send_request(
      req, [this, requested](rclcpp::Client<omni_interfaces::srv::SetDriveMode>::SharedFuture fut) {
        const auto res = fut.get();
        if ((!res || !res->accepted) && last_drive_mode_ == requested) {
          last_drive_mode_ = 255U;
        }
      });
  }

  const auto cur_state = static_cast<std::uint8_t>(fsm_.state());
  const auto cur_delivered = fsm_.deliveredTotalCount();
  const bool cur_holding = fsm_.holdingCargo();
  const bool status_changed =
    cur_state != last_pub_state_ ||
    out.detail != last_pub_detail_ ||
    cur_delivered != last_pub_delivered_ ||
    cur_holding != last_pub_holding_ ||
    input_.active_vision_task != last_pub_vision_task_;
  if (status_changed || last_status_pub_s_ < 0.0 || (t_now - last_status_pub_s_) >= 0.05) {
    publishStatus(out.detail);
    last_status_pub_s_ = t_now;
    last_pub_state_ = cur_state;
    last_pub_detail_ = out.detail;
    last_pub_delivered_ = cur_delivered;
    last_pub_holding_ = cur_holding;
    last_pub_vision_task_ = input_.active_vision_task;
  }
}

void MissionNode::publishZeroTwist()
{
  if (autonomy_pub_ && autonomy_pub_->is_activated()) {
    autonomy_pub_->publish(geometry_msgs::msg::Twist());
  }
}

void MissionNode::stopResidualMotion()
{
  feedback_.reset();
  publishZeroTwist();
  was_moving_ = false;
}

void MissionNode::publishStatus(const std::string & detail)
{
  if (!status_pub_ || !status_pub_->is_activated()) {
    return;
  }
  omni_interfaces::msg::MissionStatus msg;
  msg.header.stamp = now();
  msg.state = static_cast<std::uint8_t>(fsm_.state());
  msg.state_name = fsm_.stateName();
  msg.trip_phase = static_cast<std::uint8_t>(fsm_.tripPhase());
  msg.drop_side = static_cast<std::uint8_t>(fsm_.dropSide());
  msg.locked_cargo_class = fsm_.lockedCargo();
  msg.delivered_supply_count = fsm_.deliveredSupplyCount();
  msg.delivered_total_count = fsm_.deliveredTotalCount();
  msg.active_vision_task = input_.active_vision_task;
  msg.holding_cargo = fsm_.holdingCargo();
  msg.detail = detail;
  msg.departure_zone = departure_zone_;
  msg.left_half_visits = fsm_.leftHalfVisits();
  msg.right_half_visits = fsm_.rightHalfVisits();
  msg.arena_x_m = fsm_.arenaPose().x_m;
  msg.arena_y_m = fsm_.arenaPose().y_m;
  msg.arena_yaw_rad = fsm_.arenaPose().yaw_rad;
  status_pub_->publish(msg);
}

}  // namespace omni_control

RCLCPP_COMPONENTS_REGISTER_NODE(omni_control::MissionNode)
