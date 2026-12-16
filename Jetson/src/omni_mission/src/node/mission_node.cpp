#include "omni_mission/node/mission_node.hpp"

#include <chrono>
#include <cmath>
#include <rclcpp_components/register_node_macro.hpp>
#include "omni_mission/field/field_geometry.hpp"

namespace omni_mission
{

MissionNode::MissionNode(const rclcpp::NodeOptions & options)
: Node("mission_node", options)
{
  MissionConfig cfg;
  cfg.auto_start = declare_parameter<bool>("auto_start", true);
  cfg.max_supply_count = static_cast<std::uint32_t>(declare_parameter<int>("max_supply_count", 2));
  cfg.max_total_deliveries = static_cast<std::uint32_t>(declare_parameter<int>("max_total_deliveries", 4));
  cfg.max_targets_per_trip = static_cast<std::uint32_t>(
    declare_parameter<int>("max_targets_per_trip", 3));
  cfg.first_trip_single_green = declare_parameter<bool>("first_trip_single_green", true);
  cfg.operator_clear_required = declare_parameter<bool>("operator_clear_required", true);
  cfg.gripper_wait_timeout_s = declare_parameter<double>("gripper_wait_timeout_s", 0.0);
  cfg.match_duration_s = declare_parameter<double>("match_duration_s", 0.0);
  cfg.arena_half_extent_m = declare_parameter<double>("arena_half_extent_m", 1.35);
  cfg.avoid_opponent_safe_zone = declare_parameter<bool>("avoid_opponent_safe_zone", true);
  cfg.cargo_ids.green = std::to_string(declare_parameter<int>("green_class_id", 0));
  cfg.cargo_ids.blue = std::to_string(declare_parameter<int>("blue_class_id", 1));
  cfg.cargo_ids.black = std::to_string(declare_parameter<int>("black_class_id", 2));
  cfg.cargo_ids.orange = std::to_string(declare_parameter<int>("orange_class_id", 3));
  cfg.start_pose.x_m = declare_parameter<double>("start_x_m", cfg.start_pose.x_m);
  cfg.start_pose.y_m = declare_parameter<double>("start_y_m", cfg.start_pose.y_m);
  cfg.start_pose.yaw_rad = declare_parameter<double>("start_yaw_rad", cfg.start_pose.yaw_rad);
  cfg.start_pose.valid = true;
  cfg.initial_speed_mps = declare_parameter<double>("initial_speed_mps", cfg.initial_speed_mps);
  cfg.initial_duration_s = declare_parameter<double>("initial_duration_s", cfg.initial_duration_s);
  cfg.pile_x_m = declare_parameter<double>("pile_x_m", 0.0);
  cfg.pile_y_m = declare_parameter<double>("pile_y_m", 0.0);
  cfg.center_search_standoff_m = declare_parameter<double>("center_search_standoff_m", 0.20);
  cfg.safe_zone_pose.x_m = declare_parameter<double>("safe_zone_x_m", cfg.safe_zone_pose.x_m);
  cfg.safe_zone_pose.y_m = declare_parameter<double>("safe_zone_y_m", cfg.safe_zone_pose.y_m);
  cfg.safe_zone_pose.yaw_rad = declare_parameter<double>("safe_zone_yaw_rad", cfg.safe_zone_pose.yaw_rad);
  cfg.safe_zone_pose.valid = true;
  cfg.left_half_lateral_offset_m = declare_parameter<double>("left_half_lateral_offset_m", 0.155);
  cfg.right_half_lateral_offset_m = declare_parameter<double>("right_half_lateral_offset_m", -0.155);
  cfg.scatter_enabled = declare_parameter<bool>("scatter_enabled", true);
  cfg.scatter_spin_angle_rad = declare_parameter<double>("scatter_spin_angle_rad", cfg.scatter_spin_angle_rad);
  cfg.scatter_spin_wz_rad_s = declare_parameter<double>("scatter_spin_wz_rad_s", cfg.scatter_spin_wz_rad_s);
  cfg.scatter_spin_vx_mps = declare_parameter<double>("scatter_spin_vx_mps", 0.0);
  cfg.scatter_timeout_s = declare_parameter<double>("scatter_timeout_s", 5.0);
  gripper_open_deg_ = declare_parameter<double>("gripper_open_deg", 0.0);
  gripper_close_deg_ = declare_parameter<double>("gripper_close_deg", -50.0);
  gripper_timeout_ms_ = static_cast<std::uint16_t>(declare_parameter<int>("gripper_cmd_timeout_ms", 1500));
  cfg.keep_closed_while_moving = declare_parameter<bool>("keep_closed_while_moving", true);
  cfg.grasp_advance_speed_mps = declare_parameter<double>("grasp_advance_speed_mps", 0.18);
  cfg.grasp_advance_duration_s = declare_parameter<double>("grasp_advance_duration_s", 0.12);
  cfg.roi_enabled = declare_parameter<bool>("roi_enabled", true);
  cfg.roi_x = declare_parameter<double>("roi_x", 0.35);
  cfg.roi_y = declare_parameter<double>("roi_y", 0.66);
  cfg.roi_w = declare_parameter<double>("roi_w", 0.30);
  cfg.roi_h = declare_parameter<double>("roi_h", 0.32);
  cfg.camera.fx_px = declare_parameter<double>("camera_fx_px", cfg.camera.fx_px);
  cfg.camera.fy_px = declare_parameter<double>("camera_fy_px", cfg.camera.fy_px);
  cfg.camera.cx_px = declare_parameter<double>("camera_cx_px", cfg.camera.cx_px);
  cfg.camera.cy_px = declare_parameter<double>("camera_cy_px", cfg.camera.cy_px);
  cfg.camera.x_m = declare_parameter<double>("camera_x_m", cfg.camera.x_m);
  cfg.camera.y_m = declare_parameter<double>("camera_y_m", cfg.camera.y_m);
  cfg.camera.z_m = declare_parameter<double>("camera_z_m", cfg.camera.z_m);
  cfg.camera.pitch_rad = declare_parameter<double>("camera_pitch_rad", cfg.camera.pitch_rad);
  cfg.camera.plane_z_m = declare_parameter<double>(
    "cargo_center_height_m", cfg.camera.plane_z_m);
  cfg.gripper_region.x_min_m = declare_parameter<double>(
    "gripper_roi_x_min_m", cfg.gripper_region.x_min_m);
  cfg.gripper_region.x_max_m = declare_parameter<double>(
    "gripper_roi_x_max_m", cfg.gripper_region.x_max_m);
  cfg.gripper_region.half_width_m = declare_parameter<double>(
    "gripper_roi_half_width_m", cfg.gripper_region.half_width_m);
  cfg.blue_avoid_enabled = declare_parameter<bool>(
    "blue_avoid_enabled", cfg.blue_avoid_enabled);
  cfg.blue_avoid_clearance_m = declare_parameter<double>(
    "blue_avoid_clearance_m", cfg.blue_avoid_clearance_m);
  cfg.blue_avoid_lookahead_m = declare_parameter<double>(
    "blue_avoid_lookahead_m", cfg.blue_avoid_lookahead_m);
  cfg.blue_avoid_min_confidence = declare_parameter<double>(
    "blue_avoid_min_confidence", cfg.blue_avoid_min_confidence);
  cfg.roi_min_confidence = declare_parameter<double>("roi_min_confidence", 0.25);
  cfg.roi_confirm_frames = static_cast<std::uint32_t>(declare_parameter<int>("roi_confirm_frames", 3));
  cfg.roi_min_pass_frames = static_cast<std::uint32_t>(declare_parameter<int>("roi_min_pass_frames", 2));
  cfg.roi_timeout_s = declare_parameter<double>("roi_timeout_s", 0.65);
  cfg.roi_fail_retreat_speed_mps = declare_parameter<double>("roi_fail_retreat_speed_mps", 0.22);
  cfg.roi_fail_retreat_duration_s = declare_parameter<double>("roi_fail_retreat_duration_s", 0.70);
  cfg.roi_fail_turn_away_rad = declare_parameter<double>("roi_fail_turn_away_rad", cfg.roi_fail_turn_away_rad);
  cfg.whole_target_x = declare_parameter<double>("whole_target_x", 0.5077);
  cfg.whole_target_y = declare_parameter<double>("whole_target_y", 0.3250);
  cfg.left_half_target_x = declare_parameter<double>("left_half_target_x", 0.50);
  cfg.left_half_target_y = declare_parameter<double>("left_half_target_y", 0.34);
  cfg.right_half_target_x = declare_parameter<double>("right_half_target_x", 0.50);
  cfg.right_half_target_y = declare_parameter<double>("right_half_target_y", 0.34);
  cfg.zone_align_tol_x = declare_parameter<double>("zone_align_tol_x", 0.020);
  cfg.zone_align_tol_y = declare_parameter<double>("zone_align_tol_y", cfg.zone_align_tol_y);
  cfg.zone_align_confirm_frames = static_cast<std::uint32_t>(
    declare_parameter<int>("zone_align_confirm_frames", 2));
  cfg.zone_align_timeout_s = declare_parameter<double>("zone_align_timeout_s", 4.0);
  cfg.blind_push_speed_mps = declare_parameter<double>("blind_push_speed_mps", 0.25);
  cfg.blind_push_duration_s = declare_parameter<double>("blind_push_duration_s", cfg.blind_push_duration_s);
  cfg.retreat_speed_mps = declare_parameter<double>("retreat_speed_mps", 0.25);
  cfg.retreat_duration_s = declare_parameter<double>("retreat_duration_s", 1.15);
  cfg.realign_update_yaw = declare_parameter<bool>("realign_update_yaw", false);
  cfg.nav_kp_xy = declare_parameter<double>("nav_kp_xy", 1.40);
  cfg.nav_max_speed_mps = declare_parameter<double>("nav_max_speed_mps", 0.50);
  cfg.nav_kp_yaw = declare_parameter<double>("nav_kp_yaw", 2.20);
  cfg.nav_max_wz_rad_s = declare_parameter<double>("nav_max_wz_rad_s", 2.00);
  cfg.nav_pos_tol_m = declare_parameter<double>("nav_pos_tol_m", 0.05);
  cfg.nav_yaw_tol_rad = declare_parameter<double>("nav_yaw_tol_rad", cfg.nav_yaw_tol_rad);
  cfg.cargo_target_x = declare_parameter<double>("cargo_target_x", 0.50);
  cfg.cargo_target_y = declare_parameter<double>("cargo_target_y", 0.80);
  cfg.cargo_align_tol_x = declare_parameter<double>("cargo_align_tol_x", 0.025);
  cfg.cargo_align_tol_y = declare_parameter<double>("cargo_align_tol_y", 0.025);
  cfg.cargo_align_confirm_frames = static_cast<std::uint32_t>(
    declare_parameter<int>("cargo_align_confirm_frames", 2));
  cfg.servo_kp_zone = declare_parameter<double>("servo_kp_zone", 0.55);
  cfg.servo_max_zone_mps = declare_parameter<double>("servo_max_zone_mps", 0.30);
  cfg.servo_kp_cargo_x = declare_parameter<double>("servo_kp_cargo_x", 0.65);
  cfg.servo_kp_cargo_y = declare_parameter<double>("servo_kp_cargo_y", 0.60);
  cfg.servo_max_cargo_mps = declare_parameter<double>("servo_max_cargo_mps", 0.35);
  cfg.safe_search_half_angle_rad = declare_parameter<double>(
    "safe_search_half_angle_rad", cfg.safe_search_half_angle_rad);
  cfg.safe_search_wz_rad_s = declare_parameter<double>(
    "safe_search_wz_rad_s", cfg.safe_search_wz_rad_s);
  cfg.scan_wz_rad_s = declare_parameter<double>("scan_wz_rad_s", 0.45);
  cfg.scan_half_sector_rad = declare_parameter<double>("scan_half_sector_rad", cfg.scan_half_sector_rad);
  cfg.cargo_lateral_gate_norm = declare_parameter<double>("cargo_lateral_gate_norm", 0.10);
  cfg.cargo_servo_timeout_s = declare_parameter<double>("cargo_servo_timeout_s", 6.0);
  cfg.search_patrol_period_s = declare_parameter<double>("search_patrol_period_s", 8.0);
  cfg.roi_fail_strafe_speed_mps = declare_parameter<double>("roi_fail_strafe_speed_mps", 0.18);
  departure_zone_ = declare_parameter<std::string>("active_departure_zone", "left_red");
  image_width_ = declare_parameter<int>("image_width", 1920);
  image_height_ = declare_parameter<int>("image_height", 1080);
  cfg.camera.image_width_px = static_cast<double>(image_width_);
  cfg.camera.image_height_px = static_cast<double>(image_height_);
  camera_ = cfg.camera;
  fsm_ = OmniMissionStateMachine(cfg);

  const auto task_topic = declare_parameter<std::string>("vision_task_topic", "/detect_node/active_task");
  const auto field_topic = declare_parameter<std::string>("field_topic", "/detect_node/field/results");
  const auto target_topic = declare_parameter<std::string>("target_topic", "/select_node/target");
  const auto vision_srv = declare_parameter<std::string>("vision_service", "/detect_node/set_field");
  const auto detections_topic = declare_parameter<std::string>(
    "detections_topic", "/detect_node/seg/detections");

  servo_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel/servo", 10);
  nav_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel/nav", 10);
  status_pub_ = create_publisher<omni_interfaces::msg::MissionStatus>(
    "/mission/status", rclcpp::QoS(10).reliable().transient_local());

  vision_client_ = create_client<std_srvs::srv::SetBool>(vision_srv);
  mode_client_ = create_client<omni_interfaces::srv::SetDriveMode>("/chassis/set_drive_mode");
  gripper_client_ = create_client<omni_interfaces::srv::GripperCommand>("/chassis/gripper_command");
  clear_wd_client_ = create_client<std_srvs::srv::Trigger>("/chassis/clear_watchdog");

  telemetry_sub_ = create_subscription<omni_interfaces::msg::ChassisTelemetry>(
    "/chassis/telemetry", 20,
    [this](const omni_interfaces::msg::ChassisTelemetry::SharedPtr msg) {
      last_telemetry_rx_s_ = now().seconds();
      input_.link_online = msg->link_online;
      input_.imu_ready = msg->imu_ready;
      input_.watchdog_latched = msg->watchdog_latched;
      input_.motor_fault = msg->motor_fault;
      input_.robot_pose = {msg->odom_x_m, msg->odom_y_m, msg->yaw_rad, msg->link_online};
      input_.raw_robot_pose = input_.robot_pose;
      // 只采纳当前在途请求的回执，避免上一动作的 Reached 提前结束这一次夹爪。
      if (active_gripper_req_id_ != 0U && msg->last_gripper_req_id == active_gripper_req_id_) {
        input_.gripper_ack_seq = inflight_gripper_seq_;
        input_.gripper_state = static_cast<GripperFeedback>(msg->last_gripper_ack_status);
      }
    });

  task_sub_ = create_subscription<omni_interfaces::msg::VisionTaskState>(
    task_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const omni_interfaces::msg::VisionTaskState::SharedPtr msg) {
      if (input_.active_vision_task != msg->task) {
        input_.whole_valid = false;
        input_.left_valid = false;
        input_.right_valid = false;
        input_.target_valid = false;
        input_.raw_detections_fresh = false;
        input_.raw_detections.clear();
      }
      input_.active_vision_task = msg->task;
    });

  field_sub_ = create_subscription<omni_interfaces::msg::FieldObservation>(
    field_topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](const omni_interfaces::msg::FieldObservation::SharedPtr msg) {
      last_field_rx_s_ = now().seconds();
      ++input_.field_seq;
      if (!field_geometry::validObservation(*msg)) {
        input_.whole_valid = false;
        input_.left_valid = false;
        input_.right_valid = false;
        return;
      }
      auto clean = *msg;
      field_geometry::sanitizeCenters(clean);
      // 远边从左上到右上。优先用相机投影还原到地面 z=0 后求偏角，投影不可用时才退回像素斜率。
      const auto & edge = !clean.corners.empty() ? clean.corners :
        (!clean.left_region.empty() ? clean.left_region : clean.right_region);
      input_.field_yaw_error_rad = field_geometry::farEdgeYawErrorRad(camera_, edge[0], edge[1]);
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
    target_topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
      last_target_rx_s_ = now().seconds();
      ++input_.target_seq;
      if (msg->detections.size() != 1U) {
        input_.target_valid = false;
        return;
      }
      const auto & d = msg->detections.front();
      input_.target_valid = true;
      input_.target_track_id = d.id;
      input_.target_norm_x = d.bbox.center.position.x / static_cast<double>(image_width_);
      input_.target_norm_y = d.bbox.center.position.y / static_cast<double>(image_height_);
      input_.target_class_id =
        d.results.empty() ? std::string() : d.results.front().hypothesis.class_id;
    });

  // 闭爪后的新鲜分割帧。框按图像宽高归一化，供 ROI 确认计票。
  detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    detections_topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
      last_detections_rx_s_ = now().seconds();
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
        NormDetection item;
        item.cx = detection.bbox.center.position.x / width;
        item.cy = detection.bbox.center.position.y / height;
        item.w = detection.bbox.size_x / width;
        item.h = detection.bbox.size_y / height;
        if (!detection.results.empty()) {
          item.class_id = detection.results.front().hypothesis.class_id;
          item.score = detection.results.front().hypothesis.score;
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
      if (req->command < omni_interfaces::srv::MissionControl::Request::CMD_START ||
        req->command > omni_interfaces::srv::MissionControl::Request::CMD_CLEAR_FAULT)
      {
        res->accepted = false;
        res->state = static_cast<std::uint8_t>(fsm_.state());
        res->message = "invalid command";
        return;
      }
      res->accepted = fsm_.handleControl(
        static_cast<MissionControlCmd>(req->command), now().seconds());
      res->state = static_cast<std::uint8_t>(fsm_.state());
      res->message = fsm_.stateName();
      if (req->command == omni_interfaces::srv::MissionControl::Request::CMD_START && res->accepted) {
        // 控制台可能刚切过 DISABLE / TELEOP_ONLY。下一拍强制再发 AUTO。
        last_drive_mode_ = 255U;
      }
      if (req->command == omni_interfaces::srv::MissionControl::Request::CMD_RESET) {
        active_gripper_req_id_ = 0U;
        inflight_gripper_seq_ = 0U;
        dispatched_gripper_seq_ = 0U;
        input_.gripper_ack_seq = 0U;
        input_.gripper_state = GripperFeedback::Idle;
      }
      if (req->command == omni_interfaces::srv::MissionControl::Request::CMD_PAUSE ||
        req->command == omni_interfaces::srv::MissionControl::Request::CMD_RESET)
      {
        stopResidualMotion();
      }
      publishStatus("control_cmd");
    });

  step_timer_ = create_wall_timer(
    std::chrono::milliseconds(50),
    [this]() { onStepTimer(); });
}

void MissionNode::onStepTimer()
{
  const double t_now = now().seconds();
  input_.now_s = t_now;
  if (t_now - last_telemetry_rx_s_ >= 0.25) {
    input_.link_online = false;
    input_.robot_pose.valid = false;
    input_.raw_robot_pose.valid = false;
  }
  if (t_now - last_target_rx_s_ > 0.30) {
    input_.target_valid = false;
  }
  if (t_now - last_field_rx_s_ > 0.30) {
    input_.whole_valid = false;
    input_.left_valid = false;
    input_.right_valid = false;
  }
  if (t_now - last_detections_rx_s_ > 0.30) {
    input_.raw_detections_fresh = false;
  }

  const auto out = fsm_.step(input_);

  const bool servo_moving = out.publish_servo_twist &&
    (out.twist.vx != 0.0 || out.twist.vy != 0.0 || out.twist.wz != 0.0);
  const bool nav_moving = out.publish_nav_twist &&
    (out.twist.vx != 0.0 || out.twist.vy != 0.0 || out.twist.wz != 0.0);
  if (out.publish_servo_twist || out.publish_nav_twist) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = out.twist.vx;
    twist.linear.y = out.twist.vy;
    twist.angular.z = out.twist.wz;
    if (out.publish_servo_twist) {
      servo_pub_->publish(twist);
    }
    if (out.publish_nav_twist) {
      nav_pub_->publish(twist);
    }
  }
  if (servo_moving) {
    was_moving_servo_ = true;
  } else if (was_moving_servo_) {
    publishZeroTwist(servo_pub_);
    was_moving_servo_ = false;
  }
  if (nav_moving) {
    was_moving_nav_ = true;
  } else if (was_moving_nav_) {
    publishZeroTwist(nav_pub_);
    was_moving_nav_ = false;
  }

  // 服务没就绪时不记下序号，下一拍 50 ms 会再试。
  if (out.gripper_cmd_seq != 0U && out.gripper_cmd_seq != dispatched_gripper_seq_ &&
    gripper_client_->service_is_ready())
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
        // 复位或更新的命令已经换了序号，丢弃过期 future。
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
      });
  }

  if (out.request_clear_watchdog && clear_wd_client_->service_is_ready()) {
    clear_wd_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  }

  const bool vision_request_due = out.desired_vision_task != last_requested_vision_task_ ||
    (input_.active_vision_task != out.desired_vision_task && (t_now - last_vision_req_s_) >= 0.30);
  if (vision_request_due && vision_client_->service_is_ready()) {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = (out.desired_vision_task == "field");
    vision_client_->async_send_request(req);
    last_requested_vision_task_ = out.desired_vision_task;
    last_vision_req_s_ = t_now;
  }

  if (out.desired_drive_mode != last_drive_mode_ && mode_client_->service_is_ready()) {
    auto req = std::make_shared<omni_interfaces::srv::SetDriveMode::Request>();
    req->mode = out.desired_drive_mode;
    mode_client_->async_send_request(req);
    last_drive_mode_ = out.desired_drive_mode;
  }

  publishStatus(out.detail);
}

void MissionNode::publishZeroTwist(
  const rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr & publisher)
{
  publisher->publish(geometry_msgs::msg::Twist());
}

void MissionNode::stopResidualMotion()
{
  publishZeroTwist(servo_pub_);
  publishZeroTwist(nav_pub_);
  was_moving_servo_ = false;
  was_moving_nav_ = false;
}

void MissionNode::publishStatus(const std::string & detail)
{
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

}  // namespace omni_mission

RCLCPP_COMPONENTS_REGISTER_NODE(omni_mission::MissionNode)
