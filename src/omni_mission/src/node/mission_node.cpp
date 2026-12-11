#include "omni_mission/node/mission_node.hpp"

#include <chrono>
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
  cfg.cargo_ids.green = std::to_string(declare_parameter<int>("green_class_id", 0));
  cfg.cargo_ids.blue = std::to_string(declare_parameter<int>("blue_class_id", 1));
  cfg.cargo_ids.black = std::to_string(declare_parameter<int>("black_class_id", 2));
  cfg.cargo_ids.orange = std::to_string(declare_parameter<int>("orange_class_id", 3));
  cfg.whole_target_x = declare_parameter<double>("whole_target_x", 0.5077);
  cfg.whole_target_y = declare_parameter<double>("whole_target_y", 0.3250);
  cfg.cargo_target_x = declare_parameter<double>("cargo_target_x", 0.50);
  cfg.cargo_target_y = declare_parameter<double>("cargo_target_y", 0.80);
  image_width_ = declare_parameter<int>("image_width", 1920);
  image_height_ = declare_parameter<int>("image_height", 1080);
  fsm_ = OmniMissionStateMachine(cfg);

  const auto task_topic = declare_parameter<std::string>("vision_task_topic", "/detect_node/active_task");
  const auto field_topic = declare_parameter<std::string>("field_topic", "/detect_node/field/results");
  const auto target_topic = declare_parameter<std::string>("target_topic", "/select_node/target");
  const auto vision_srv = declare_parameter<std::string>("vision_service", "/detect_node/set_field");

  servo_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel/servo", 10);
  nav_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel/nav", 10);
  status_pub_ = create_publisher<omni_interfaces::msg::MissionStatus>(
    "/mission/status", rclcpp::QoS(1).reliable().transient_local());

  vision_client_ = create_client<std_srvs::srv::SetBool>(vision_srv);
  mode_client_ = create_client<omni_interfaces::srv::SetDriveMode>("/chassis/set_drive_mode");
  gripper_client_ = create_client<omni_interfaces::srv::GripperCommand>("/chassis/gripper_command");
  clear_wd_client_ = create_client<std_srvs::srv::Trigger>("/chassis/clear_watchdog");

  telemetry_sub_ = create_subscription<omni_interfaces::msg::ChassisTelemetry>(
    "/chassis/telemetry", 20,
    [this](const omni_interfaces::msg::ChassisTelemetry::SharedPtr msg) {
      input_.link_online = msg->link_online;
      input_.watchdog_latched = msg->watchdog_latched;
      input_.motor_fault = msg->motor_fault;
      input_.robot_pose = {msg->odom_x_m, msg->odom_y_m, msg->yaw_rad, true};
      if (pending_gripper_req_id_ != 0U && msg->last_gripper_req_id == pending_gripper_req_id_) {
        input_.gripper_state = static_cast<GripperFeedback>(msg->last_gripper_ack_status);
      } else {
        input_.gripper_state = static_cast<GripperFeedback>(msg->gripper_state);
      }
    });

  task_sub_ = create_subscription<omni_interfaces::msg::VisionTaskState>(
    task_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const omni_interfaces::msg::VisionTaskState::SharedPtr msg) {
      input_.active_vision_task = msg->task;
    });

  field_sub_ = create_subscription<omni_interfaces::msg::FieldObservation>(
    field_topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](const omni_interfaces::msg::FieldObservation::SharedPtr msg) {
      last_field_rx_s_ = now().seconds();
      if (!field_geometry::validObservation(*msg)) {
        input_.whole_valid = false;
        input_.left_valid = false;
        input_.right_valid = false;
        return;
      }
      auto clean = *msg;
      field_geometry::sanitizeCenters(clean);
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
      if (msg->detections.size() != 1U) {
        input_.target_valid = false;
        return;
      }
      const auto & d = msg->detections.front();
      input_.target_valid = true;
      input_.target_norm_x = d.bbox.center.position.x / static_cast<double>(image_width_);
      input_.target_norm_y = d.bbox.center.position.y / static_cast<double>(image_height_);
      input_.target_class_id =
        d.results.empty() ? std::string() : d.results.front().hypothesis.class_id;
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
      res->accepted = fsm_.handleControl(static_cast<MissionControlCmd>(req->command));
      res->state = static_cast<std::uint8_t>(fsm_.state());
      res->message = fsm_.stateName();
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
  if (t_now - last_target_rx_s_ > 0.30) {
    input_.target_valid = false;
  }
  if (t_now - last_field_rx_s_ > 0.30) {
    input_.whole_valid = false;
    input_.left_valid = false;
    input_.right_valid = false;
  }

  const auto out = fsm_.step(input_);

  if (out.publish_servo_twist || out.publish_nav_twist) {
    geometry_msgs::msg::Twist twist;
    twist.linear.x = out.twist.vx;
    twist.linear.y = out.twist.vy;
    twist.angular.z = out.twist.wz;
    if (out.publish_servo_twist) {
      servo_pub_->publish(twist);
    } else {
      nav_pub_->publish(twist);
    }
  }

  auto dispatch_gripper = [this](std::uint8_t action, float target_deg) {
    if (!gripper_client_->service_is_ready()) {
      return;
    }
    auto req = std::make_shared<omni_interfaces::srv::GripperCommand::Request>();
    req->action = action;
    req->target_deg = target_deg;
    req->timeout_ms = 1500U;
    gripper_client_->async_send_request(
      req, [this](rclcpp::Client<omni_interfaces::srv::GripperCommand>::SharedFuture fut) {
        const auto res = fut.get();
        if (res && res->accepted) {
          pending_gripper_req_id_ = res->req_id;
        }
      });
  };
  if (out.request_gripper_open) {
    dispatch_gripper(omni_interfaces::srv::GripperCommand::Request::ACTION_OPEN, 0.0F);
  } else if (out.request_gripper_close) {
    dispatch_gripper(omni_interfaces::srv::GripperCommand::Request::ACTION_CLOSE, -50.0F);
  }

  if (out.request_clear_watchdog && clear_wd_client_->service_is_ready()) {
    clear_wd_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  }

  if (out.desired_vision_task != last_requested_vision_task_ && vision_client_->service_is_ready()) {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = (out.desired_vision_task == "field");
    vision_client_->async_send_request(req);
    last_requested_vision_task_ = out.desired_vision_task;
  }

  if (out.desired_drive_mode != last_drive_mode_ && mode_client_->service_is_ready()) {
    auto req = std::make_shared<omni_interfaces::srv::SetDriveMode::Request>();
    req->mode = out.desired_drive_mode;
    mode_client_->async_send_request(req);
    last_drive_mode_ = out.desired_drive_mode;
  }

  publishStatus(out.detail);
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
  status_pub_->publish(msg);
}

}  // namespace omni_mission

RCLCPP_COMPONENTS_REGISTER_NODE(omni_mission::MissionNode)
