#include "omni_control/mission/node/mission_node.hpp"

#include <chrono>
#include <omni_interfaces/common/ros/ros.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace omni_control
{

using omni_control_mission::MissionControlCmd;
using omni_control_mission::OmniMissionStateMachine;

// 任务节点实现：汇总底盘/视觉输入，周期步进状态机并调度底层服务。
MissionNode::MissionNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("mission_node", options)
{
}

MissionNode::~MissionNode()
{
  step_timer_.reset();
  stopResidualMotion();
  releaseResources();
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

    loadMissionNodeParams(*this, params_);
    fsm_ = OmniMissionStateMachine(params_.config);
    createInterfaces();
    RCLCPP_INFO(
      get_logger(), "mission_node configured: zone=%s target=%s",
      params_.departure_zone.c_str(), params_.target_topic.c_str());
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
  input_.chassis_disabled = false;
  clearVision(now().nanoseconds());
  last_drive_mode_req_s_ = -1.0;
  last_requested_vision_task_.clear();
  publishStatus("activated");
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
  publishStatus("deactivated");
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
  step_timer_.reset();
  stopResidualMotion();
  if (status_pub_ && status_pub_->is_activated()) {
    publishStatus("shutdown");
  }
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
  feedback_.reset();
  fsm_ = OmniMissionStateMachine{};
  autonomy_pub_.reset();
  status_pub_.reset();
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
  gripper_ = {};
  odom_ = {};
  status_cache_ = {};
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
    input_.chassis_disabled = false;
    input_.raw_robot_pose.valid = false;
  }
  if (!target_window_.fresh(t_now)) {
    input_.target_valid = false;
  }
  if (!field_window_.fresh(t_now)) {
    input_.field_frame_fresh = false;
    input_.whole_valid = false;
    input_.left_valid = false;
    input_.right_valid = false;
  }
  if (!detections_window_.fresh(t_now)) {
    if (input_.raw_detections_fresh) {
      fsm_.resetVisionConfirmation(input_.raw_detections_seq);
    }
    input_.raw_detections_fresh = false;
  }

  input_.odom_reset = odom_.consume();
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

  if (out.gripper_cmd_seq != 0U && out.gripper_cmd_seq != gripper_.dispatched_seq &&
    gripper_client_ && gripper_client_->service_is_ready())
  {
    const auto seq = out.gripper_cmd_seq;
    const bool open = out.request_gripper_open;
    gripper_.dispatch(seq, input_);
    auto req = std::make_shared<omni_interfaces::srv::GripperCommand::Request>();
    req->action = open ?
      omni_interfaces::srv::GripperCommand::Request::ACTION_OPEN :
      omni_interfaces::srv::GripperCommand::Request::ACTION_CLOSE;
    req->target_deg = static_cast<float>(open ? params_.gripper_open_deg : params_.gripper_close_deg);
    req->timeout_ms = params_.gripper_timeout_ms;
    gripper_client_->async_send_request(
      req, [this, seq](rclcpp::Client<omni_interfaces::srv::GripperCommand>::SharedFuture fut) {
        if (seq != gripper_.dispatched_seq) {return;}
        const auto res = fut.get();
        gripper_.acceptResponse(seq, res && res->accepted ? res->req_id : 0U, input_);
      });
  }

  // 重试节奏跟随任务时钟；rclcpp 的待决请求时间戳使用系统时钟。
  constexpr auto watchdog_retry = std::chrono::milliseconds(500);
  if (out.request_clear_watchdog && clear_wd_client_ && clear_wd_client_->service_is_ready() &&
    (last_clear_wd_req_s_ < 0.0 ||
    (t_now - last_clear_wd_req_s_) >= std::chrono::duration<double>(watchdog_retry).count()))
  {
    clear_wd_client_->prune_requests_older_than(std::chrono::system_clock::now() - watchdog_retry);
    clear_wd_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    last_clear_wd_req_s_ = t_now;
  }

  constexpr auto vision_retry = std::chrono::milliseconds(300);
  const bool vision_request_due = out.desired_vision_task != last_requested_vision_task_ ||
    (input_.active_vision_task != out.desired_vision_task &&
    (last_vision_req_s_ < 0.0 ||
    (t_now - last_vision_req_s_) >= std::chrono::duration<double>(vision_retry).count()));
  if (vision_request_due && vision_client_ && vision_client_->service_is_ready()) {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    req->data = (out.desired_vision_task == "field");
    vision_client_->prune_requests_older_than(std::chrono::system_clock::now() - vision_retry);
    vision_client_->async_send_request(req);
    last_requested_vision_task_ = out.desired_vision_task;
    last_vision_req_s_ = t_now;
  }

  // 重复请求失能会取消尚未发出的夹爪命令。启动事务已经由真实的失能回报授权。
  if (out.gripper_cmd_seq != 0U && input_.chassis_disabled && out.desired_drive_mode == 0U) {
    last_drive_mode_ = 0U;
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
    cur_state != status_cache_.last_pub_state ||
    out.detail != status_cache_.last_pub_detail ||
    cur_delivered != status_cache_.last_pub_delivered ||
    cur_holding != status_cache_.last_pub_holding ||
    input_.active_vision_task != status_cache_.last_pub_vision_task;
  if (status_changed || status_cache_.last_status_pub_s < 0.0 || (t_now - status_cache_.last_status_pub_s) >= 0.05) {
    publishStatus(out.detail);
    status_cache_.last_status_pub_s = t_now;
    status_cache_.last_pub_state = cur_state;
    status_cache_.last_pub_detail = out.detail;
    status_cache_.last_pub_delivered = cur_delivered;
    status_cache_.last_pub_holding = cur_holding;
    status_cache_.last_pub_vision_task = input_.active_vision_task;
  }
}

void MissionNode::publishZeroTwist()
{
  if (rclcpp::ok(get_node_base_interface()->get_context()) &&
    autonomy_pub_ && autonomy_pub_->is_activated())
  {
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
  if (!rclcpp::ok(get_node_base_interface()->get_context()) ||
    !status_pub_ || !status_pub_->is_activated())
  {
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
  msg.departure_zone = params_.departure_zone;
  msg.left_half_visits = fsm_.leftHalfVisits();
  msg.right_half_visits = fsm_.rightHalfVisits();
  msg.arena_x_m = fsm_.arenaPose().x_m;
  msg.arena_y_m = fsm_.arenaPose().y_m;
  msg.arena_yaw_rad = fsm_.arenaPose().yaw_rad;
  status_pub_->publish(msg);
}

}  // namespace omni_control

RCLCPP_COMPONENTS_REGISTER_NODE(omni_control::MissionNode)
