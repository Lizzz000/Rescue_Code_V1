#include "omni_control/driver/chassis_node.hpp"

#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <omni_interfaces/common/ros/ros.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "omni_control/driver/transport/posix_serial_port.hpp"

namespace omni_control
{

using omni_control_driver::ChassisSession;
using omni_control_driver::CommandSource;
using omni_control_driver::DriveMode;
using omni_control_driver::GripperAck;
using omni_control_driver::GripperAction;
using omni_control_driver::PosixSerialPort;
using omni_control_driver::SessionConfig;
using omni_control_driver::Stm32Telemetry;

// 底盘节点实现：读取并校验必填参数，以 100 Hz 驱动串口会话并发布遥测。
ChassisNode::ChassisNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("chassis_node", options)
{
}

ChassisNode::~ChassisNode()
{
  releaseResources();
}

ChassisNode::CallbackReturn ChassisNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    SessionConfig cfg;
    cfg.device = rescue::declareRequired<std::string>(*this, "serial_device");
    const int baudrate = rescue::declareRequired<int>(*this, "baudrate");
    if (baudrate <= 0) {
      throw rescue::ConfigurationError("baudrate must be positive");
    }
    cfg.baudrate = static_cast<std::uint32_t>(baudrate);
    publish_odom_tf_ = rescue::declareRequired<bool>(*this, "publish_odom_tf");
    chassis_radius_ = rescue::declareRequired<double>(*this, "chassis_radius_m");
    wheel_radius_ = rescue::declareRequired<double>(*this, "wheel_radius_m");
    cfg.arbiter_limits.max_linear_mps = rescue::declareRequired<double>(*this, "max_linear_mps");
    cfg.arbiter_limits.max_wz_rad_s = rescue::declareRequired<double>(*this, "max_wz_rad_s");
    cfg.arbiter_limits.min_linear_mps = rescue::declareRequired<double>(*this, "min_linear_mps");
    cfg.arbiter_limits.min_wz_rad_s = rescue::declareRequired<double>(*this, "min_wz_rad_s");
    cfg.arbiter_limits.max_acc_vx_mps2 = rescue::declareRequired<double>(*this, "max_acc_vx_mps2");
    cfg.arbiter_limits.max_acc_vy_mps2 = rescue::declareRequired<double>(*this, "max_acc_vy_mps2");
    cfg.arbiter_limits.max_acc_wz_rad_s2 =
      rescue::declareRequired<double>(*this, "max_acc_wz_rad_s2");
    cfg.arbiter_limits.max_jerk_linear_mps3 =
      rescue::declareRequired<double>(*this, "max_jerk_linear_mps3");
    cfg.arbiter_limits.max_jerk_wz_rad_s3 =
      rescue::declareRequired<double>(*this, "max_jerk_wz_rad_s3");
    const int teleop_timeout_ms = rescue::declareRequired<int>(*this, "teleop_timeout_ms");
    const int cmd_timeout_ms = rescue::declareRequired<int>(*this, "cmd_timeout_ms");
    cfg.arbiter_limits.teleop_timeout = std::chrono::milliseconds(teleop_timeout_ms);
    cfg.arbiter_limits.cmd_timeout = std::chrono::milliseconds(cmd_timeout_ms);
    loop_hz_ = rescue::declareRequired<double>(*this, "loop_hz");

    // 校验几何、限速、防静摩擦、加加速度与超时参数范围
    if (!std::isfinite(chassis_radius_) || chassis_radius_ <= 0.0 ||
      !std::isfinite(wheel_radius_) || wheel_radius_ <= 0.0 ||
      !std::isfinite(loop_hz_) || loop_hz_ <= 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_linear_mps) || cfg.arbiter_limits.max_linear_mps < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_wz_rad_s) || cfg.arbiter_limits.max_wz_rad_s < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.min_linear_mps) || cfg.arbiter_limits.min_linear_mps < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.min_wz_rad_s) || cfg.arbiter_limits.min_wz_rad_s < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_acc_vx_mps2) || cfg.arbiter_limits.max_acc_vx_mps2 < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_acc_vy_mps2) || cfg.arbiter_limits.max_acc_vy_mps2 < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_acc_wz_rad_s2) || cfg.arbiter_limits.max_acc_wz_rad_s2 < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_jerk_linear_mps3) || cfg.arbiter_limits.max_jerk_linear_mps3 < 0.0 ||
      !std::isfinite(cfg.arbiter_limits.max_jerk_wz_rad_s3) || cfg.arbiter_limits.max_jerk_wz_rad_s3 < 0.0 ||
      teleop_timeout_ms <= 0 || cmd_timeout_ms <= 0)
    {
      throw rescue::ConfigurationError("chassis numeric parameters must be finite and in range");
    }

    session_ = std::make_unique<ChassisSession>(std::make_unique<PosixSerialPort>(), cfg);

    session_->setDriveMode(operator_mode_);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/chassis", 50);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    telemetry_pub_ = create_publisher<omni_interfaces::msg::ChassisTelemetry>(
      "/chassis/telemetry", 20);
    if (publish_odom_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    auto bind_twist = [this](const std::string & topic, CommandSource src) {
      return create_subscription<geometry_msgs::msg::Twist>(
        topic, rclcpp::QoS(src == CommandSource::Autonomy ? 1 : 10),
        [this, src](const geometry_msgs::msg::Twist::SharedPtr msg) {
          if (session_ && loop_timer_) {
            session_->updateTwist(
              src, {msg->linear.x, msg->linear.y, msg->angular.z}, ChassisSession::Clock::now());
          }
        });
    };
    teleop_sub_ = bind_twist("/cmd_vel/teleop", CommandSource::Teleop);
    autonomy_sub_ = bind_twist("/cmd_vel/autonomy", CommandSource::Autonomy);

    using ModeService = omni_interfaces::srv::SetDriveMode;
    const auto bind_mode = [this](const char * name, bool manual) {
        return create_service<ModeService>(name,
          [this, manual](const ModeService::Request::SharedPtr req, ModeService::Response::SharedPtr res) {
            if (!session_ || !loop_timer_) {
              res->accepted = false;
              res->message = "chassis inactive";
              return;
            }
            if (req->mode > static_cast<std::uint8_t>(DriveMode::Estop)) {
              res->accepted = false;
              res->message = "invalid drive mode";
            } else {
              const auto mode = static_cast<DriveMode>(req->mode);
              res->accepted = manual ? session_->setDriveMode(mode) : session_->requestMissionMode(mode);
              res->message = res->accepted ? "ok" : "operator override or estop latched";
            }
            res->active_mode = static_cast<std::uint8_t>(session_->driveMode());
            if (manual && res->accepted) {publishSnapshot();}
          });
      };
    mode_srv_ = bind_mode("/chassis/set_drive_mode", true);
    mission_mode_srv_ = bind_mode("/chassis/request_mission_mode", false);
    clear_estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "/chassis/clear_estop",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        res->success = session_ && loop_timer_ && session_->clearEstop();
        if (res->success) {publishSnapshot();}
        res->message = res->success ? "estop cleared, drive disabled" : "inactive or not in estop";
      });

    gripper_srv_ = create_service<omni_interfaces::srv::GripperCommand>(
      "/chassis/gripper_command",
      [this](
        const omni_interfaces::srv::GripperCommand::Request::SharedPtr req,
        omni_interfaces::srv::GripperCommand::Response::SharedPtr res) {
        if (!session_ || !loop_timer_) {
          res->accepted = false;
          res->req_id = 0U;
          res->message = "chassis inactive";
          return;
        }
        if (req->action > static_cast<std::uint8_t>(GripperAction::Reset)) {
          res->accepted = false;
          res->req_id = 0U;
          res->message = "invalid gripper action";
          return;
        }
        const std::uint32_t req_id = session_->requestGripper(
          static_cast<GripperAction>(req->action),
          static_cast<double>(req->target_deg),
          req->timeout_ms,
          ChassisSession::Clock::now());
        res->accepted = (req_id != 0U);
        res->req_id = req_id;
        res->message = res->accepted ? "queued" : "link offline, estop latched or invalid target_deg";
      });

    clear_wd_srv_ = create_service<std_srvs::srv::Trigger>(
      "/chassis/clear_watchdog",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
        if (!session_ || !loop_timer_) {
          res->success = false;
          res->message = "chassis inactive";
          return;
        }
        if (session_->driveMode() == DriveMode::Estop) {
          res->success = false;
          res->message = "estop latched";
          return;
        }
        session_->requestClearWatchdog();
        res->success = true;
        res->message = "watchdog unlock burst queued";
      });

    RCLCPP_INFO(
      get_logger(), "chassis_node configured: device=%s baudrate=%u",
      cfg.device.c_str(), cfg.baudrate);
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "chassis_node configure failed: %s", error.what());
    releaseResources();
    return CallbackReturn::FAILURE;
  }
}

ChassisNode::CallbackReturn ChassisNode::on_activate(const rclcpp_lifecycle::State & state)
{
  auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
  if (ret != CallbackReturn::SUCCESS) {
    return ret;
  }
  const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / (loop_hz_ > 1.0 ? loop_hz_ : 100.0)));
  loop_timer_ = create_wall_timer(period_ns, [this]() { onControlTick(); });
  RCLCPP_INFO(get_logger(), "chassis_node activated");
  return CallbackReturn::SUCCESS;
}

ChassisNode::CallbackReturn ChassisNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  loop_timer_.reset();
  if (session_) {
    session_->shutdownSafe();
  }
  wheel_pos_rad_ = {{0.0, 0.0, 0.0}};
  last_wheel_vel_ = {{0.0, 0.0, 0.0}};
  last_stamp_ms_ = 0U;
  has_stamp_ = false;
  tick_count_ = 0U;
  RCLCPP_INFO(get_logger(), "chassis_node deactivated");
  return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
}

ChassisNode::CallbackReturn ChassisNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  releaseResources();
  RCLCPP_INFO(get_logger(), "chassis_node cleaned up");
  return CallbackReturn::SUCCESS;
}

ChassisNode::CallbackReturn ChassisNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  releaseResources();
  return CallbackReturn::SUCCESS;
}

void ChassisNode::releaseResources()
{
  loop_timer_.reset();
  if (session_) {
    operator_mode_ = session_->operatorOverride() ? session_->driveMode() : DriveMode::Auto;
    session_->shutdownSafe();
    session_.reset();
  }
  mode_srv_.reset();
  mission_mode_srv_.reset();
  clear_estop_srv_.reset();
  gripper_srv_.reset();
  clear_wd_srv_.reset();
  teleop_sub_.reset();
  autonomy_sub_.reset();
  tf_broadcaster_.reset();
  odom_pub_.reset();
  imu_pub_.reset();
  joint_pub_.reset();
  telemetry_pub_.reset();
  wheel_pos_rad_ = {{0.0, 0.0, 0.0}};
  last_wheel_vel_ = {{0.0, 0.0, 0.0}};
  last_stamp_ms_ = 0U;
  has_stamp_ = false;
  tick_count_ = 0U;
}

void ChassisNode::onControlTick()
{
  if (!session_) {
    return;
  }
  const bool was_online = session_->linkOnline();
  std::optional<Stm32Telemetry> latest_tick_tlm;
  bool got_gripper_ack = false;
  session_->step(
    ChassisSession::Clock::now(),
    [this, &latest_tick_tlm](const Stm32Telemetry & st) {
      updateWheelOdometry(st);
      latest_tick_tlm = st;
    },
    [&got_gripper_ack](const GripperAck &) {
      got_gripper_ack = true;
    });

  if (latest_tick_tlm.has_value()) {
    publishTelemetry(*latest_tick_tlm);
  } else {
    const bool lost_link = was_online && !session_->linkOnline();
    if (got_gripper_ack || lost_link || (++tick_count_ % 20U) == 0U) {
      publishSnapshot();
    }
  }
}

void ChassisNode::updateWheelOdometry(const Stm32Telemetry & st)
{
  last_wheel_vel_ = ChassisSession::wheelVelocitiesRadS(
    st.vx_mps, st.vy_mps, st.wz_rad_s, chassis_radius_, wheel_radius_);
  if (has_stamp_) {
    const std::int32_t dt_ms = static_cast<std::int32_t>(st.stamp_ms - last_stamp_ms_);
    if (dt_ms > 0 && dt_ms < 200) {
      const double dt_s = static_cast<double>(dt_ms) * 1e-3;
      for (std::size_t i = 0U; i < 3U; ++i) {
        wheel_pos_rad_[i] += last_wheel_vel_[i] * dt_s;
      }
    }
  }
  last_stamp_ms_ = st.stamp_ms;
  has_stamp_ = true;
}

void ChassisNode::publishTelemetry(const Stm32Telemetry & st)
{
  const auto stamp = now();
  const double half_yaw = 0.5 * st.yaw_rad;
  const double qz = std::sin(half_yaw);
  const double qw = std::cos(half_yaw);

  if (odom_pub_ && odom_pub_->is_activated()) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = st.odom_x_m;
    odom.pose.pose.position.y = st.odom_y_m;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    odom.pose.covariance[0] = 1e-3;
    odom.pose.covariance[7] = 1e-3;
    odom.pose.covariance[14] = 1e6;
    odom.pose.covariance[21] = 1e6;
    odom.pose.covariance[28] = 1e6;
    odom.pose.covariance[35] = 2e-3;
    odom.twist.twist.linear.x = st.vx_mps;
    odom.twist.twist.linear.y = st.vy_mps;
    odom.twist.twist.angular.z = st.wz_rad_s;
    odom.twist.covariance[0] = 2e-3;
    odom.twist.covariance[7] = 2e-3;
    odom.twist.covariance[14] = 1e6;
    odom.twist.covariance[21] = 1e6;
    odom.twist.covariance[28] = 1e6;
    odom.twist.covariance[35] = 4e-3;
    odom_pub_->publish(odom);
  }

  if (publish_odom_tf_ && tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "base_footprint";
    tf_msg.transform.translation.x = st.odom_x_m;
    tf_msg.transform.translation.y = st.odom_y_m;
    tf_msg.transform.rotation.z = qz;
    tf_msg.transform.rotation.w = qw;
    tf_broadcaster_->sendTransform(tf_msg);
  }

  if (st.imu_ready && imu_pub_ && imu_pub_->is_activated()) {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "imu_link";
    imu.orientation.z = qz;
    imu.orientation.w = qw;
    imu.orientation_covariance[0] = 1e6;
    imu.orientation_covariance[4] = 1e6;
    imu.orientation_covariance[8] = 2e-3;
    imu.angular_velocity.z = st.gyro_z_rad_s;
    imu.angular_velocity_covariance[0] = 1e6;
    imu.angular_velocity_covariance[4] = 1e6;
    imu.angular_velocity_covariance[8] = 1e-3;
    imu.linear_acceleration_covariance[0] = -1.0;
    imu_pub_->publish(imu);
  }

  if (joint_pub_ && joint_pub_->is_activated()) {
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = {"wheel_rear_joint", "wheel_front_right_joint", "wheel_front_left_joint"};
    js.position = {wheel_pos_rad_[0], wheel_pos_rad_[1], wheel_pos_rad_[2]};
    js.velocity = {last_wheel_vel_[0], last_wheel_vel_[1], last_wheel_vel_[2]};
    joint_pub_->publish(js);
  }

  publishSnapshot();
}

void ChassisNode::publishSnapshot()
{
  if (!session_ || !telemetry_pub_ || !telemetry_pub_->is_activated()) {
    return;
  }
  const auto & st = session_->latestTelemetry();
  const auto stats = session_->stats();
  omni_interfaces::msg::ChassisTelemetry msg;
  msg.header.stamp = now();
  msg.header.frame_id = "base_link";
  msg.stm32_stamp_ms = st.stamp_ms;
  msg.odom_x_m = st.odom_x_m;
  msg.odom_y_m = st.odom_y_m;
  msg.yaw_rad = st.yaw_rad;
  msg.vx_mps = st.vx_mps;
  msg.vy_mps = st.vy_mps;
  msg.wz_rad_s = st.wz_rad_s;
  msg.gyro_z_rad_s = st.gyro_z_rad_s;
  msg.battery_v = static_cast<float>(st.battery_v);
  msg.gripper_pos_deg = static_cast<float>(st.gripper_pos_deg);
  msg.gripper_state = static_cast<std::uint8_t>(st.gripper_state);
  msg.last_gripper_req_id = stats.last_gripper_req_id;
  msg.last_gripper_ack_status = static_cast<std::uint8_t>(stats.last_gripper_ack_status);
  msg.stm32_enabled = st.stm32_enabled;
  msg.watchdog_latched = st.watchdog_latched;
  msg.imu_ready = st.imu_ready;
  msg.motor_fault = st.motor_fault;
  msg.drive_mode = static_cast<std::uint8_t>(stats.drive_mode);
  msg.operator_override = session_->operatorOverride();
  msg.active_source = static_cast<std::uint8_t>(stats.active_source);
  msg.link_online = stats.link_online;
  msg.baudrate = stats.baudrate;
  msg.rx_frames = stats.rx_frames;
  msg.tx_frames = stats.tx_frames;
  msg.crc_errors = stats.crc_errors;
  msg.last_error = stats.last_error;
  telemetry_pub_->publish(msg);
}

}  // namespace omni_control

RCLCPP_COMPONENTS_REGISTER_NODE(omni_control::ChassisNode)
