#include "omni_driver/chassis_driver_node.hpp"

#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "omni_driver/transport/posix_serial_port.hpp"

namespace omni_driver
{

ChassisDriverNode::ChassisDriverNode(const rclcpp::NodeOptions & options)
: Node("chassis_driver_node", options)
{
  SessionConfig cfg;
  cfg.device = declare_parameter<std::string>("serial_device", "/dev/ttyUSB0");
  cfg.baudrate = static_cast<std::uint32_t>(declare_parameter<int>("baudrate", 921600));
  publish_odom_tf_ = declare_parameter<bool>("publish_odom_tf", true);
  chassis_radius_ = declare_parameter<double>("chassis_radius_m", 0.160);
  wheel_radius_ = declare_parameter<double>("wheel_radius_m", 0.038);
  cfg.arbiter_limits.max_linear_mps = declare_parameter<double>("max_linear_mps", 0.80);
  cfg.arbiter_limits.max_wz_rad_s = declare_parameter<double>("max_wz_rad_s", 3.50);
  cfg.arbiter_limits.max_acc_vx_mps2 = declare_parameter<double>("max_acc_vx_mps2", 2.00);
  cfg.arbiter_limits.max_acc_vy_mps2 = declare_parameter<double>("max_acc_vy_mps2", 2.00);
  cfg.arbiter_limits.max_acc_wz_rad_s2 = declare_parameter<double>("max_acc_wz_rad_s2", 6.00);
  cfg.arbiter_limits.teleop_timeout = std::chrono::milliseconds(
    declare_parameter<int>("teleop_timeout_ms", 250));
  cfg.arbiter_limits.cmd_timeout = std::chrono::milliseconds(
    declare_parameter<int>("cmd_timeout_ms", 300));
  const double loop_hz = declare_parameter<double>("loop_hz", 100.0);

  session_ = std::make_unique<ChassisSession>(std::make_unique<PosixSerialPort>(), cfg);

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/chassis", 50);
  joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
  telemetry_pub_ = create_publisher<omni_interfaces::msg::ChassisTelemetry>("/chassis/telemetry", 20);
  if (publish_odom_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  auto bind_twist = [this](const std::string & topic, CommandSource src) {
    return create_subscription<geometry_msgs::msg::Twist>(
      topic, rclcpp::QoS(10),
      [this, src](const geometry_msgs::msg::Twist::SharedPtr msg) {
        session_->updateTwist(
          src, {msg->linear.x, msg->linear.y, msg->angular.z}, ChassisSession::Clock::now());
      });
  };
  teleop_sub_ = bind_twist("/cmd_vel/teleop", CommandSource::Teleop);
  servo_sub_ = bind_twist("/cmd_vel/servo", CommandSource::Servo);
  nav_sub_ = bind_twist("/cmd_vel/nav", CommandSource::Nav);

  mode_srv_ = create_service<omni_interfaces::srv::SetDriveMode>(
    "/chassis/set_drive_mode",
    [this](
      const omni_interfaces::srv::SetDriveMode::Request::SharedPtr req,
      omni_interfaces::srv::SetDriveMode::Response::SharedPtr res) {
      if (req->mode > static_cast<std::uint8_t>(DriveMode::Estop)) {
        res->accepted = false;
        res->active_mode = static_cast<std::uint8_t>(session_->driveMode());
        res->message = "invalid drive mode";
        return;
      }
      session_->setDriveMode(static_cast<DriveMode>(req->mode));
      res->accepted = true;
      res->active_mode = static_cast<std::uint8_t>(session_->driveMode());
      res->message = "ok";
    });

  gripper_srv_ = create_service<omni_interfaces::srv::GripperCommand>(
    "/chassis/gripper_command",
    [this](
      const omni_interfaces::srv::GripperCommand::Request::SharedPtr req,
      omni_interfaces::srv::GripperCommand::Response::SharedPtr res) {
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
      res->message = res->accepted ? "queued" : "invalid target_deg";
    });

  clear_wd_srv_ = create_service<std_srvs::srv::Trigger>(
    "/chassis/clear_watchdog",
    [this](
      const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr res) {
      session_->requestClearWatchdog();
      res->success = true;
      res->message = "watchdog unlock burst queued";
    });

  const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / (loop_hz > 1.0 ? loop_hz : 100.0)));
  loop_timer_ = create_wall_timer(period_ns, [this]() { onControlTick(); });
}

void ChassisDriverNode::onControlTick()
{
  const bool was_online = session_->linkOnline();
  bool published_this_tick = false;
  session_->step(
    ChassisSession::Clock::now(),
    [this, &published_this_tick](const Stm32Telemetry & st) {
      publishTelemetry(st);
      published_this_tick = true;
    },
    [this](const GripperAck &) {
      publishSnapshot();
    });

  const bool lost_link = was_online && !session_->linkOnline();
  if (lost_link || (!published_this_tick && (++tick_count_ % 20U) == 0U)) {
    publishSnapshot();
  }
}

void ChassisDriverNode::publishTelemetry(const Stm32Telemetry & st)
{
  const auto stamp = now();
  const double half_yaw = 0.5 * st.yaw_rad;
  const double qz = std::sin(half_yaw);
  const double qw = std::cos(half_yaw);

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

  if (publish_odom_tf_ && tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header = odom.header;
    tf_msg.child_frame_id = "base_footprint";
    tf_msg.transform.translation.x = st.odom_x_m;
    tf_msg.transform.translation.y = st.odom_y_m;
    tf_msg.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf_msg);
  }

  sensor_msgs::msg::Imu imu;
  imu.header.stamp = stamp;
  imu.header.frame_id = "imu_link";
  imu.orientation = odom.pose.pose.orientation;
  imu.orientation_covariance[0] = 1e6;
  imu.orientation_covariance[4] = 1e6;
  imu.orientation_covariance[8] = 2e-3;
  imu.angular_velocity.z = st.gyro_z_rad_s;
  imu.angular_velocity_covariance[0] = 1e6;
  imu.angular_velocity_covariance[4] = 1e6;
  imu.angular_velocity_covariance[8] = 1e-3;
  imu.linear_acceleration_covariance[0] = -1.0;
  if (st.imu_ready) {
    imu_pub_->publish(imu);
  }

  const auto wheel_vel = ChassisSession::wheelVelocitiesRadS(
    st.vx_mps, st.vy_mps, st.wz_rad_s, chassis_radius_, wheel_radius_);
  if (has_stamp_) {
    const std::uint32_t dt_ms = st.stamp_ms - last_stamp_ms_;
    if (dt_ms > 0U && dt_ms < 200U) {
      const double dt_s = static_cast<double>(dt_ms) * 1e-3;
      for (std::size_t i = 0U; i < 3U; ++i) {
        wheel_pos_rad_[i] += wheel_vel[i] * dt_s;
      }
    }
  }
  last_stamp_ms_ = st.stamp_ms;
  has_stamp_ = true;

  sensor_msgs::msg::JointState js;
  js.header.stamp = stamp;
  js.name = {"wheel_front_joint", "wheel_left_joint", "wheel_right_joint"};
  js.position = {wheel_pos_rad_[0], wheel_pos_rad_[1], wheel_pos_rad_[2]};
  js.velocity = {wheel_vel[0], wheel_vel[1], wheel_vel[2]};
  joint_pub_->publish(js);

  publishSnapshot();
}

void ChassisDriverNode::publishSnapshot()
{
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
  msg.active_source = static_cast<std::uint8_t>(stats.active_source);
  msg.link_online = stats.link_online;
  msg.baudrate = stats.baudrate;
  msg.rx_frames = stats.rx_frames;
  msg.tx_frames = stats.tx_frames;
  msg.crc_errors = stats.crc_errors;
  msg.last_error = stats.last_error;
  telemetry_pub_->publish(msg);
}

}  // namespace omni_driver

RCLCPP_COMPONENTS_REGISTER_NODE(omni_driver::ChassisDriverNode)
