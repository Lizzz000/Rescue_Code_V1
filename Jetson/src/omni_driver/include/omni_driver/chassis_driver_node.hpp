#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "omni_driver/chassis_session.hpp"
#include "omni_interfaces/msg/chassis_telemetry.hpp"
#include "omni_interfaces/srv/gripper_command.hpp"
#include "omni_interfaces/srv/set_drive_mode.hpp"

namespace omni_driver
{

class ChassisDriverNode : public rclcpp::Node
{
public:
  explicit ChassisDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onControlTick();
  void publishTelemetry(const Stm32Telemetry & st);
  void publishSnapshot();

  std::unique_ptr<ChassisSession> session_;
  bool publish_odom_tf_{true};
  double chassis_radius_{0.160};
  double wheel_radius_{0.038};
  std::array<double, 3> wheel_pos_rad_{{0.0, 0.0, 0.0}};
  std::uint32_t last_stamp_ms_{0U};
  bool has_stamp_{false};
  std::uint64_t tick_count_{0U};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<omni_interfaces::msg::ChassisTelemetry>::SharedPtr telemetry_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr servo_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;

  rclcpp::Service<omni_interfaces::srv::SetDriveMode>::SharedPtr mode_srv_;
  rclcpp::Service<omni_interfaces::srv::GripperCommand>::SharedPtr gripper_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_wd_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
};

}  // namespace omni_driver
