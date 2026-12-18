#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "omni_control/driver/chassis_session.hpp"
#include "omni_interfaces/msg/chassis_telemetry.hpp"
#include "omni_interfaces/srv/gripper_command.hpp"
#include "omni_interfaces/srv/set_drive_mode.hpp"

namespace omni_control
{

class ChassisNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit ChassisNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ChassisNode() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void onControlTick();
  void publishTelemetry(const omni_control_driver::Stm32Telemetry & st);
  void publishSnapshot();
  void releaseResources();

  std::unique_ptr<omni_control_driver::ChassisSession> session_;
  bool publish_odom_tf_{true};
  double chassis_radius_{0.160};
  double wheel_radius_{0.038};
  double loop_hz_{100.0};
  std::array<double, 3> wheel_pos_rad_{{0.0, 0.0, 0.0}};
  std::uint32_t last_stamp_ms_{0U};
  bool has_stamp_{false};
  std::uint64_t tick_count_{0U};

  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::ChassisTelemetry>::SharedPtr
    telemetry_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr autonomy_sub_;

  rclcpp::Service<omni_interfaces::srv::SetDriveMode>::SharedPtr mode_srv_;
  rclcpp::Service<omni_interfaces::srv::GripperCommand>::SharedPtr gripper_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_wd_srv_;
  rclcpp::TimerBase::SharedPtr loop_timer_;
};

}  // namespace omni_control
