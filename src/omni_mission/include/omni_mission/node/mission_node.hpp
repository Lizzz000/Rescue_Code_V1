#pragma once

#include <cstdint>
#include <string>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include "omni_interfaces/msg/chassis_telemetry.hpp"
#include "omni_interfaces/msg/field_observation.hpp"
#include "omni_interfaces/msg/mission_status.hpp"
#include "omni_interfaces/msg/vision_task_state.hpp"
#include "omni_interfaces/srv/gripper_command.hpp"
#include "omni_interfaces/srv/mission_control.hpp"
#include "omni_interfaces/srv/set_drive_mode.hpp"
#include "omni_mission/fsm/omni_mission_fsm.hpp"

namespace omni_mission
{

class MissionNode : public rclcpp::Node
{
public:
  explicit MissionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onStepTimer();
  void publishStatus(const std::string & detail);

  OmniMissionStateMachine fsm_;
  MissionInput input_{};
  int image_width_{1920};
  int image_height_{1080};
  double last_target_rx_s_{0.0};
  double last_field_rx_s_{0.0};
  std::string last_requested_vision_task_;
  std::uint8_t last_drive_mode_{2U};
  std::uint32_t pending_gripper_req_id_{0U};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr servo_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr nav_pub_;
  rclcpp::Publisher<omni_interfaces::msg::MissionStatus>::SharedPtr status_pub_;

  rclcpp::Subscription<omni_interfaces::msg::ChassisTelemetry>::SharedPtr telemetry_sub_;
  rclcpp::Subscription<omni_interfaces::msg::VisionTaskState>::SharedPtr task_sub_;
  rclcpp::Subscription<omni_interfaces::msg::FieldObservation>::SharedPtr field_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr target_sub_;

  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr vision_client_;
  rclcpp::Client<omni_interfaces::srv::SetDriveMode>::SharedPtr mode_client_;
  rclcpp::Client<omni_interfaces::srv::GripperCommand>::SharedPtr gripper_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_wd_client_;
  rclcpp::Service<omni_interfaces::srv::MissionControl>::SharedPtr control_srv_;
  rclcpp::TimerBase::SharedPtr step_timer_;
};

}  // namespace omni_mission
