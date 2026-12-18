#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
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
#include "omni_control/mission/fsm/mission_fsm.hpp"

namespace omni_control
{

class MissionNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit MissionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MissionNode() override = default;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  double monotonicNowSeconds() const;
  void onStepTimer();
  void publishStatus(const std::string & detail);
  void publishZeroTwist();
  void stopResidualMotion();
  void releaseResources();

  omni_control_mission::OmniMissionStateMachine fsm_;
  omni_control_mission::MissionInput input_{};
  bool use_sim_time_{false};
  std::chrono::steady_clock::time_point steady_epoch_{std::chrono::steady_clock::now()};
  int image_width_{1920};
  int image_height_{1080};
  omni_control_mission::CameraProjection camera_{};
  double gripper_open_deg_{0.0};
  double gripper_close_deg_{-50.0};
  std::uint16_t gripper_timeout_ms_{1500U};
  double last_telemetry_rx_s_{-1.0};
  double last_target_rx_s_{-1.0};
  double last_field_rx_s_{-1.0};
  double last_detections_rx_s_{-1.0};
  std::string last_requested_vision_task_;
  std::string departure_zone_{"left_red"};
  double last_vision_req_s_{-1.0};
  double last_clear_wd_req_s_{-1.0};
  std::uint8_t last_drive_mode_{255U};
  std::uint32_t dispatched_gripper_seq_{0U};
  std::uint32_t inflight_gripper_seq_{0U};
  std::uint32_t active_gripper_req_id_{0U};
  bool was_moving_{false};

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr autonomy_pub_;
  rclcpp_lifecycle::LifecyclePublisher<omni_interfaces::msg::MissionStatus>::SharedPtr status_pub_;

  rclcpp::Subscription<omni_interfaces::msg::ChassisTelemetry>::SharedPtr telemetry_sub_;
  rclcpp::Subscription<omni_interfaces::msg::VisionTaskState>::SharedPtr task_sub_;
  rclcpp::Subscription<omni_interfaces::msg::FieldObservation>::SharedPtr field_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr target_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;

  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr vision_client_;
  rclcpp::Client<omni_interfaces::srv::SetDriveMode>::SharedPtr mode_client_;
  rclcpp::Client<omni_interfaces::srv::GripperCommand>::SharedPtr gripper_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_wd_client_;
  rclcpp::Service<omni_interfaces::srv::MissionControl>::SharedPtr control_srv_;
  rclcpp::TimerBase::SharedPtr step_timer_;
};

}  // namespace omni_control
