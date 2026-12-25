#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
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
#include "omni_control/mission/fsm/transport_feedback.hpp"
#include "omni_control/mission/vision/observation_window.hpp"

namespace omni_control
{

// 任务生命周期节点：桥接 ROS 2 话题/服务与无 ROS 依赖的任务状态机。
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
  double monotonicNowSeconds() const;  // 返回单调时钟秒数（兼容仿真时间）
  void onStepTimer();  // 50 Hz 状态机步进与指令下发
  void publishStatus(const std::string & detail);  // 发布任务状态摘要
  void publishZeroTwist();  // 发布零速度指令
  void stopResidualMotion();  // 状态切换或停机时清除残留运动
  void releaseResources();  // 释放发布/订阅/服务客户端资源

  omni_control_mission::OmniMissionStateMachine fsm_;
  omni_control_mission::MissionInput input_{};
  omni_control_mission::TransportFeedback feedback_;
  bool use_sim_time_{false};
  std::chrono::steady_clock::time_point steady_epoch_{std::chrono::steady_clock::now()};
  int image_width_{1920};
  int image_height_{1080};
  rescue::CameraProjection camera_{};
  double gripper_open_deg_{0.0};
  double gripper_close_deg_{-50.0};
  std::uint16_t gripper_timeout_ms_{1500U};
  double last_telemetry_rx_s_{-1.0};
  omni_control_mission::ObservationWindow target_window_;
  omni_control_mission::ObservationWindow field_window_;
  omni_control_mission::ObservationWindow detections_window_;
  std::optional<recognition::TaskSession> vision_session_;
  std::string last_requested_vision_task_;
  std::string departure_zone_{"left_red"};
  double last_vision_req_s_{-1.0};
  double last_clear_wd_req_s_{-1.0};
  std::uint8_t last_drive_mode_{255U};
  std::uint8_t chassis_drive_mode_{255U};
  double last_drive_mode_req_s_{-1.0};
  std::uint32_t dispatched_gripper_seq_{0U};
  std::uint32_t inflight_gripper_seq_{0U};
  std::uint32_t active_gripper_req_id_{0U};
  std::uint32_t last_tlm_gripper_req_id_{0U};
  std::uint8_t last_tlm_gripper_ack_status_{0U};
  std::uint32_t last_stm32_stamp_ms_{0U};
  bool has_stm32_stamp_{false};
  double last_raw_x_m_{0.0};
  double last_raw_y_m_{0.0};
  bool has_raw_pose_{false};
  double last_pose_rx_s_{-1.0};
  bool pending_odom_reset_{false};
  double last_status_pub_s_{-1.0};
  std::uint8_t last_pub_state_{255U};
  std::string last_pub_detail_;
  std::uint32_t last_pub_delivered_{0U};
  bool last_pub_holding_{false};
  std::string last_pub_vision_task_;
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
