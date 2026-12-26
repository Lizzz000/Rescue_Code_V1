#pragma once
// ROS 参数边界，集中存放任务配置、夹爪标定和话题名称。
#include "omni_control/mission/fsm/mission_fsm.hpp"
#include <rclcpp_lifecycle/lifecycle_node.hpp>

namespace omni_control
{
struct MissionNodeParams
{
  omni_control_mission::MissionConfig config;
  int image_width{1920};
  int image_height{1080};
  double gripper_open_deg{0.0};
  double gripper_close_deg{-50.0};
  std::uint16_t gripper_timeout_ms{1500U};
  std::string departure_zone{"left_red"};
  std::string task_topic;
  std::string field_topic;
  std::string target_topic;
  std::string vision_srv;
  std::string detections_topic;
};

void loadMissionNodeParams(rclcpp_lifecycle::LifecycleNode & node, MissionNodeParams & params);
}  // namespace omni_control
