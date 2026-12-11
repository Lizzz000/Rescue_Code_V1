#include <rclcpp/rclcpp.hpp>
#include "omni_mission/node/mission_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<omni_mission::MissionNode>());
  rclcpp::shutdown();
  return 0;
}
