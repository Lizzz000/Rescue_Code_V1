#include <rclcpp/rclcpp.hpp>
#include "omni_driver/chassis_driver_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<omni_driver::ChassisDriverNode>());
  rclcpp::shutdown();
  return 0;
}
