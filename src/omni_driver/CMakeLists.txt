cmake_minimum_required(VERSION 3.16)
project(omni_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(omni_interfaces REQUIRED)

add_library(omni_driver_core
  src/control/velocity_arbiter.cpp
  src/chassis_session.cpp
  src/transport/posix_serial_port.cpp
)
target_include_directories(omni_driver_core PUBLIC include)
set_property(TARGET omni_driver_core PROPERTY POSITION_INDEPENDENT_CODE ON)

add_library(omni_driver_component SHARED src/chassis_driver_node.cpp)
target_include_directories(omni_driver_component PUBLIC include)
target_link_libraries(omni_driver_component omni_driver_core)
ament_target_dependencies(omni_driver_component
  rclcpp rclcpp_components geometry_msgs nav_msgs sensor_msgs std_srvs tf2_ros omni_interfaces)
rclcpp_components_register_nodes(omni_driver_component "omni_driver::ChassisDriverNode")

add_executable(chassis_driver_node src/chassis_driver_main.cpp)
target_link_libraries(chassis_driver_node omni_driver_component)
ament_target_dependencies(chassis_driver_node rclcpp)

install(TARGETS omni_driver_core omni_driver_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS chassis_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES udev/99-omni-chassis.rules DESTINATION share/${PROJECT_NAME}/udev)

ament_package()
