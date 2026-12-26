cmake_minimum_required(VERSION 3.16)
project(omni_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(omni_interfaces REQUIRED)

add_library(omni_chassis_core
  src/driver/control/velocity_arbiter.cpp
  src/driver/chassis_session.cpp
  src/driver/transport/posix_serial_port.cpp
)
target_include_directories(omni_chassis_core PUBLIC include)
set_property(TARGET omni_chassis_core PROPERTY POSITION_INDEPENDENT_CODE ON)

add_library(omni_control_mission_core
  src/mission/rules/cargo_policy.cpp
  src/mission/fsm/mission_fsm.cpp
  src/mission/fsm/motion_helpers.cpp
  src/mission/fsm/gripper_steps.cpp
  src/mission/fsm/startup_steps.cpp
  src/mission/fsm/cargo_steps.cpp
  src/mission/fsm/delivery_steps.cpp
)
target_include_directories(omni_control_mission_core PUBLIC include)
ament_target_dependencies(omni_control_mission_core omni_interfaces)
set_property(TARGET omni_control_mission_core PROPERTY POSITION_INDEPENDENT_CODE ON)

add_library(omni_control_components SHARED
  src/driver/chassis_node.cpp
  src/mission/node/mission_node.cpp
  src/mission/node/mission_io.cpp
  src/mission/node/mission_params.cpp
)
target_include_directories(omni_control_components PUBLIC include)
target_link_libraries(omni_control_components omni_chassis_core omni_control_mission_core)
ament_target_dependencies(omni_control_components
  rclcpp rclcpp_lifecycle rclcpp_components lifecycle_msgs
  geometry_msgs nav_msgs sensor_msgs std_srvs vision_msgs tf2_ros omni_interfaces)
rclcpp_components_register_nodes(omni_control_components
  "omni_control::ChassisNode"
  "omni_control::MissionNode")

add_executable(chassis_node src/driver/chassis_main.cpp)
target_link_libraries(chassis_node omni_control_components)
ament_target_dependencies(chassis_node rclcpp rclcpp_lifecycle lifecycle_msgs omni_interfaces)

add_executable(mission_node src/mission/mission_main.cpp)
target_link_libraries(mission_node omni_control_components)
ament_target_dependencies(mission_node rclcpp rclcpp_lifecycle lifecycle_msgs omni_interfaces)

install(TARGETS omni_chassis_core omni_control_mission_core omni_control_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS chassis_node mission_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES udev/99-omni-chassis.rules DESTINATION share/${PROJECT_NAME}/udev)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  add_executable(test_driver test/host/test_driver.cpp)
  target_compile_options(test_driver PRIVATE -UNDEBUG)
  target_link_libraries(test_driver omni_chassis_core omni_control_mission_core)
  ament_target_dependencies(test_driver omni_interfaces)
  ament_add_test(test_driver COMMAND $<TARGET_FILE:test_driver>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 60)

  add_executable(test_mission
    test/host/test_mission.cpp
    test/host/test_mission_cargo.cpp
    test/host/test_mission_delivery.cpp
    test/host/test_mission_fault_pause.cpp)
  target_compile_options(test_mission PRIVATE -UNDEBUG)
  target_link_libraries(test_mission omni_control_mission_core)
  ament_target_dependencies(test_mission omni_interfaces)
  ament_add_test(test_mission COMMAND $<TARGET_FILE:test_mission>
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 60)
endif()

ament_package()
