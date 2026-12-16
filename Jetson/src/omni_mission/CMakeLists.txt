cmake_minimum_required(VERSION 3.16)
project(omni_mission)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(omni_interfaces REQUIRED)

add_library(omni_mission_core
  src/rules/cargo_policy.cpp
  src/fsm/omni_mission_fsm.cpp
  src/fsm/cargo_steps.cpp
  src/fsm/delivery_steps.cpp
)
target_include_directories(omni_mission_core PUBLIC include)
ament_target_dependencies(omni_mission_core omni_interfaces)
set_property(TARGET omni_mission_core PROPERTY POSITION_INDEPENDENT_CODE ON)

add_library(omni_mission_component SHARED src/node/mission_node.cpp)
target_include_directories(omni_mission_component PUBLIC include)
target_link_libraries(omni_mission_component omni_mission_core)
ament_target_dependencies(omni_mission_component
  rclcpp rclcpp_components geometry_msgs std_srvs vision_msgs omni_interfaces)
rclcpp_components_register_nodes(omni_mission_component "omni_mission::MissionNode")

add_executable(mission_node src/mission_main.cpp)
target_link_libraries(mission_node omni_mission_component)
ament_target_dependencies(mission_node rclcpp)

install(TARGETS omni_mission_core omni_mission_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS mission_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()
