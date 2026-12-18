cmake_minimum_required(VERSION 3.16)
project(omni_interfaces)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ChassisTelemetry.msg"
  "msg/DetectorStatus.msg"
  "msg/FieldCenter.msg"
  "msg/FieldObservation.msg"
  "msg/InferenceTiming.msg"
  "msg/VisionTaskState.msg"
  "msg/MissionStatus.msg"
  "msg/LifecycleSummary.msg"
  "srv/SetDriveMode.srv"
  "srv/GripperCommand.srv"
  "srv/MissionControl.srv"
  "srv/LifecycleControl.srv"
  DEPENDENCIES std_msgs geometry_msgs vision_msgs
)

ament_export_dependencies(rosidl_default_runtime)
install(DIRECTORY common/ DESTINATION include/${PROJECT_NAME}/${PROJECT_NAME}/common)
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_dependencies(vision_msgs rclcpp rclcpp_lifecycle lifecycle_msgs rcl_interfaces)

ament_package()
