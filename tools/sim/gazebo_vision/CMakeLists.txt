cmake_minimum_required(VERSION 3.16)
project(rescue_gazebo_vision LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(omni_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs dnn)
find_path(ORT_INCLUDE onnxruntime_cxx_api.h HINTS ${ORT_ROOT}/include REQUIRED)
find_library(ORT_LIB onnxruntime HINTS ${ORT_ROOT}/lib REQUIRED)

set(vision ${CMAKE_CURRENT_SOURCE_DIR}/../../../Jetson/src/omni_perception/vision)
add_executable(gazebo_vision main.cpp
  ${vision}/node/seg_ros_convert.cpp ${vision}/yolo/postprocess.cpp ${vision}/yolo/candidates.cpp
  ${vision}/field/field.cpp
  ${vision}/field/field_search.cpp
  ${vision}/field/field_tracking.cpp ${vision}/field/color.cpp ${vision}/field/debug.cpp
  ${vision}/field/opencv/morphology.cpp ${vision}/field/opencv/line_fit.cpp
  ${vision}/field/opencv/outer_quad.cpp
  ${vision}/field/opencv/inner_quad.cpp
  ${vision}/field/opencv/halves.cpp ${vision}/field/opencv/score.cpp
  ${vision}/field/opencv/split_measure.cpp
  ${vision}/field/opencv/split_profile.cpp
  ${vision}/field/opencv/split_lines.cpp
  ${vision}/field/opencv/split_far_wall.cpp)
target_compile_features(gazebo_vision PRIVATE cxx_std_17)
target_include_directories(gazebo_vision PRIVATE ${vision} ${ORT_INCLUDE})
ament_target_dependencies(gazebo_vision rclcpp rclcpp_lifecycle sensor_msgs vision_msgs omni_interfaces)
target_link_libraries(gazebo_vision gz-transport13::core ${ORT_LIB} ${OpenCV_LIBS})
