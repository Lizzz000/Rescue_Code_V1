# Copyright 2026 li
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18)
project(omni_perception LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

set(OMNI_ENABLE_VISION "AUTO" CACHE STRING "Build CUDA/TensorRT/GStreamer DetectNode (AUTO|ON|OFF)")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(omni_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

# ---- Tracking & Selection (always built) ----
add_subdirectory(tracking/third_party/ocsort)

add_library(track_core STATIC
  tracking/seg_tracker.cpp
  tracking/target_selector.cpp
)
target_include_directories(track_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(track_core PUBLIC cxx_std_17)
target_compile_options(track_core PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(track_core omni_interfaces)
set_property(TARGET track_core PROPERTY POSITION_INDEPENDENT_CODE ON)
target_link_libraries(track_core ocsort_core)

add_library(target_tracker_obj OBJECT
  tracking/node/target_tracker_node.cpp
  tracking/node/track_ros_convert.cpp
)
target_include_directories(target_tracker_obj PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(target_tracker_obj PUBLIC cxx_std_17)
target_compile_options(target_tracker_obj PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(target_tracker_obj
  rclcpp rclcpp_lifecycle rclcpp_components lifecycle_msgs rcl_interfaces std_msgs vision_msgs omni_interfaces)
set_property(TARGET target_tracker_obj PROPERTY POSITION_INDEPENDENT_CODE ON)
target_link_libraries(target_tracker_obj track_core)

# ---- Optional Vision (CUDA + TensorRT + GStreamer) ----
set(_BUILD_VISION OFF)
if(OMNI_ENABLE_VISION STREQUAL "ON")
  set(_BUILD_VISION ON)
elseif(OMNI_ENABLE_VISION STREQUAL "AUTO")
  find_package(PkgConfig QUIET)
  find_package(CUDAToolkit QUIET)
  find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs videoio)
  if(PkgConfig_FOUND AND CUDAToolkit_FOUND AND OpenCV_FOUND)
    pkg_check_modules(_GST_APP QUIET gstreamer-app-1.0)
    pkg_check_modules(_GST_VIDEO QUIET gstreamer-video-1.0)
    include(vision/cmake/vision_dependencies.cmake)
    if(_GST_APP_FOUND AND _GST_VIDEO_FOUND AND TENSORRT_INCLUDE_DIR AND NVINFER_LIB
        AND NVONNXPARSER_LIB AND NVBUFSURFACE_INCLUDE_DIR AND NVBUFSURFACE_LIB AND EGL_LIB)
      set(_BUILD_VISION ON)
    endif()
  endif()
elseif(NOT OMNI_ENABLE_VISION STREQUAL "OFF")
  message(FATAL_ERROR "OMNI_ENABLE_VISION must be AUTO, ON or OFF")
endif()

if(_BUILD_VISION)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GSTREAMER_APP REQUIRED IMPORTED_TARGET gstreamer-app-1.0)
  pkg_check_modules(GSTREAMER_VIDEO REQUIRED IMPORTED_TARGET gstreamer-video-1.0)
  if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 87 CACHE STRING "Target CUDA compute architectures")
  endif()
  enable_language(CUDA)
  find_package(CUDAToolkit REQUIRED)

  function(vision_core_target target)
    target_include_directories(${target} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/vision ${OpenCV_INCLUDE_DIRS})
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
  endfunction()
  function(vision_ros_target target)
    vision_core_target(${target})
    ament_target_dependencies(${target} PUBLIC
      rclcpp rclcpp_lifecycle rclcpp_components lifecycle_msgs rcl_interfaces
      sensor_msgs std_msgs std_srvs vision_msgs omni_interfaces)
    target_link_libraries(${target} PUBLIC ${OpenCV_LIBS} Threads::Threads)
  endfunction()

  add_subdirectory(vision/yolo)
  include(vision/cmake/libraries.cmake)
endif()

add_executable(perception_node app/perception_main.cpp)
target_include_directories(perception_node PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/vision)
ament_target_dependencies(perception_node
  rclcpp rclcpp_lifecycle lifecycle_msgs rcl_interfaces std_msgs vision_msgs omni_interfaces)
target_link_libraries(perception_node target_tracker_obj)

add_library(omni_perception_components SHARED)
target_include_directories(omni_perception_components PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
ament_target_dependencies(omni_perception_components
  rclcpp rclcpp_lifecycle rclcpp_components lifecycle_msgs rcl_interfaces std_msgs vision_msgs omni_interfaces)
target_link_libraries(omni_perception_components target_tracker_obj)
rclcpp_components_register_nodes(omni_perception_components "omni_perception::TargetTrackerNode")

if(_BUILD_VISION)
  target_compile_definitions(perception_node PRIVATE OMNI_ENABLE_VISION)
  target_link_libraries(perception_node vision_nodes)
  target_link_libraries(omni_perception_components vision_nodes)
  rclcpp_components_register_nodes(omni_perception_components "omni_perception::DetectNode")
  install(TARGETS vision_engine_build DESTINATION lib/${PROJECT_NAME})
  install(FILES vision/camera/neon/LICENSE-OpenCV.txt DESTINATION share/${PROJECT_NAME}/licenses)
  install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../models/seg.fp16.trt"
    DESTINATION share/${PROJECT_NAME}/models OPTIONAL)
endif()

# 即使只编译 CPU 跟踪器，预检也需要读取已安装的类别表。
install(DIRECTORY vision/models DESTINATION share/${PROJECT_NAME})
install(TARGETS perception_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS omni_perception_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES tracking/third_party/ocsort/LICENSE
  DESTINATION share/${PROJECT_NAME}/licenses/ocsort)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ocsort_core tracking/third_party/ocsort/test/test_ocsort.cpp)
  target_link_libraries(test_ocsort_core ocsort_core)
  ament_add_gtest(test_tracking_core test/tracking/test_tracking.cpp)
  target_link_libraries(test_tracking_core track_core)
  add_subdirectory(test/nvmm)
  if(_BUILD_VISION)
    add_subdirectory(test/postprocess)
    add_subdirectory(test/field)
    add_subdirectory(test/image)
    add_subdirectory(test/gstreamer)
  endif()
endif()

ament_package()
