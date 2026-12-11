# Copyright 2026 li
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18)
project(omni_vision LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
# 板端始终构建真实 TensorRT 分割后端（无 OFF 开关）。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(omni_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
# 相机直接使用原生 GStreamer 的采集/取消接口。
pkg_check_modules(GSTREAMER_APP REQUIRED IMPORTED_TARGET gstreamer-app-1.0)
pkg_check_modules(GSTREAMER_VIDEO REQUIRED IMPORTED_TARGET gstreamer-video-1.0)
# 87 是 Orin 默认值，其他 GPU 显式指定对应架构。场地和 TensorRT 共用 CUDA 工具链。
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
  set(CMAKE_CUDA_ARCHITECTURES 87 CACHE STRING "Target CUDA compute architectures")
endif()
enable_language(CUDA)
find_package(CUDAToolkit REQUIRED)
add_subdirectory(yolo)

function(vision_core_target target)
  target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endfunction()
function(vision_ros_target target)
  vision_core_target(${target})
  ament_target_dependencies(${target} PUBLIC rclcpp rclcpp_components rcl_interfaces
    sensor_msgs std_msgs std_srvs vision_msgs omni_interfaces)
  target_link_libraries(${target} PUBLIC ${OpenCV_LIBS} Threads::Threads)
endfunction()

include(cmake/libraries.cmake)

# 组件登记在节点源文件里，main 在 app/；可执行文件与插件库共用 vision_nodes 目标文件，组件库不含 main。
add_executable(vision_node app/vision_runtime.cpp)
vision_ros_target(vision_node)
target_link_libraries(vision_node PRIVATE vision_nodes)
add_library(vision_components SHARED)
vision_ros_target(vision_components)
target_link_libraries(vision_components PRIVATE vision_nodes)
rclcpp_components_register_nodes(vision_components "DetectNode")
install(TARGETS vision_node vision_engine_build DESTINATION lib/${PROJECT_NAME})
install(TARGETS vision_components LIBRARY DESTINATION lib)
install(FILES camera/neon/LICENSE-OpenCV.txt DESTINATION share/${PROJECT_NAME}/licenses)
# 模型目录提供类别、元数据和用户已有的本机资产。
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})
# 设备专用的默认 FP16 引擎来自工作区的 Models 目录。
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../Models/seg.fp16.trt"
  DESTINATION share/${PROJECT_NAME}/models OPTIONAL)

# 安全区纯核心测试（只依赖 OpenCV），见 test/field/README.md
if(BUILD_TESTING)
  add_subdirectory(test/field)
  add_subdirectory(test/gstreamer)
  add_subdirectory(test/nvmm)
  add_subdirectory(test/postprocess)
  add_subdirectory(test/image)
endif()

ament_package()
