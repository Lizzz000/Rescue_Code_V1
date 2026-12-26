# Copyright 2026 li
# SPDX-License-Identifier: Apache-2.0
# 每个功能目录一个库，技术子目录编进所属功能库。
# 推理库 vision_yolo 和纯 CPU vision_postprocess 在 yolo/CMakeLists.txt 中定义。

function(vision_static_library target)
  add_library(${target} STATIC ${ARGN})
  set_property(TARGET ${target} PROPERTY POSITION_INDEPENDENT_CODE ON)
endfunction()

vision_static_library(vision_camera
  vision/camera/camera.cpp
  vision/camera/v4l2_controls.cpp
  vision/camera/gstreamer/gstreamer.cpp
  vision/camera/gstreamer/sample_pixels.cpp
  vision/camera/neon/i420.cpp)
vision_core_target(vision_camera)
target_link_libraries(vision_camera PUBLIC ${OpenCV_LIBS} Threads::Threads
  PRIVATE PkgConfig::GSTREAMER_APP PkgConfig::GSTREAMER_VIDEO)
target_link_libraries(vision_camera PUBLIC vision_nvmm)

vision_static_library(vision_field
  vision/field/field.cpp
  vision/field/field_search.cpp
  vision/field/field_tracking.cpp
  vision/field/color.cpp
  vision/field/debug.cpp
  vision/field/opencv/morphology.cpp
  vision/field/opencv/line_fit.cpp
  vision/field/opencv/outer_quad.cpp
  vision/field/opencv/inner_quad.cpp
  vision/field/opencv/halves.cpp
  vision/field/opencv/score.cpp
  vision/field/opencv/split_measure.cpp
  vision/field/opencv/split_profile.cpp
  vision/field/opencv/split_lines.cpp
  vision/field/opencv/split_far_wall.cpp)
vision_core_target(vision_field)
target_include_directories(vision_field PUBLIC ${omni_interfaces_INCLUDE_DIRS})
target_link_libraries(vision_field PUBLIC ${OpenCV_LIBS})
add_subdirectory(vision/field/cuda)

vision_static_library(vision_detection_session
  vision/node/detector.cpp
  vision/runtime/detect_runtime.cpp)
vision_core_target(vision_detection_session)
target_link_libraries(vision_detection_session PUBLIC
  vision_camera vision_field_cuda vision_yolo_headers vision_yolo)

add_library(vision_nodes OBJECT
  vision/node/detect_node.cpp
  vision/node/detect_params.cpp
  vision/node/detect_publish.cpp
  vision/node/seg_ros_convert.cpp)
vision_ros_target(vision_nodes)
set_property(TARGET vision_nodes PROPERTY POSITION_INDEPENDENT_CODE ON)
target_link_libraries(vision_nodes PUBLIC vision_detection_session)
