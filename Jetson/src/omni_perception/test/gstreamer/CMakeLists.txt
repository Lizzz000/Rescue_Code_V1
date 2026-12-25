# Linux host regression using GStreamer base plugins and OpenCV; no camera, ROS or GPU needed.
cmake_minimum_required(VERSION 3.18)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(vision_capture_tests LANGUAGES CXX)
  enable_testing()
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
  find_package(Threads REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GSTREAMER_APP REQUIRED IMPORTED_TARGET gstreamer-app-1.0)
  pkg_check_modules(GSTREAMER_VIDEO REQUIRED IMPORTED_TARGET gstreamer-video-1.0)
endif()

add_executable(test_capture_startup test_capture_startup.cpp)
target_compile_features(test_capture_startup PRIVATE cxx_std_17)
target_include_directories(test_capture_startup PRIVATE ../../vision ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_capture_startup PRIVATE
  PkgConfig::GSTREAMER_APP PkgConfig::GSTREAMER_VIDEO Threads::Threads ${OpenCV_LIBS})
target_link_options(test_capture_startup PRIVATE "-Wl,--wrap=ioctl")
if(TARGET vision_camera)
  find_package(ament_cmake_test REQUIRED)
  target_link_libraries(test_capture_startup PRIVATE vision_camera)
else()
  target_sources(test_capture_startup PRIVATE
    ../../vision/camera/camera.cpp ../../vision/camera/gstreamer/gstreamer.cpp
    ../../vision/camera/gstreamer/sample_pixels.cpp ../../vision/camera/neon/i420.cpp
    ../../vision/camera/v4l2_controls.cpp)
  target_compile_definitions(test_capture_startup PRIVATE VISION_ENABLE_NVMM=0)
endif()

# 以模拟的 Jetson SDK 验证 NVMM 采集分流，避免依赖实机或向生产库注入测试符号。
add_executable(test_nvmm_capture test_nvmm_capture.cpp
  ../../vision/camera/gstreamer/gstreamer.cpp ../../vision/camera/gstreamer/sample_pixels.cpp
  ../../vision/camera/neon/i420.cpp ../../vision/camera/v4l2_controls.cpp)
target_compile_features(test_nvmm_capture PRIVATE cxx_std_17)
target_compile_definitions(test_nvmm_capture PRIVATE VISION_ENABLE_NVMM=1)
target_include_directories(test_nvmm_capture PRIVATE ../nvmm/stubs ../../vision ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_nvmm_capture PRIVATE
  PkgConfig::GSTREAMER_APP PkgConfig::GSTREAMER_VIDEO Threads::Threads ${OpenCV_LIBS})
target_link_options(test_nvmm_capture PRIVATE "-Wl,--wrap=gst_app_sink_try_pull_sample")

add_executable(test_nvmm_runtime test_nvmm_runtime.cpp ../../vision/runtime/detect_runtime.cpp)
target_compile_features(test_nvmm_runtime PRIVATE cxx_std_17)
target_compile_definitions(test_nvmm_runtime PRIVATE VISION_ENABLE_NVMM=1)
target_include_directories(test_nvmm_runtime PRIVATE ../../.. ../../vision ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_nvmm_runtime PRIVATE Threads::Threads ${OpenCV_LIBS})

foreach(test_name IN ITEMS test_capture_startup test_nvmm_capture test_nvmm_runtime)
  if(COMMAND ament_add_test)
    ament_add_test(${test_name} COMMAND $<TARGET_FILE:${test_name}>
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 15)
  else()
    add_test(NAME ${test_name} COMMAND ${test_name})
    set_tests_properties(${test_name} PROPERTIES TIMEOUT 15)
  endif()
endforeach()
