cmake_minimum_required(VERSION 3.16)
project(omni_system)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  omni_system/console_node.py
  omni_system/lifecycle_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch urdf web
  DESTINATION share/${PROJECT_NAME}
  PATTERN "local_override.yaml" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ament_add_test(test_system_config
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_system_config.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 60)
  ament_add_test(test_console_and_lifecycle
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_console_and_lifecycle.py
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO TIMEOUT 60)
endif()

ament_package()
