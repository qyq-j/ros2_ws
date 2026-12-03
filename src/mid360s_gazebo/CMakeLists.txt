cmake_minimum_required(VERSION 3.8)
project(mid360s_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(mid360s_gazebo_plugin SHARED src/mid360s_gazebo_plugin.cpp)
target_include_directories(mid360s_gazebo_plugin PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(mid360s_gazebo_plugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(mid360s_gazebo_plugin
  gazebo_ros rclcpp livox_ros_driver2 sensor_msgs)

install(TARGETS mid360s_gazebo_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
add_executable(mid360s_cloud_bridge src/livox_cloud_bridge.cpp)
ament_target_dependencies(mid360s_cloud_bridge rclcpp livox_ros_driver2 sensor_msgs)
install(TARGETS mid360s_cloud_bridge DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY models config worlds templates launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/verify_mid360s_output.py
  DESTINATION lib/${PROJECT_NAME} RENAME verify_mid360s_output)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(mid360s_scan_pattern_contract tests/scan_pattern_contract.cpp)
  add_test(NAME mid360s_scan_pattern_contract COMMAND mid360s_scan_pattern_contract)
  add_test(NAME mid360s_model_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_model_contract.py)
  add_test(NAME mid360s_visual_preservation
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_visual_preservation.py)
  add_test(NAME mid360s_cloud_bridge_contract
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cloud_bridge.py)
  # Use loopback UDP in this cross-process fixture: container/WSL shared-memory
  # discovery can succeed while sample delivery fails. Live DDS stays untouched.
  set_tests_properties(mid360s_cloud_bridge_contract PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=214;ROS_LOCALHOST_ONLY=1;RMW_IMPLEMENTATION=rmw_fastrtps_cpp;FASTRTPS_DEFAULT_PROFILES_FILE=${CMAKE_CURRENT_SOURCE_DIR}/tests/fastdds_loopback.xml"
    TIMEOUT 20)
endif()

ament_environment_hooks(hooks/gazebo_paths.dsv.in)
ament_package()
