cmake_minimum_required(VERSION 3.8)
cmake_policy(SET CMP0074 NEW)
project(px4_slam_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(px4_slam_cpp_launch PACKAGE_DIR python/px4_slam_cpp_launch)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_collision_assist REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_ros REQUIRED)

include_directories(include ${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(global_planner_node src/global_planning/global_planner_node.cpp)
ament_target_dependencies(global_planner_node rclcpp nav_msgs geometry_msgs visualization_msgs)

add_executable(survey_preview src/mapping/survey_preview.cpp)
ament_target_dependencies(survey_preview rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs)

add_executable(global_mapping_improved src/mapping/global_mapping_filter.cpp)
ament_target_dependencies(global_mapping_improved rclcpp sensor_msgs geometry_msgs std_srvs tf2 tf2_ros tf2_sensor_msgs)
target_link_libraries(global_mapping_improved ${PCL_LIBRARIES})

add_executable(mission_loader_manager src/mission/mission_loader_manager.cpp)
ament_target_dependencies(mission_loader_manager rclcpp ament_index_cpp px4_msgs nav_msgs geometry_msgs std_msgs visualization_msgs)
target_link_libraries(mission_loader_manager nlohmann_json::nlohmann_json Eigen3::Eigen)

add_executable(mission_waypoint_supervisor src/mission/mission_waypoint_supervisor.cpp)
ament_target_dependencies(mission_waypoint_supervisor rclcpp px4_msgs geometry_msgs std_msgs)
target_link_libraries(mission_waypoint_supervisor nlohmann_json::nlohmann_json)

add_library(inspection_scene_core src/mission/inspection_scene_store.cpp src/mission/scene_registration.cpp src/global_planning/scene_route.cpp src/global_planning/mission_order.cpp)
target_link_libraries(inspection_scene_core ${PCL_LIBRARIES} nlohmann_json::nlohmann_json Eigen3::Eigen)
add_executable(inspection_scene_import src/mission/inspection_scene_import.cpp)
target_link_libraries(inspection_scene_import inspection_scene_core)
add_library(inspection_refinement src/mapping/offline_refinement.cpp)
target_link_libraries(inspection_refinement inspection_scene_core ${PCL_LIBRARIES})
add_executable(inspection_refine_map src/mapping/inspection_refine_map.cpp)
target_link_libraries(inspection_refine_map inspection_refinement)
add_executable(inspection_scene_node src/mission/inspection_scene_node.cpp)
ament_target_dependencies(inspection_scene_node rclcpp sensor_msgs nav_msgs geometry_msgs visualization_msgs std_msgs std_srvs px4_msgs tf2 tf2_ros tf2_sensor_msgs pcl_conversions)
target_link_libraries(inspection_scene_node inspection_scene_core ${PCL_LIBRARIES})

add_executable(merge_pointclouds src/sensors/merge_pointclouds.cpp)
ament_target_dependencies(merge_pointclouds rclcpp sensor_msgs tf2 tf2_ros pcl_ros pcl_conversions)
target_link_libraries(merge_pointclouds ${PCL_LIBRARIES} Eigen3::Eigen)

add_executable(mr20_filter src/sensors/mr20_filter.cpp)
ament_target_dependencies(mr20_filter rclcpp sensor_msgs tf2 tf2_ros tf2_geometry_msgs pcl_ros pcl_conversions)
target_link_libraries(mr20_filter ${PCL_LIBRARIES})

add_executable(sensor_time_fixer src/sensors/sensor_time_fixer.cpp)
ament_target_dependencies(sensor_time_fixer rclcpp sensor_msgs builtin_interfaces)
add_executable(sensor_clock_bridge src/sensors/sensor_clock_bridge.cpp)
ament_target_dependencies(sensor_clock_bridge rclcpp sensor_msgs rosgraph_msgs px4_collision_assist)

add_executable(odom_tf_publisher src/tf/odom_tf_publisher.cpp)
ament_target_dependencies(odom_tf_publisher rclcpp px4_msgs nav_msgs geometry_msgs std_msgs tf2_ros px4_collision_assist)
target_link_libraries(odom_tf_publisher Eigen3::Eigen)

add_executable(radar_tf_publisher src/tf/radar_tf_publisher.cpp)
ament_target_dependencies(radar_tf_publisher rclcpp geometry_msgs tf2_ros)

add_executable(camera_extrinsics_node src/tf/camera_extrinsics_node.cpp)
ament_target_dependencies(camera_extrinsics_node rclcpp sensor_msgs geometry_msgs std_msgs tf2 tf2_ros)
target_link_libraries(camera_extrinsics_node nlohmann_json::nlohmann_json)

install(TARGETS
  inspection_scene_core
  inspection_scene_import
  inspection_refinement
  inspection_refine_map
  inspection_scene_node
  global_planner_node
  global_mapping_improved
  survey_preview
  mission_loader_manager
  mission_waypoint_supervisor
  merge_pointclouds
  mr20_filter
  sensor_time_fixer
  sensor_clock_bridge
  odom_tf_publisher
  radar_tf_publisher
  camera_extrinsics_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch mission_file DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE
  PATTERN "manual_collision_assist.yaml" EXCLUDE PATTERN "manual_collision_assist.rviz" EXCLUDE)
# Resolve imported assets before installing: source-tree aliases must also work
# with isolated install prefixes and normal (non-symlink) installs.
get_filename_component(_collision_share "${px4_collision_assist_DIR}/.." ABSOLUTE)
get_filename_component(_collision_yaml "${_collision_share}/config/manual_collision_assist.yaml" REALPATH)
get_filename_component(_collision_rviz "${_collision_share}/config/manual_collision_assist.rviz" REALPATH)
install(FILES "${_collision_yaml}" "${_collision_rviz}" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY include/ DESTINATION include)
install(FILES GUIDE.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/collision_assist_compat.py DESTINATION lib/${PROJECT_NAME} RENAME manual_collision_assist)
install(PROGRAMS scripts/collision_assist_compat.py DESTINATION lib/${PROJECT_NAME} RENAME gazebo_obstacle_rays)
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/inspection_scene_cli.py DESTINATION lib/${PROJECT_NAME} RENAME inspection_scene)
install(FILES scripts/survey_input_audit.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/survey_record_gate.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/survey_replay_calibration.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/inspection_survey.py DESTINATION lib/${PROJECT_NAME} RENAME inspection_survey)
install(PROGRAMS scripts/livox_imu_si.py DESTINATION lib/${PROJECT_NAME} RENAME livox_imu_si)
if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME inspection_mid360s_downstream COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/inspection_scene/test_mid360s_downstream.py)
  add_test(NAME inspection_sensor_only COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/inspection_scene/test_sensor_only.py)
  add_test(NAME inspection_mb01a_tf COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/inspection_scene/mb01a_tf_regression.py)
  set_tests_properties(inspection_mb01a_tf PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=227;ROS_LOCALHOST_ONLY=1" TIMEOUT 40)
  add_executable(test_offline_refinement ../tests/inspection_scene/refinement_regression.cpp)
  target_compile_options(test_offline_refinement PRIVATE -UNDEBUG)
  target_link_libraries(test_offline_refinement inspection_refinement)
  add_test(NAME inspection_offline_refinement COMMAND test_offline_refinement)
  add_executable(test_camera_calibration ../tests/inspection_scene/camera_regression.cpp)
  target_compile_options(test_camera_calibration PRIVATE -UNDEBUG)
  ament_target_dependencies(test_camera_calibration geometry_msgs sensor_msgs tf2)
  add_test(NAME inspection_camera_calibration COMMAND test_camera_calibration)
  add_test(NAME inspection_survey_input_audit COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/inspection_scene/test_input_audit.py)
  add_test(NAME inspection_survey_record_gate COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/inspection_scene/test_record_gate.py)
  add_test(NAME inspection_task_mode_wiring COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/inspection_scene/test_task_mode_wiring.py)
  find_package(quadrotor_msgs REQUIRED)
  find_package(traj_utils REQUIRED)
  add_executable(test_mission_order ../tests/inspection_scene/mission_order_regression.cpp)
  target_compile_options(test_mission_order PRIVATE -UNDEBUG)
  target_link_libraries(test_mission_order inspection_scene_core)
  add_test(NAME inspection_mission_order COMMAND test_mission_order)
  add_executable(test_scene_route ../tests/inspection_scene/route_regression.cpp)
  target_compile_options(test_scene_route PRIVATE -UNDEBUG)
  target_include_directories(test_scene_route PRIVATE ../third_party/ego-swarm-ros2/planner/ego_planner/include)
  target_link_libraries(test_scene_route inspection_scene_core)
  add_test(NAME inspection_scene_route COMMAND test_scene_route)
  add_executable(test_inspection_scene ../tests/inspection_scene/core_regression.cpp)
  target_compile_options(test_inspection_scene PRIVATE -UNDEBUG)
  target_link_libraries(test_inspection_scene inspection_scene_core)
  add_test(NAME inspection_scene_core COMMAND test_inspection_scene)
  add_executable(test_scene_gate ../tests/inspection_scene/gate_regression.cpp)
  target_include_directories(test_scene_gate PRIVATE ../px4_slam_ego_bridge/include)
  target_compile_options(test_scene_gate PRIVATE -UNDEBUG)
  ament_target_dependencies(test_scene_gate rclcpp px4_msgs geometry_msgs std_msgs std_srvs sensor_msgs quadrotor_msgs traj_utils)
  target_link_libraries(test_scene_gate nlohmann_json::nlohmann_json)
  add_test(NAME inspection_scene_gate COMMAND test_scene_gate)
  set_tests_properties(inspection_scene_gate PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=231;ROS_LOCALHOST_ONLY=1")
  add_executable(test_scene_workflow ../tests/inspection_scene/workflow_regression.cpp)
  target_compile_options(test_scene_workflow PRIVATE -UNDEBUG)
  ament_target_dependencies(test_scene_workflow rclcpp rosgraph_msgs sensor_msgs nav_msgs geometry_msgs visualization_msgs std_msgs std_srvs px4_msgs tf2 tf2_ros tf2_sensor_msgs pcl_conversions)
  target_link_libraries(test_scene_workflow inspection_scene_core ${PCL_LIBRARIES})
  add_test(NAME inspection_scene_workflow COMMAND test_scene_workflow)
  set_tests_properties(inspection_scene_workflow PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=232;ROS_LOCALHOST_ONLY=1" TIMEOUT 40)
  add_executable(test_global_candidate ../tests/inspection_scene/global_candidate_regression.cpp)
  target_compile_options(test_global_candidate PRIVATE -UNDEBUG)
  ament_target_dependencies(test_global_candidate rclcpp sensor_msgs nav_msgs geometry_msgs visualization_msgs std_msgs std_srvs px4_msgs tf2 tf2_ros tf2_sensor_msgs pcl_conversions)
  target_link_libraries(test_global_candidate inspection_scene_core ${PCL_LIBRARIES})
  add_test(NAME inspection_scene_global_candidate COMMAND test_global_candidate)
  add_test(NAME inspection_scene_sc_candidate COMMAND test_global_candidate --sc)
  set_tests_properties(inspection_scene_sc_candidate PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=228;ROS_LOCALHOST_ONLY=1" TIMEOUT 40)
  set_tests_properties(inspection_scene_global_candidate PROPERTIES ENVIRONMENT "ROS_DOMAIN_ID=228;ROS_LOCALHOST_ONLY=1" TIMEOUT 40)
endif()
ament_package()
