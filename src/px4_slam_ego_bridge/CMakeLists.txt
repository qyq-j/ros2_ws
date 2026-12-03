cmake_minimum_required(VERSION 3.8)
project(px4_slam_ego_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(traj_utils REQUIRED)

include_directories(include ${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_library(fastlio_keyframe_graph src/keyframe_graph.cpp src/verified_loop.cpp)
target_link_libraries(fastlio_keyframe_graph ${PCL_LIBRARIES})
add_executable(fastlio_global_mapper src/fastlio_global_mapper.cpp)
ament_target_dependencies(fastlio_global_mapper rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs pcl_conversions)
target_link_libraries(fastlio_global_mapper fastlio_keyframe_graph ${PCL_LIBRARIES})

add_executable(lio_px4_ev_bridge src/lio_px4_ev_bridge.cpp)
ament_target_dependencies(lio_px4_ev_bridge rclcpp nav_msgs sensor_msgs px4_msgs std_msgs)
target_link_libraries(lio_px4_ev_bridge Eigen3::Eigen)

add_executable(ego_odom_bridge src/ego_odom_bridge.cpp)
ament_target_dependencies(ego_odom_bridge rclcpp nav_msgs geometry_msgs tf2 tf2_geometry_msgs)

add_executable(ego_flight_path_node src/ego_flight_path_node.cpp)
ament_target_dependencies(ego_flight_path_node rclcpp nav_msgs geometry_msgs)

add_executable(ego_cloud_bridge src/ego_cloud_bridge.cpp)
ament_target_dependencies(ego_cloud_bridge rclcpp sensor_msgs tf2 tf2_ros tf2_sensor_msgs pcl_conversions)
target_link_libraries(ego_cloud_bridge ${PCL_LIBRARIES})

add_executable(ego_goal_bridge src/ego_goal_bridge.cpp)

add_executable(fastlio_frame_aligner src/fastlio_frame_aligner.cpp)
ament_target_dependencies(fastlio_frame_aligner rclcpp nav_msgs std_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs)

add_executable(ego_fastlio_map_fusion src/ego_fastlio_map_fusion.cpp)
ament_target_dependencies(ego_fastlio_map_fusion rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs visualization_msgs traj_utils tf2 tf2_ros tf2_sensor_msgs pcl_ros pcl_conversions)
target_link_libraries(ego_fastlio_map_fusion ${PCL_LIBRARIES})
ament_target_dependencies(ego_goal_bridge rclcpp geometry_msgs std_msgs)

add_executable(ego_offboard_tracker src/ego_offboard_tracker.cpp)
ament_target_dependencies(ego_offboard_tracker rclcpp px4_msgs quadrotor_msgs traj_utils geometry_msgs std_msgs sensor_msgs)

add_executable(ego_bspline_path_viz src/ego_bspline_path_viz.cpp)
ament_target_dependencies(ego_bspline_path_viz rclcpp traj_utils nav_msgs geometry_msgs)

install(TARGETS
  fastlio_global_mapper
  fastlio_keyframe_graph
  ego_odom_bridge
  lio_px4_ev_bridge
  ego_flight_path_node
  ego_cloud_bridge
  ego_goal_bridge
  fastlio_frame_aligner
  ego_fastlio_map_fusion
  ego_offboard_tracker
  ego_bspline_path_viz
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/docs")
  install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
endif()

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_lio_ev_geometry tests/lio_ev_geometry_test.cpp)
  target_compile_options(test_lio_ev_geometry PRIVATE -UNDEBUG)
  target_link_libraries(test_lio_ev_geometry Eigen3::Eigen)
  add_test(NAME lio_ev_geometry COMMAND test_lio_ev_geometry)
  add_executable(test_native_lio_map_frame tests/native_lio_map_frame_test.cpp)
  target_compile_options(test_native_lio_map_frame PRIVATE -UNDEBUG)
  target_link_libraries(test_native_lio_map_frame Eigen3::Eigen)
  add_test(NAME native_lio_map_frame COMMAND test_native_lio_map_frame)
  add_executable(test_global_mapping_startup tests/global_mapping_startup_test.cpp)
  target_compile_options(test_global_mapping_startup PRIVATE -UNDEBUG -O1)
  ament_target_dependencies(test_global_mapping_startup rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs pcl_conversions)
  target_link_libraries(test_global_mapping_startup fastlio_keyframe_graph ${PCL_LIBRARIES})
  add_test(NAME global_mapping_startup COMMAND test_global_mapping_startup)
  set_tests_properties(global_mapping_startup PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=226;ROS_LOCALHOST_ONLY=1" TIMEOUT 30)
endif()

ament_package()
