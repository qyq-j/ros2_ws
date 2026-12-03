cmake_minimum_required(VERSION 3.16)
project(uav_openvins LANGUAGES CXX)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem date_time)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc features2d video calib3d aruco imgcodecs)
find_package(Ceres REQUIRED)

set(openvins_dir "${CMAKE_CURRENT_SOURCE_DIR}/vendor/open_vins")
set(ov_core "${openvins_dir}/ov_core/src")
set(ov_init "${openvins_dir}/ov_init/src")
set(ov_msckf "${openvins_dir}/ov_msckf/src")
add_library(openvins_core STATIC
  "${ov_core}/cpi/CpiV1.cpp"
  "${ov_core}/cpi/CpiV2.cpp"
  "${ov_core}/feat/Feature.cpp"
  "${ov_core}/feat/FeatureDatabase.cpp"
  "${ov_core}/feat/FeatureInitializer.cpp"
  "${ov_core}/track/TrackAruco.cpp"
  "${ov_core}/track/TrackBase.cpp"
  "${ov_core}/track/TrackDescriptor.cpp"
  "${ov_core}/track/TrackKLT.cpp"
  "${ov_core}/track/TrackSIM.cpp"
  "${ov_core}/types/Landmark.cpp"
  "${ov_core}/utils/print.cpp"
  "${ov_init}/ceres/Factor_GenericPrior.cpp"
  "${ov_init}/ceres/Factor_ImageReprojCalib.cpp"
  "${ov_init}/ceres/Factor_ImuCPIv1.cpp"
  "${ov_init}/ceres/State_JPLQuatLocal.cpp"
  "${ov_init}/dynamic/DynamicInitializer.cpp"
  "${ov_init}/init/InertialInitializer.cpp"
  "${ov_init}/static/StaticInitializer.cpp"
  "${ov_msckf}/core/VioManager.cpp"
  "${ov_msckf}/core/VioManagerHelper.cpp"
  "${ov_msckf}/state/Propagator.cpp"
  "${ov_msckf}/state/State.cpp"
  "${ov_msckf}/state/StateHelper.cpp"
  "${ov_msckf}/update/UpdaterHelper.cpp"
  "${ov_msckf}/update/UpdaterMSCKF.cpp"
  "${ov_msckf}/update/UpdaterSLAM.cpp"
  "${ov_msckf}/update/UpdaterZeroVelocity.cpp"
)
target_compile_features(openvins_core PUBLIC cxx_std_17)
target_compile_definitions(openvins_core PUBLIC ROS_AVAILABLE=0 ENABLE_ARUCO_TAGS=1)
target_include_directories(openvins_core SYSTEM PUBLIC "${ov_core}" "${ov_init}" "${ov_msckf}")
target_link_libraries(openvins_core
  PUBLIC Eigen3::Eigen Boost::filesystem Boost::date_time ${OpenCV_LIBS}
  PRIVATE Ceres::ceres
)

add_executable(openvins_node src/openvins_node.cpp)
ament_target_dependencies(openvins_node ament_index_cpp rclcpp sensor_msgs nav_msgs message_filters cv_bridge)
target_link_libraries(openvins_node openvins_core)

install(TARGETS openvins_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md vendor/open_vins/LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
