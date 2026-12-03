cmake_minimum_required(VERSION 3.8)
project(seeker_camera_rgb)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)

add_executable(seeker_pipe_rgb src/seeker_pipe_rgb.cpp)
target_link_libraries(seeker_pipe_rgb ${OpenCV_LIBS})
ament_target_dependencies(seeker_pipe_rgb rclcpp sensor_msgs)

install(TARGETS seeker_pipe_rgb DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
