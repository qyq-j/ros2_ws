// Compatibility entry point; implementation is owned by px4_collision_assist.
#include <px4_collision_assist/sensor_clock_adapter.hpp>

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<SensorClockBridge>());rclcpp::shutdown();return 0;
}
