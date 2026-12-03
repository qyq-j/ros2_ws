// Compatibility entry point; implementation is owned by px4_collision_assist.
#include <px4_collision_assist/odometry_adapter.hpp>

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<OdomTfPublisher>());rclcpp::shutdown();return 0;
}
