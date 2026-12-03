#include <chrono>
#include <memory>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include "px4_slam_cpp/camera_calibration.hpp"

class CameraExtrinsicsNode : public rclcpp::Node {
 public:
  CameraExtrinsicsNode() : Node("camera_extrinsics") {
    const auto parent = fixedParameter<std::string>("parent_frame", "base_link");
    const auto camera = fixedParameter<std::string>("camera_frame", "mono_rgb_camera_link");
    optical_ = fixedParameter<std::string>("optical_frame", "mono_rgb_optical_frame");
    if (parent == optical_) throw std::invalid_argument("Camera TF chain must not contain a cycle");
    auto mount = px4_slam_cpp::cameraTransform(parent, camera,
        fixedParameter<std::vector<double>>("mount_xyz", {0.28, 0.0, 0.02}),
        fixedParameter<std::vector<double>>("mount_rpy", {0.0, 0.0, 0.0}));
    auto lens = px4_slam_cpp::cameraTransform(camera, optical_,
        fixedParameter<std::vector<double>>("lens_xyz", {0.032, 0.0, 0.0}),
        fixedParameter<std::vector<double>>("optical_rpy", {-M_PI_2, 0.0, -M_PI_2}));
    width_ = fixedParameter<int>("expected_width", 1280);
    height_ = fixedParameter<int>("expected_height", 720);
    hfov_ = fixedParameter<double>("expected_horizontal_fov", M_PI_2);
    timeout_ = fixedParameter<double>("camera_info_timeout_s", 3.0);
    if (width_ <= 0 || height_ <= 0 || !std::isfinite(hfov_) || hfov_ <= 0 || hfov_ >= M_PI ||
        !std::isfinite(timeout_) || timeout_ <= 0)
      throw std::invalid_argument("Invalid camera image size, field of view or timeout");
    mount.header.stamp = lens.header.stamp = now();
    broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    broadcaster_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{mount, lens});
    status_ = create_publisher<std_msgs::msg::String>("/sim_camera/calibration_status",
        rclcpp::QoS(1).reliable().transient_local());
    const auto topic = fixedParameter<std::string>("camera_info_topic", "/sim_camera/rgb/camera_info");
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr c) {
          const auto error = px4_slam_cpp::cameraInfoError(*c, optical_, width_, height_, hfov_);
          const auto next = error.empty() ? "CALIBRATED" : error;
          if (next != state_) {
            if (error.empty()) RCLCPP_INFO(get_logger(), "RGB calibration verified: %ux%u fx=%.3f fy=%.3f frame=%s",
                c->width, c->height, c->k[0], c->k[4], optical_.c_str());
            else RCLCPP_WARN(get_logger(), "RGB calibration invalid: %s", error.c_str());
          }
          state_ = next;
          received_ = std::chrono::steady_clock::now();
          last_ = *c;
          publishStatus();
        });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { publishStatus(); });
    publishStatus();
    RCLCPP_INFO(get_logger(), "Camera TF: %s -> %s -> %s; intrinsics from %s",
        parent.c_str(), camera.c_str(), optical_.c_str(), topic.c_str());
  }

 private:
  template<class T> T fixedParameter(const char *name, const T &value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;  // TF and sensor specifications change only on restart.
    return declare_parameter<T>(name, value, descriptor);
  }
  void publishStatus() {
    const bool have_info = received_.time_since_epoch().count() != 0;
    const double age = have_info ? std::chrono::duration<double>(std::chrono::steady_clock::now() - received_).count() : -1;
    nlohmann::json j = {{"state", have_info && age > timeout_ ? "CAMERA_INFO_STALE" : state_},
        {"optical_frame", optical_}, {"camera_info_age_s", age},
        {"valid", have_info && age <= timeout_ && state_ == "CALIBRATED"}};
    if (have_info && state_ == "CALIBRATED") {
      j["width"] = last_.width; j["height"] = last_.height;
      j["k"] = last_.k; j["d"] = last_.d;
    }
    std_msgs::msg::String message; message.data = j.dump();
    status_->publish(message);
  }
  int width_, height_;
  double hfov_, timeout_;
  std::string optical_, state_{"WAIT_CAMERA_INFO"};
  sensor_msgs::msg::CameraInfo last_;
  std::chrono::steady_clock::time_point received_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<CameraExtrinsicsNode>()); }
  catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("camera_extrinsics"), "%s", error.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown();
  return 0;
}
