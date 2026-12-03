// Livox CustomMsg -> PointCloud2 for perception only.
// FAST-LIO2 must consume the original CustomMsg for per-point deskewing.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <stdexcept>

class LivoxCloudBridge final : public rclcpp::Node {
public:
  LivoxCloudBridge() : Node("mid360s_cloud_bridge") {
    const auto input = declare_parameter<std::string>("input_topic", "/livox/lidar");
    const auto output = declare_parameter<std::string>("output_topic", "/livox/lidar_points");
    if(input.empty() || output.empty() ||
       get_node_topics_interface()->resolve_topic_name(input)==get_node_topics_interface()->resolve_topic_name(output))
      throw std::invalid_argument("Livox input and PointCloud2 output must be distinct nonempty topics");
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output, rclcpp::QoS(4).reliable());
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        input, rclcpp::SensorDataQoS().keep_last(5),
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr input_msg) {
          if(input_msg->point_num!=input_msg->points.size()) {
            RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,"Rejecting Livox scan: point_num differs from points length");
            return;
          }
          sensor_msgs::msg::PointCloud2 out;
          out.header = input_msg->header;  // preserve acquisition time and frame
          out.height = 1;
          out.is_bigendian = false;
          out.is_dense = true;
          out.point_step = 16;
          out.fields.resize(4);
          static constexpr const char * names[] = {"x", "y", "z", "intensity"};
          for (std::size_t i=0; i<4; ++i) {
            auto & f = out.fields[i];
            f.name = names[i];
            f.offset = static_cast<uint32_t>(i*4);
            f.datatype = sensor_msgs::msg::PointField::FLOAT32;
            f.count = 1;
          }
          out.data.reserve(input_msg->points.size()*16);
          for (const auto &p : input_msg->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const float values[] = {p.x, p.y, p.z, static_cast<float>(p.reflectivity)};
            const auto *ptr = reinterpret_cast<const uint8_t *>(values);
            out.data.insert(out.data.end(), ptr, ptr+sizeof(values));
          }
          out.width = static_cast<uint32_t>(out.data.size()/out.point_step);
          out.row_step = out.width * out.point_step;
          // Empty scans are still published so downstream monitors can detect stale/no evidence.
          pub_->publish(out);
        });
    RCLCPP_INFO(get_logger(), "PointCloud2 bridge for perception: %s -> %s", input.c_str(), output.c_str());
  }
private:
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxCloudBridge>());
  rclcpp::shutdown();
  return 0;
}
