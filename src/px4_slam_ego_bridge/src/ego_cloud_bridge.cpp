#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

#include <chrono>
#include <memory>
#include <string>

using namespace std::chrono_literals;

class EgoCloudBridge : public rclcpp::Node
{
public:
  EgoCloudBridge() : Node("ego_cloud_bridge"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/merged_pointcloud");
    output_topic_ = declare_parameter<std::string>("output_topic", "/ego/cloud_map");
    target_frame_ = declare_parameter<std::string>("target_frame", "map");
    voxel_leaf_ = declare_parameter<double>("voxel_leaf", 0.15);
    exact_tf_timeout_sec_ = declare_parameter<double>("exact_tf_timeout_sec", 0.03);
    allow_latest_tf_fallback_ = declare_parameter<bool>("allow_latest_tf_fallback", true);

    auto sub_qos = rclcpp::QoS(10).reliable().durability_volatile();
    auto pub_qos = rclcpp::QoS(10).reliable().durability_volatile();

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sub_qos,
      std::bind(&EgoCloudBridge::cloudCallback, this, std::placeholders::_1));
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);

    RCLCPP_WARN(get_logger(), "EGO cloud bridge: %s -> %s, target_frame=%s, voxel=%.2fm",
      input_topic_.c_str(), output_topic_.c_str(), target_frame_.c_str(), voxel_leaf_);
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!msg) return;

    const bool empty_cloud = (msg->width == 0 || msg->height == 0 || msg->data.empty());

    sensor_msgs::msg::PointCloud2 transformed;
    try {
      if (msg->header.frame_id.empty() || msg->header.frame_id == target_frame_) {
        transformed = *msg;
        transformed.header.frame_id = target_frame_;
      } else {
        geometry_msgs::msg::TransformStamped tf;
        try {
          tf = tf_buffer_.lookupTransform(
            target_frame_, msg->header.frame_id, rclcpp::Time(msg->header.stamp),
            rclcpp::Duration::from_seconds(exact_tf_timeout_sec_));
        } catch (const tf2::TransformException & exact_error) {
          if (!allow_latest_tf_fallback_) throw;
          tf = tf_buffer_.lookupTransform(target_frame_, msg->header.frame_id, tf2::TimePointZero);
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Exact TF unavailable (%s); using latest TF for EGO cloud",
            exact_error.what());
        }
        if (empty_cloud) {
          // No points need numerical transformation, but the successful TF lookup above
          // proves that the frame relationship is valid at this time. Preserve the
          // zero-point heartbeat and retag it in the target planning frame.
          transformed = *msg;
        } else {
          tf2::doTransform(*msg, transformed, tf);
        }
        transformed.header.stamp = msg->header.stamp;
        transformed.header.frame_id = target_frame_;
      }
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "EGO cloud TF failed: %s -> %s: %s",
        msg->header.frame_id.c_str(), target_frame_.c_str(), e.what());
      return;
    }

    if (empty_cloud) {
      pub_->publish(transformed);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "EGO cloud heartbeat: fresh frame with zero obstacle points -> %s",
        target_frame_.c_str());
      return;
    }

    if (voxel_leaf_ > 0.001) {
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::fromROSMsg(transformed, *cloud);
      if (!cloud->empty()) {
        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(cloud);
        const float leaf = static_cast<float>(voxel_leaf_);
        voxel.setLeafSize(leaf, leaf, leaf);
        voxel.filter(*filtered);
        sensor_msgs::msg::PointCloud2 out;
        pcl::toROSMsg(*filtered, out);
        out.header = transformed.header;
        pub_->publish(out);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "EGO cloud: input=%zu output=%zu", cloud->size(), filtered->size());
        return;
      }
    }

    pub_->publish(transformed);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  double voxel_leaf_{0.15};
  double exact_tf_timeout_sec_{0.03};
  bool allow_latest_tf_fallback_{true};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoCloudBridge>());
  rclcpp::shutdown();
  return 0;
}
