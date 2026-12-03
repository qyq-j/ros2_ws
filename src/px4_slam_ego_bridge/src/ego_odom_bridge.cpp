#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class EgoOdomBridge : public rclcpp::Node
{
public:
  EgoOdomBridge() : Node("ego_odom_bridge")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/odom");
    output_topic_ = declare_parameter<std::string>("output_topic", "/ego/odom");
    frame_id_ = declare_parameter<std::string>("frame_id", "ego_map");

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    pub_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, qos);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic_, qos,
      std::bind(&EgoOdomBridge::callback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
      "EGO odom bridge: %s -> %s | legacy map (N,-E,U) -> EGO ENU (E,N,U)",
      input_topic_.c_str(), output_topic_.c_str());
  }

private:
#ifdef EGO_REFERENCE_REGRESSION
  friend class ReferencePipelineRegression;
#endif
  void callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg) return;

    pub_->publish(convert(*msg));
  }

  nav_msgs::msg::Odometry convert(const nav_msgs::msg::Odometry &input) const
  {
    const auto *msg=&input;
    nav_msgs::msg::Odometry out = *msg;
    out.header.frame_id = frame_id_;
    out.child_frame_id = "base_link";

    // Existing project /odom convention is (North, -East, Up).
    // EGO and mission waypoints use canonical ENU (East, North, Up).
    out.pose.pose.position.x = -msg->pose.pose.position.y;  // East
    out.pose.pose.position.y =  msg->pose.pose.position.x;  // North
    out.pose.pose.position.z =  msg->pose.pose.position.z;  // Up

    out.twist.twist.linear.x = -msg->twist.twist.linear.y;
    out.twist.twist.linear.y =  msg->twist.twist.linear.x;
    out.twist.twist.linear.z =  msg->twist.twist.linear.z;

    // Rotate world frame +90deg around Z: q_ego_body = q_ego_map * q_map_body.
    tf2::Quaternion q_map_body;
    tf2::fromMsg(msg->pose.pose.orientation, q_map_body);
    tf2::Quaternion q_ego_map;
    q_ego_map.setRPY(0.0, 0.0, 1.57079632679489661923);
    tf2::Quaternion q_ego_body = q_ego_map * q_map_body;
    q_ego_body.normalize();
    out.pose.pose.orientation = tf2::toMsg(q_ego_body);

    // Rotate angular velocity vector as well.
    out.twist.twist.angular.x = -msg->twist.twist.angular.y;
    out.twist.twist.angular.y =  msg->twist.twist.angular.x;
    out.twist.twist.angular.z =  msg->twist.twist.angular.z;

    // Both pose error vectors are expressed in world axes. Preserve all
    // cross terms under the same NWU -> ENU rotation used by the pose.
    // The legacy velocity interface also uses world axes.
    constexpr int index[6]={1,0,2,4,3,5};
    constexpr double sign[6]={-1,1,1,-1,1,1};
    for(int row=0;row<6;++row)for(int col=0;col<6;++col) {
      out.pose.covariance[row*6+col]=sign[row]*sign[col]*msg->pose.covariance[index[row]*6+index[col]];
      out.twist.covariance[row*6+col]=sign[row]*sign[col]*msg->twist.covariance[index[row]*6+index[col]];
    }

    return out;
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string frame_id_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoOdomBridge>());
  rclcpp::shutdown();
  return 0;
}
