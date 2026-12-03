#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include <cmath>
#include <memory>
#include <string>

class EgoGoalBridge : public rclcpp::Node
{
public:
  EgoGoalBridge() : Node("ego_goal_bridge")
  {
    input_goal_topic_ = declare_parameter<std::string>("input_goal_topic", "/mission/active_waypoint");
    output_goal_topic_ = declare_parameter<std::string>("output_goal_topic", "/goal_pose");
    frame_id_ = declare_parameter<std::string>("frame_id", "ego_map");
    goal_change_threshold_ = declare_parameter<double>("goal_change_threshold", 0.05);

    auto latched = rclcpp::QoS(1).reliable().transient_local();
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(output_goal_topic_, latched);

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      input_goal_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&EgoGoalBridge::goalCallback, this, std::placeholders::_1));
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/ego/enabled", latched,
      std::bind(&EgoGoalBridge::enableCallback, this, std::placeholders::_1));
    goal_retry_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/ego/goal_retry", rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::Empty::ConstSharedPtr) {
        // Replay the same goal only while every existing hold/flight gate is open.
        if (enabled_ && !hold_ && !landing_ && have_goal_) {
          force_republish_ = true;
          maybePublish();
        }
      });
    hold_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/mission/inspection_hold", rclcpp::QoS(10).reliable(),
      std::bind(&EgoGoalBridge::holdCallback, this, std::placeholders::_1));
    landing_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/mission/landing_active", latched,
      std::bind(&EgoGoalBridge::landingCallback, this, std::placeholders::_1));

    RCLCPP_WARN(get_logger(), "EGO goal bridge: %s -> %s, gated by /ego/enabled",
      input_goal_topic_.c_str(), output_goal_topic_.c_str());
  }

private:
  static double distance(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
  {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!msg) return;
    const bool changed = !have_goal_ || distance(msg->pose.position, latest_goal_.pose.position) > goal_change_threshold_;
    if (!msg->header.frame_id.empty() && msg->header.frame_id != frame_id_) {
      RCLCPP_ERROR(get_logger(),
        "Reject goal in frame '%s': expected canonical planning frame '%s'. Do not relabel coordinates without TF.",
        msg->header.frame_id.c_str(), frame_id_.c_str());
      return;
    }
    latest_goal_ = *msg;
    latest_goal_.header.frame_id = frame_id_;
    latest_goal_.pose.orientation.x = 0.0;
    latest_goal_.pose.orientation.y = 0.0;
    latest_goal_.pose.orientation.z = 0.0;
    latest_goal_.pose.orientation.w = 1.0;
    have_goal_ = true;
    if (changed) force_republish_ = true;
    maybePublish();
  }

  void enableCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool previous = enabled_;
    enabled_ = msg && msg->data;
    if (enabled_ && !previous) force_republish_ = true;
    maybePublish();
  }

  void holdCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool previous = hold_;
    hold_ = msg && msg->data;
    // Republish only on the HOLD -> RUN transition. mission_waypoint_supervisor
    // publishes hold=false periodically; treating every false message as a new
    // trigger caused /goal_pose to be republished at ~20 Hz and forced EGO to
    // replan continuously.
    if (previous && !hold_) force_republish_ = true;
    maybePublish();
  }

  void landingCallback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    landing_ = msg && msg->data;
  }

  void maybePublish()
  {
    if (!enabled_ || hold_ || landing_ || !have_goal_) return;
    if (!force_republish_) return;
    latest_goal_.header.stamp = now();
    goal_pub_->publish(latest_goal_);
    force_republish_ = false;
    RCLCPP_WARN(get_logger(), "EGO GOAL -> ego_map/ENU(%.2f, %.2f, %.2f)",
      latest_goal_.pose.position.x,
      latest_goal_.pose.position.y,
      latest_goal_.pose.position.z);
  }

  std::string input_goal_topic_;
  std::string output_goal_topic_;
  std::string frame_id_;
  double goal_change_threshold_{0.05};
  bool enabled_{false};
  bool hold_{false};
  bool landing_{false};
  bool have_goal_{false};
  bool force_republish_{false};
  geometry_msgs::msg::PoseStamped latest_goal_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr goal_retry_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr landing_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoGoalBridge>());
  rclcpp::shutdown();
  return 0;
}
