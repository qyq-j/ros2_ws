#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace
{

/* 全局路径插值点最大间距。 */
constexpr double INTERPOLATION_STEP = 1.0;

/* RViz方向箭头的路径间隔。 */
constexpr double ARROW_STEP = 5.0;

constexpr double PATH_LINE_WIDTH = 0.12;
constexpr double ENDPOINT_DIAMETER = 0.50;
constexpr double TEXT_HEIGHT = 0.50;

/*
 * Planning ENU -> 当前TF map
 *
 * 任务规划和局部规划使用：
 *   planning.x = East
 *   planning.y = North
 *   planning.z = Up
 *
 * 当前 odom_tf_publisher 在 RViz 的 map/odom 中使用：
 *   rviz_map.x = North
 *   rviz_map.y = -East
 *   rviz_map.z = Up
 *
 * 因此这里只对 RViz 专用输出进行：
 *   rviz_map.x = planning.y
 *   rviz_map.y = -planning.x
 *   rviz_map.z = planning.z
 *
 * /global_path 使用 canonical ego_map ENU；/global_path_rviz 仅用于 legacy map 显示。
 */
geometry_msgs::msg::Point planningEnuToRvizMap(
  double east,
  double north,
  double up)
{
  geometry_msgs::msg::Point point;
  point.x = north;
  point.y = -east;
  point.z = up;
  return point;
}

double distance3D(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double dz = b.z - a.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace


class GlobalPlanner : public rclcpp::Node
{
public:
  GlobalPlanner()
  : Node("global_planner")
  {
    const auto latched_qos = rclcpp::QoS(10)
      .reliable()
      .transient_local()
      .keep_last(10);

    mission_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/mission/waypoints_path",
      latched_qos,
      std::bind(
        &GlobalPlanner::missionCallback,
        this,
        std::placeholders::_1));

    /*
     * 控制专用路径：Planning ENU。
     * LocalPlanner继续订阅该话题。
     */
    control_path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/global_path",
      latched_qos);

    /*
     * RViz专用Path：已经转换到当前TF map数值坐标。
     * RViz中使用Path显示订阅该话题。
     */
    rviz_path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/global_path_rviz",
      latched_qos);

    /*
     * RViz辅助标记：路径线、起终点、方向箭头和航点编号。
     */
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/global_path_markers",
      latched_qos);

    publish_timer_ = create_wall_timer(
      100ms,
      std::bind(&GlobalPlanner::publishTimer, this));

    RCLCPP_INFO(get_logger(), "Global Planner Started");
    RCLCPP_INFO(
      get_logger(),
      "Control path : /global_path (Planning ENU: East, North, Up)");
    RCLCPP_INFO(
      get_logger(),
      "RViz path    : /global_path_rviz (map: North, -East, Up)");
    RCLCPP_INFO(
      get_logger(),
      "RViz markers : /global_path_markers");
  }

private:
  void missionCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (!msg || msg->poses.size() < 2) {
      RCLCPP_WARN(get_logger(), "Mission path requires at least two waypoints.");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (sameWaypointGeometry(msg->poses, mission_waypoints_)) {
      return;
    }

    mission_waypoints_ = msg->poses;
    control_path_ = buildControlPath(mission_waypoints_);
    rviz_path_ = buildRvizPath(control_path_);

    RCLCPP_INFO(
      get_logger(),
      "Global path rebuilt: %zu waypoints -> %zu interpolated points",
      mission_waypoints_.size(),
      control_path_.poses.size());
  }

  bool sameWaypointGeometry(
    const std::vector<geometry_msgs::msg::PoseStamped> & first,
    const std::vector<geometry_msgs::msg::PoseStamped> & second) const
  {
    if (first.size() != second.size()) {
      return false;
    }

    constexpr double EPSILON = 1e-4;

    for (std::size_t i = 0; i < first.size(); ++i) {
      const auto & a = first[i].pose.position;
      const auto & b = second[i].pose.position;

      if (
        std::fabs(a.x - b.x) > EPSILON ||
        std::fabs(a.y - b.y) > EPSILON ||
        std::fabs(a.z - b.z) > EPSILON)
      {
        return false;
      }
    }

    return true;
  }

  nav_msgs::msg::Path buildControlPath(
    const std::vector<geometry_msgs::msg::PoseStamped> & waypoints) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "ego_map";

    if (waypoints.empty()) {
      return path;
    }

    geometry_msgs::msg::PoseStamped first_pose;
    first_pose.header.frame_id = "ego_map";
    first_pose.pose.position = waypoints.front().pose.position;
    first_pose.pose.orientation.w = 1.0;
    path.poses.push_back(first_pose);

    for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
      const auto & start = waypoints[i].pose.position;
      const auto & goal = waypoints[i + 1].pose.position;

      const double segment_length = distance3D(start, goal);
      const int steps = std::max(
        1,
        static_cast<int>(std::ceil(segment_length / INTERPOLATION_STEP)));

      for (int step = 1; step <= steps; ++step) {
        const double ratio =
          static_cast<double>(step) / static_cast<double>(steps);

        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "ego_map";
        pose.pose.position.x = start.x + (goal.x - start.x) * ratio;
        pose.pose.position.y = start.y + (goal.y - start.y) * ratio;
        pose.pose.position.z = start.z + (goal.z - start.z) * ratio;
        pose.pose.orientation.w = 1.0;
        path.poses.push_back(pose);
      }
    }

    return path;
  }

  nav_msgs::msg::Path buildRvizPath(
    const nav_msgs::msg::Path & control_path) const
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.poses.reserve(control_path.poses.size());

    for (const auto & control_pose : control_path.poses) {
      geometry_msgs::msg::PoseStamped rviz_pose;
      rviz_pose.header.frame_id = "map";
      rviz_pose.pose.position = planningEnuToRvizMap(
        control_pose.pose.position.x,
        control_pose.pose.position.y,
        control_pose.pose.position.z);
      rviz_pose.pose.orientation.w = 1.0;
      path.poses.push_back(rviz_pose);
    }

    return path;
  }

  visualization_msgs::msg::Marker makeMarker(
    const std::string & marker_namespace,
    int marker_id,
    int marker_type,
    const rclcpp::Time & stamp) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = stamp;
    marker.ns = marker_namespace;
    marker.id = marker_id;
    marker.type = marker_type;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  visualization_msgs::msg::MarkerArray buildMarkerArray(
    const rclcpp::Time & stamp) const
  {
    visualization_msgs::msg::MarkerArray marker_array;

    /* 清理上一条任务中可能遗留的多余箭头或标签。 */
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = "map";
    clear_marker.header.stamp = stamp;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear_marker);

    if (rviz_path_.poses.empty()) {
      return marker_array;
    }

    /* 蓝色全局路径线。 */
    auto line_marker = makeMarker(
      "global_path_line",
      0,
      visualization_msgs::msg::Marker::LINE_STRIP,
      stamp);

    line_marker.scale.x = PATH_LINE_WIDTH;
    line_marker.color.r = 0.05F;
    line_marker.color.g = 0.35F;
    line_marker.color.b = 1.00F;
    line_marker.color.a = 1.00F;

    for (const auto & pose : rviz_path_.poses) {
      line_marker.points.push_back(pose.pose.position);
    }
    marker_array.markers.push_back(line_marker);

    /* 起点：绿色；终点：红色。 */
    auto start_marker = makeMarker(
      "global_path_endpoints",
      0,
      visualization_msgs::msg::Marker::SPHERE,
      stamp);
    start_marker.pose.position = rviz_path_.poses.front().pose.position;
    start_marker.scale.x = ENDPOINT_DIAMETER;
    start_marker.scale.y = ENDPOINT_DIAMETER;
    start_marker.scale.z = ENDPOINT_DIAMETER;
    start_marker.color.r = 0.0F;
    start_marker.color.g = 1.0F;
    start_marker.color.b = 0.0F;
    start_marker.color.a = 1.0F;
    marker_array.markers.push_back(start_marker);

    auto end_marker = makeMarker(
      "global_path_endpoints",
      1,
      visualization_msgs::msg::Marker::SPHERE,
      stamp);
    end_marker.pose.position = rviz_path_.poses.back().pose.position;
    end_marker.scale.x = ENDPOINT_DIAMETER;
    end_marker.scale.y = ENDPOINT_DIAMETER;
    end_marker.scale.z = ENDPOINT_DIAMETER;
    end_marker.color.r = 1.0F;
    end_marker.color.g = 0.0F;
    end_marker.color.b = 0.0F;
    end_marker.color.a = 1.0F;
    marker_array.markers.push_back(end_marker);

    /* 青色方向箭头。 */
    double distance_since_arrow = 0.0;
    int arrow_id = 0;

    for (std::size_t i = 1; i < rviz_path_.poses.size(); ++i) {
      const auto & start = rviz_path_.poses[i - 1].pose.position;
      const auto & goal = rviz_path_.poses[i].pose.position;
      distance_since_arrow += distance3D(start, goal);

      if (distance_since_arrow < ARROW_STEP) {
        continue;
      }

      distance_since_arrow = 0.0;

      auto arrow_marker = makeMarker(
        "global_path_direction",
        arrow_id++,
        visualization_msgs::msg::Marker::ARROW,
        stamp);
      arrow_marker.points.push_back(start);
      arrow_marker.points.push_back(goal);
      arrow_marker.scale.x = 0.15;
      arrow_marker.scale.y = 0.30;
      arrow_marker.scale.z = 0.35;
      arrow_marker.color.r = 0.0F;
      arrow_marker.color.g = 1.0F;
      arrow_marker.color.b = 1.0F;
      arrow_marker.color.a = 0.90F;
      marker_array.markers.push_back(arrow_marker);
    }

    /* 原始任务航点编号。 */
    for (std::size_t i = 0; i < mission_waypoints_.size(); ++i) {
      const auto & waypoint = mission_waypoints_[i].pose.position;

      auto text_marker = makeMarker(
        "global_waypoint_labels",
        static_cast<int>(i),
        visualization_msgs::msg::Marker::TEXT_VIEW_FACING,
        stamp);

      text_marker.pose.position = planningEnuToRvizMap(
        waypoint.x,
        waypoint.y,
        waypoint.z);
      text_marker.pose.position.z += 0.8;
      text_marker.scale.z = TEXT_HEIGHT;
      text_marker.color.r = 1.0F;
      text_marker.color.g = 1.0F;
      text_marker.color.b = 0.0F;
      text_marker.color.a = 1.0F;
      text_marker.text = "WP" + std::to_string(i);
      marker_array.markers.push_back(text_marker);
    }

    return marker_array;
  }

  void stampPath(nav_msgs::msg::Path & path, const rclcpp::Time & stamp) const
  {
    path.header.stamp = stamp;
    path.header.frame_id = "map";

    for (auto & pose : path.poses) {
      pose.header = path.header;
      pose.pose.orientation.w = 1.0;
    }
  }

  void publishTimer()
  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (control_path_.poses.empty() || rviz_path_.poses.empty()) {
      return;
    }

    const rclcpp::Time stamp = now();
    stampPath(control_path_, stamp);
    stampPath(rviz_path_, stamp);

    control_path_pub_->publish(control_path_);
    rviz_path_pub_->publish(rviz_path_);
    marker_pub_->publish(buildMarkerArray(stamp));
  }

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr mission_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr control_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr rviz_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;

  std::vector<geometry_msgs::msg::PoseStamped> mission_waypoints_;
  nav_msgs::msg::Path control_path_;
  nav_msgs::msg::Path rviz_path_;
  std::mutex mutex_;
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalPlanner>());
  rclcpp::shutdown();
  return 0;
}