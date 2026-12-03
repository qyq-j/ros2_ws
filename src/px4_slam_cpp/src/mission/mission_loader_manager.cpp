#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

#include "px4_slam_cpp/px4_v117_topics.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <fstream>
#include <vector>
#include <cmath>
#include <limits>
#include <sstream>
#include <algorithm>

#include <nlohmann/json.hpp>

using json = nlohmann::json;
using namespace std::chrono_literals;

class MissionLoader : public rclcpp::Node
{
public:
  MissionLoader()
  : Node("mission_loader")
  {
    auto transient_qos = rclcpp::QoS(10)
      .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE)
      .durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL)
      .history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);

    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/mission/waypoints_markers", transient_qos);

    markers_rviz_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/mission/waypoints_markers_rviz", transient_qos);

    order_pub_ = create_publisher<std_msgs::msg::String>(
      "/mission/waypoints_order", transient_qos);

    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/mission/waypoints_path", transient_qos);

    path_rviz_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/mission/waypoints_rviz", transient_qos);

    const std::string px4_namespace =
      declare_parameter<std::string>("px4_namespace", "");
    const std::string vehicle_local_position_topic =
      px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleLocalPosition>(
        px4_namespace, "/fmu/out/vehicle_local_position");

    local_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      vehicle_local_position_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&MissionLoader::localCallback, this, std::placeholders::_1));

    const std::string default_mission_file =
      ament_index_cpp::get_package_share_directory("px4_slam_cpp") +
      "/mission_file/mission.json";
    mission_file_path_ = declare_parameter<std::string>(
      "mission_file", default_mission_file);

    RCLCPP_INFO(
      get_logger(),
      "PX4 v1.17 position topic: %s | mission: %s",
      vehicle_local_position_topic.c_str(),
      mission_file_path_.c_str());

    load_timer_ = create_wall_timer(
      2s,
      std::bind(&MissionLoader::loadMission, this));

    order_timer_ = create_wall_timer(
      100ms,
      std::bind(&MissionLoader::republishOrder, this));
  }

private:
  struct GPSPoint
  {
    double lat;
    double lon;
    double alt;
  };

  struct NEDPoint
  {
    double north;
    double east;
    double down;
  };

  NEDPoint gpsToNED(const GPSPoint& g)
  {
    const double R = 6378137.0;
    double lat0 = ref_lat_ * M_PI / 180.0;
    double lon0 = ref_lon_ * M_PI / 180.0;
    double lat  = g.lat * M_PI / 180.0;
    double lon  = g.lon * M_PI / 180.0;

    double dlon = lon - lon0;
    double sin_lat0 = sin(lat0), cos_lat0 = cos(lat0);
    double sin_lat  = sin(lat),  cos_lat  = cos(lat);

    double arg = sin_lat0 * sin_lat +
                 cos_lat0 * cos_lat * cos(dlon);
    arg = std::clamp(arg, -1.0, 1.0);
    double c = acos(arg);

    NEDPoint ned{0, 0, ref_alt_ - g.alt};
    if (c != 0.0)
    {
      double k = c / sin(c);
      ned.north = k * (cos_lat0 * sin_lat -
                       sin_lat0 * cos_lat * cos(dlon)) * R;
      ned.east  = k * (cos_lat * sin(dlon)) * R;
    }
    return ned;
  }

  // Canonical planning frame ego_map (ENU): x=East, y=North, z=Up
  void nedToEnu(double north, double east, double down,
                double& mx, double& my, double& mz) const
  {
    mx =  east;
    my =  north;
    mz = -down;
  }

  // ✅ RViz：向右转 90°
  void enuToRviz(double ex, double ey, double ez,
                 double& rx, double& ry, double& rz) const
  {
    rx =  ey;    // East  → RViz x
    ry = -ex;    // -North → RViz y
    rz =  ez;    // Up
  }

  void localCallback(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
  {
    if (!ref_ready_ && msg->xy_global)
    {
      ref_lat_ = msg->ref_lat;
      ref_lon_ = msg->ref_lon;
      ref_alt_ = msg->ref_alt;
      ref_ready_ = true;

      drone_ned_.x = msg->x;
      drone_ned_.y = msg->y;
      drone_ned_.z = msg->z;

      RCLCPP_INFO(get_logger(),
        "REF SET: lat=%.9f lon=%.9f alt=%.3f",
        ref_lat_, ref_lon_, ref_alt_);
    }
  }

  void loadMission()
  {
    if (!ref_ready_ || mission_loaded_)
      return;

    std::ifstream file(mission_file_path_);
    if (!file.is_open())
    {
      RCLCPP_WARN(get_logger(), "Waiting for mission file: %s", mission_file_path_.c_str());
      return;
    }

    json j;
    file >> j;

    std::vector<GPSPoint> gps_list;
    for (auto& wp : j["waypoints"])
      gps_list.push_back({wp["lat"], wp["lon"], wp["alt"]});

    ned_points_.clear();
    for (auto& g : gps_list)
      ned_points_.push_back(gpsToNED(g));

    mission_loaded_ = true;
    RCLCPP_INFO(get_logger(),
      "Mission loaded: %zu waypoints", ned_points_.size());

    planTSP();
    publishMarkers();
    publishMarkersRviz();
  }

  void planTSP()
  {
    if (ned_points_.empty()) return;

    std::vector<bool> visited(ned_points_.size(), false);
    std::vector<int> order;

    size_t cur = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < ned_points_.size(); i++)
    {
      double d = dist(drone_ned_.x, drone_ned_.y, drone_ned_.z,
                      ned_points_[i].north, ned_points_[i].east, ned_points_[i].down);
      if (d < best) { best = d; cur = i; }
    }

    order.push_back(cur);
    visited[cur] = true;

    for (size_t i = 1; i < ned_points_.size(); i++)
    {
      best = std::numeric_limits<double>::max();
      int next = -1;
      for (size_t j = 0; j < ned_points_.size(); j++)
      {
        if (visited[j]) continue;
        double d = dist(ned_points_[cur].north, ned_points_[cur].east, ned_points_[cur].down,
                        ned_points_[j].north, ned_points_[j].east, ned_points_[j].down);
        if (d < best) { best = d; next = j; }
      }
      if (next == -1) break;
      cur = next;
      visited[cur] = true;
      order.push_back(cur);
    }

    order.push_back(-1);

    publishOrder(order);
    publishPath(order);
    publishPathRviz(order);
  }

  void buildAndCacheOrder(const std::vector<int>& order)
  {
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < order.size(); i++)
    {
      if (order[i] == -1)
        oss << "{\"ned_n\":0,\"ned_e\":0,\"ned_d\":0}";
      else
      {
        auto& wp = ned_points_[order[i]];
        oss << "{\"ned_n\":" << wp.north
            << ",\"ned_e\":" << wp.east
            << ",\"ned_d\":" << wp.down << "}";
      }
      if (i + 1 < order.size()) oss << ",";
    }
    oss << "]";
    cached_order_json_ = oss.str();
  }

  void publishOrder(const std::vector<int>& order)
  {
    buildAndCacheOrder(order);
    std_msgs::msg::String msg;
    msg.data = cached_order_json_;
    order_pub_->publish(msg);
  }

  void republishOrder()
  {
    if (cached_order_json_.empty()) return;
    std_msgs::msg::String msg;
    msg.data = cached_order_json_;
    order_pub_->publish(msg);
  }

  // ===== Canonical EGO ENU Path =====
  void publishPath(const std::vector<int>& order)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = "ego_map";

    {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      double mx, my, mz;
      nedToEnu(drone_ned_.x, drone_ned_.y, drone_ned_.z, mx, my, mz);
      ps.pose.position.x = mx;
      ps.pose.position.y = my;
      ps.pose.position.z = mz;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }

    for (auto idx : order)
    {
      NEDPoint wp = (idx == -1) ? NEDPoint{0, 0, 0} : ned_points_[idx];
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      double mx, my, mz;
      nedToEnu(wp.north, wp.east, wp.down, mx, my, mz);
      ps.pose.position.x = mx;
      ps.pose.position.y = my;
      ps.pose.position.z = mz;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }

    path_pub_->publish(path);
  }

  // ✅ RViz Path（右转 90°）
  void publishPathRviz(const std::vector<int>& order)
  {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = "map";

    {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      double ex, ey, ez;
      nedToEnu(drone_ned_.x, drone_ned_.y, drone_ned_.z, ex, ey, ez);
      enuToRviz(ex, ey, ez, ps.pose.position.x, ps.pose.position.y, ps.pose.position.z);
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }

    for (auto idx : order)
    {
      NEDPoint wp = (idx == -1) ? NEDPoint{0, 0, 0} : ned_points_[idx];
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      double ex, ey, ez;
      nedToEnu(wp.north, wp.east, wp.down, ex, ey, ez);
      enuToRviz(ex, ey, ez, ps.pose.position.x, ps.pose.position.y, ps.pose.position.z);
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }

    path_rviz_pub_->publish(path);
  }

  // ===== ENU Markers =====
  void publishMarkers()
  {
    visualization_msgs::msg::MarkerArray ma;
    for (size_t i = 0; i < ned_points_.size(); i++)
    {
      auto& ned = ned_points_[i];
      double mx, my, mz;
      nedToEnu(ned.north, ned.east, ned.down, mx, my, mz);

      visualization_msgs::msg::Marker sphere;
      sphere.header.frame_id = "ego_map";
      sphere.header.stamp = now();
      sphere.ns = "mission_waypoints";
      sphere.id = i;
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position.x = mx;
      sphere.pose.position.y = my;
      sphere.pose.position.z = mz;
      sphere.scale.x = 0.3;
      sphere.scale.y = 0.3;
      sphere.scale.z = 0.3;
      sphere.color.r = 0.0f;
      sphere.color.g = 1.0f;
      sphere.color.b = 0.0f;
      sphere.color.a = 0.9f;
      ma.markers.push_back(sphere);

      visualization_msgs::msg::Marker text;
      text.header.frame_id = "ego_map";
      text.header.stamp = now();
      text.ns = "mission_labels";
      text.id = i;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = mx;
      text.pose.position.y = my;
      text.pose.position.z = mz + 0.15;
      text.scale.z = 0.15;
      text.color.r = 1.0f;
      text.color.g = 1.0f;
      text.color.b = 1.0f;
      text.text = "WP" + std::to_string(i);
      ma.markers.push_back(text);
    }
    marker_pub_->publish(ma);
  }

  // ✅ RViz Markers（右转 90°）
  void publishMarkersRviz()
  {
    visualization_msgs::msg::MarkerArray ma;
    for (size_t i = 0; i < ned_points_.size(); i++)
    {
      auto& ned = ned_points_[i];
      double ex, ey, ez;
      nedToEnu(ned.north, ned.east, ned.down, ex, ey, ez);

      double rx, ry, rz;
      enuToRviz(ex, ey, ez, rx, ry, rz);

      visualization_msgs::msg::Marker sphere;
      sphere.header.frame_id = "map";
      sphere.header.stamp = now();
      sphere.ns = "mission_waypoints_rviz";
      sphere.id = i;
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position.x = rx;
      sphere.pose.position.y = ry;
      sphere.pose.position.z = rz;
      sphere.scale.x = 0.3;
      sphere.scale.y = 0.3;
      sphere.scale.z = 0.3;
      sphere.color.r = 0.0f;
      sphere.color.g = 1.0f;
      sphere.color.b = 0.0f;
      sphere.color.a = 0.9f;
      ma.markers.push_back(sphere);

      visualization_msgs::msg::Marker text;
      text.header.frame_id = "map";
      text.header.stamp = now();
      text.ns = "mission_labels_rviz";
      text.id = i;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = rx;
      text.pose.position.y = ry;
      text.pose.position.z = rz + 0.15;
      text.scale.z = 0.15;
      text.color.r = 1.0f;
      text.color.g = 1.0f;
      text.color.b = 1.0f;
      text.text = "WP" + std::to_string(i);
      ma.markers.push_back(text);
    }
    markers_rviz_pub_->publish(ma);
  }

  double dist(double x1, double y1, double z1,
              double x2, double y2, double z2) const
  {
    return std::sqrt((x1-x2)*(x1-x2) +
                     (y1-y2)*(y1-y2) +
                     (z1-z2)*(z1-z2));
  }

private:
  double ref_lat_{0}, ref_lon_{0}, ref_alt_{0};
  bool ref_ready_ = false;
  geometry_msgs::msg::Point drone_ned_{};

  std::vector<NEDPoint> ned_points_;
  bool mission_loaded_ = false;
  std::string cached_order_json_;
  std::string mission_file_path_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_rviz_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr order_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_rviz_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_sub_;
  rclcpp::TimerBase::SharedPtr load_timer_;
  rclcpp::TimerBase::SharedPtr order_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionLoader>());
  rclcpp::shutdown();
  return 0;
}