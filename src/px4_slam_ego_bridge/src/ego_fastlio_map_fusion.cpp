#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <limits>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_slam_ego_bridge/map_input_freshness.hpp>
#include <px4_slam_ego_bridge/history_visibility.hpp>
#include <traj_utils/msg/bspline.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

using namespace std::chrono_literals;

class EgoFastlioMapFusion : public rclcpp::Node
{
#ifdef FASTLIO_FUSION_REGRESSION
  friend class FusionRegression;
#endif
public:
  EgoFastlioMapFusion()
  : Node("ego_fastlio_map_fusion"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    history_topic_ = declare_parameter<std::string>("history_topic", "/Laser_map");
    live_topic_ = declare_parameter<std::string>("live_topic", "/merged_pointcloud");
    visibility_topic_=declare_parameter<std::string>("visibility_topic","/rplidar_ros/out");
    declare_parameter<bool>("history_confidence_enabled",true);
    declare_parameter<double>("history_confidence_voxel",.30);
    declare_parameter<double>("history_free_margin",.70);
    declare_parameter<int>("history_free_observations",3);
    visibility_config_.min_range=declare_parameter<double>("visibility_min_range",1.0);
    visibility_config_.max_range=declare_parameter<double>("visibility_max_range",30.0);
    if(!std::isfinite(visibility_config_.min_range)||!std::isfinite(visibility_config_.max_range)||
       visibility_config_.min_range<.2||visibility_config_.max_range<=visibility_config_.min_range+1.)
      throw std::invalid_argument("Invalid visibility sensor range");
    confidence_parameters_=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &params) {
      auto c=visibility_config_;c.voxel=get_parameter("history_confidence_voxel").as_double();
      c.free_margin=get_parameter("history_free_margin").as_double();c.observations=get_parameter("history_free_observations").as_int();
      rcl_interfaces::msg::SetParametersResult result;result.successful=true;
      for(const auto &p:params) {
        const auto &n=p.get_name();
        if(n=="history_confidence_enabled"&&p.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL)result.successful=false;
        if(n=="history_confidence_voxel"||n=="history_free_margin") {
          if(p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE)result.successful=false;
          else if(n=="history_confidence_voxel")c.voxel=p.as_double();else c.free_margin=p.as_double();
        }
        if(n=="history_free_observations") {
          if(p.get_type()!=rclcpp::ParameterType::PARAMETER_INTEGER)result.successful=false;else c.observations=p.as_int();
        }
        // Sensor topic/range are launch-time settings; silently accepting an
        // inactive runtime change would misrepresent the clearing geometry.
        if(n=="visibility_topic"||n=="visibility_min_range"||n=="visibility_max_range")result.successful=false;
      }
      result.successful=result.successful&&px4_slam_ego_bridge::HistoryVisibility::valid(c);
      if(!result.successful)result.reason="Confidence: voxel 0.15..0.6, free margin 0.5..2.0, observations 3..20; visibility topic/range require restart";
      return result;
    });
    if(!refreshConfidenceConfig())throw std::invalid_argument("Invalid history confidence parameters");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/ego/odom");
    trajectory_topic_ = declare_parameter<std::string>("trajectory_topic", "/drone_0_planning/bspline");
    goal_topic_ = declare_parameter<std::string>("goal_topic", "/mission/active_waypoint");
    output_topic_ = declare_parameter<std::string>("output_topic", "/ego/cloud_map");
    mode_topic_ = declare_parameter<std::string>("mode_topic", "/ego/map_source_mode");
    status_topic_ = declare_parameter<std::string>("status_topic", "/ego/map_source_status");
    planning_ready_topic_ = declare_parameter<std::string>("planning_ready_topic", "/ego/planning_inputs_ready");
    corridor_path_topic_ = declare_parameter<std::string>("corridor_path_topic", "/ego/map_corridor_path");
    target_frame_ = declare_parameter<std::string>("target_frame", "ego_map");
    mode_ = normalizeMode(declare_parameter<std::string>("fusion_mode", "hybrid"));
    require_history_at_start_=declare_parameter<bool>("require_history_at_start",false);
    require_tracking_status_=declare_parameter<bool>("require_tracking_status",false);
    require_reference_alignment_=declare_parameter<bool>("require_reference_alignment",false);
    tracking_status_topic_=declare_parameter<std::string>("tracking_status_topic","/fastlio/tracking_status");

    // Hard local bounds. These are only a compute/memory guard; when corridor mode is
    // enabled, points must ALSO lie in the trajectory corridor or UAV safety bubble.
    roi_xy_ = declare_parameter<double>("roi_xy", 35.0);
    roi_z_ = declare_parameter<double>("roi_z", 20.0);
    forward_bias_m_ = declare_parameter<double>("forward_bias_m", 0.0);
    bounds_topic_=declare_parameter<std::string>("bounds_topic","/ego/local_map_bounds");
    if(!validWindow(roi_xy_,roi_z_,forward_bias_m_))throw std::invalid_argument("Invalid local map window: xy 12..35 m, z 6..25 m, bias 0..min(12,xy-12) m");
    window_parameters_=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &params) {
      double xy=get_parameter("roi_xy").as_double(),z=get_parameter("roi_z").as_double(),bias=get_parameter("forward_bias_m").as_double();
      rcl_interfaces::msg::SetParametersResult result;result.successful=true;
      for(const auto &p:params) {
        if(p.get_name()!="roi_xy"&&p.get_name()!="roi_z"&&p.get_name()!="forward_bias_m")continue;
        if(p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE) {result.successful=false;result.reason="Window values must be doubles (e.g. 24.0)";return result;}
        if(p.get_name()=="roi_xy")xy=p.as_double();
        if(p.get_name()=="roi_z")z=p.as_double();
        if(p.get_name()=="forward_bias_m")bias=p.as_double();
      }
      result.successful=validWindow(xy,z,bias);
      if(!result.successful)result.reason="Require xy 12..35 m, z 6..25 m, bias 0..min(12,xy-12) m; retain a 10 m surrounding bubble";
      return result; // Apply only committed parameter values on the next publish.
    });
    history_voxel_ = declare_parameter<double>("history_voxel_leaf", 0.25);
    live_voxel_ = declare_parameter<double>("live_voxel_leaf", 0.15);
    output_voxel_ = declare_parameter<double>("output_voxel_leaf", 0.20);
    history_cache_margin_ = declare_parameter<double>("history_cache_margin", 8.0);
    publish_rate_hz_ = std::max(1.0, declare_parameter<double>("publish_rate_hz", 20.0));
    // Free-space evidence is conservative. Cap costly ray processing separately
    // from the live, safety-critical obstacle-map publish frequency.
    visibility_min_interval_s_ = std::clamp(
        declare_parameter<double>("visibility_min_interval_s", 0.5), 0.2, 5.0);
    live_timeout_sec_ = std::max(0.01, declare_parameter<double>("live_timeout_sec", 0.50));
    odom_timeout_sec_ = std::max(0.01, declare_parameter<double>("odom_timeout_sec", 1.0));
    history_timeout_sec_ = std::max(0.01, declare_parameter<double>("history_timeout_sec", 2.0));
    exact_tf_timeout_sec_ = declare_parameter<double>("exact_tf_timeout_sec", 0.03);
    allow_latest_tf_fallback_ = declare_parameter<bool>("allow_latest_tf_fallback", true);
    publish_empty_if_live_fresh_ = declare_parameter<bool>("publish_empty_if_live_fresh", true);

    // EGO-style local planning corridor. The full FAST-LIO map is retained by FAST-LIO,
    // but only obstacles relevant to the current local trajectory are sent to EGO.
    corridor_enabled_ = declare_parameter<bool>("corridor_enabled", true);
    preserve_live_context_ = declare_parameter<bool>("preserve_live_context", true);
    corridor_forward_m_ = std::max(1.0, declare_parameter<double>("corridor_forward_m", 28.0));
    corridor_backward_m_ = std::max(0.0, declare_parameter<double>("corridor_backward_m", 4.0));
    corridor_radius_xy_ = std::max(0.2, declare_parameter<double>("corridor_radius_xy", 6.0));
    corridor_radius_z_ = std::max(0.2, declare_parameter<double>("corridor_radius_z", 4.0));
    safety_bubble_xy_ = std::max(0.2, declare_parameter<double>("safety_bubble_xy", 10.0));
    safety_bubble_z_ = std::max(0.2, declare_parameter<double>("safety_bubble_z", 5.0));
    trajectory_sample_spacing_ = std::max(0.10, declare_parameter<double>("trajectory_sample_spacing", 0.50));
    trajectory_sample_dt_ = std::max(0.01, declare_parameter<double>("trajectory_sample_dt", 0.05));
    use_goal_fallback_ = declare_parameter<bool>("use_goal_fallback", true);
    goal_change_reset_m_ = std::max(0.01, declare_parameter<double>("goal_change_reset_m", 0.25));

    if (corridor_forward_m_ + corridor_radius_xy_ > roi_xy_) {
      RCLCPP_WARN(get_logger(),
        "corridor_forward_m + corridor_radius_xy = %.1f m exceeds roi_xy %.1f m; hard ROI may truncate the forward corridor",
        corridor_forward_m_ + corridor_radius_xy_, roi_xy_);
    }

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto map_qos = rclcpp::QoS(2).reliable().durability_volatile();

    history_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      history_topic_, map_qos,
      std::bind(&EgoFastlioMapFusion::historyCallback, this, std::placeholders::_1));
    live_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      live_topic_, sensor_qos,
      std::bind(&EgoFastlioMapFusion::liveCallback, this, std::placeholders::_1));
    visibility_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(visibility_topic_,sensor_qos,
      std::bind(&EgoFastlioMapFusion::visibilityCallback,this,std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, sensor_qos,
      std::bind(&EgoFastlioMapFusion::odomCallback, this, std::placeholders::_1));
    trajectory_sub_ = create_subscription<traj_utils::msg::Bspline>(
      trajectory_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&EgoFastlioMapFusion::trajectoryCallback, this, std::placeholders::_1));
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&EgoFastlioMapFusion::goalCallback, this, std::placeholders::_1));
    mode_sub_ = create_subscription<std_msgs::msg::String>(
      mode_topic_, rclcpp::QoS(5).reliable(),
      std::bind(&EgoFastlioMapFusion::modeCallback, this, std::placeholders::_1));
    tracking_sub_=create_subscription<std_msgs::msg::String>(
      tracking_status_topic_,rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&EgoFastlioMapFusion::trackingCallback,this,std::placeholders::_1));
    alignment_sub_=create_subscription<geometry_msgs::msg::TransformStamped>(
      "/fastlio/reference_alignment",rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&EgoFastlioMapFusion::alignmentCallback,this,std::placeholders::_1));

    bounds_pub_=create_publisher<visualization_msgs::msg::Marker>(bounds_topic_,rclcpp::QoS(8).reliable());
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, rclcpp::QoS(1).reliable());
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(1).transient_local().reliable());
    planning_ready_pub_ = create_publisher<std_msgs::msg::Bool>(planning_ready_topic_, rclcpp::QoS(1).transient_local().reliable());
    corridor_path_pub_ = create_publisher<nav_msgs::msg::Path>(corridor_path_topic_, rclcpp::QoS(1).reliable().transient_local());

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&EgoFastlioMapFusion::publishFused, this));

    publishReadiness(false);
    publishStatus();
    RCLCPP_WARN(get_logger(),
      "FAST-LIO/EGO fusion: mode=%s corridor=%s forward=%.1fm back=%.1fm radius=(%.1f,%.1f)m bubble=(%.1f,%.1f)m | history=%s live=%s -> %s",
      mode_.c_str(), corridor_enabled_ ? "ON" : "OFF",
      corridor_forward_m_, corridor_backward_m_, corridor_radius_xy_, corridor_radius_z_,
      safety_bubble_xy_, safety_bubble_z_, history_topic_.c_str(), live_topic_.c_str(), output_topic_.c_str());
  }

private:
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  static bool validWindow(double xy,double z,double bias) {
    return std::isfinite(xy)&&std::isfinite(z)&&std::isfinite(bias)&&xy>=12&&xy<=35&&z>=6&&z<=25&&bias>=0&&bias<=std::min(12.,xy-12.);
  }
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr window_parameters_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr bounds_pub_;
  std::string bounds_topic_;
  double forward_bias_m_=0,velocity_x_=0,velocity_y_=0,window_offset_x_=0,window_offset_y_=0;
  bool have_window_offset_=false;
  std::chrono::steady_clock::time_point window_update_time_;
#ifdef FASTLIO_FUSION_REGRESSION
  visualization_msgs::msg::Marker regression_bounds_;
#endif

  struct Vec3
  {
    double x{0.0}, y{0.0}, z{0.0};
    Vec3 operator+(const Vec3 & b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec3 operator-(const Vec3 & b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  };

  static double norm(const Vec3 & v)
  {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  }

  static double distance(const Vec3 & a, const Vec3 & b)
  {
    return norm(a - b);
  }

  static std::string normalizeMode(std::string s)
  {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (s == "history" || s == "fastlio" || s == "history_only") return "history_only";
    if (s == "live" || s == "realtime" || s == "live_only") return "live_only";
    return "hybrid";
  }

  bool transformToTarget(const sensor_msgs::msg::PointCloud2 & in,
                         sensor_msgs::msg::PointCloud2 & out)
  {
    if (in.header.frame_id.empty() || in.header.frame_id == target_frame_) {
      out = in;
      out.header.frame_id = target_frame_;
      return true;
    }
    try {
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = tf_buffer_.lookupTransform(target_frame_, in.header.frame_id,
          rclcpp::Time(in.header.stamp), rclcpp::Duration::from_seconds(exact_tf_timeout_sec_));
      } catch (const tf2::TransformException & exact_error) {
        if (!allow_latest_tf_fallback_) throw;
        tf = tf_buffer_.lookupTransform(target_frame_, in.header.frame_id, tf2::TimePointZero);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Exact TF unavailable for %s->%s (%s); using latest",
          in.header.frame_id.c_str(), target_frame_.c_str(), exact_error.what());
      }
      if (in.data.empty() || in.width == 0 || in.height == 0) {
        out = in;
      } else {
        tf2::doTransform(in, out, tf);
      }
      out.header.frame_id = target_frame_;
      out.header.stamp = in.header.stamp;
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Map fusion TF failed: %s -> %s: %s",
        in.header.frame_id.c_str(), target_frame_.c_str(), e.what());
      return false;
    }
  }

  Cloud::Ptr rosToCloud(const sensor_msgs::msg::PointCloud2 & msg) const
  {
    Cloud::Ptr cloud(new Cloud);
    if (msg.data.empty() || msg.width == 0 || msg.height == 0) return cloud;
    pcl::fromROSMsg(msg, *cloud);
    if (!cloud->empty()) {
      Cloud::Ptr finite(new Cloud);
      std::vector<int> valid_indices;
      pcl::removeNaNFromPointCloud(*cloud, *finite, valid_indices);
      cloud = finite;
    }
    return cloud;
  }

  Cloud::Ptr voxelFilter(const Cloud::Ptr & in, double leaf) const
  {
    if (!in || in->empty() || leaf <= 0.001) return in ? in : Cloud::Ptr(new Cloud);
    Cloud::Ptr filtered(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(in);
    const float l = static_cast<float>(leaf);
    vg.setLeafSize(l, l, l);
    vg.filter(*filtered);
    return filtered;
  }

  Cloud::Ptr cropAroundRange(const Cloud::Ptr & in, double cx, double cy, double cz,
                             double xy_range, double z_range) const
  {
    Cloud::Ptr out(new Cloud);
    if (!in || in->empty()) return out;
    pcl::CropBox<pcl::PointXYZ> crop;
    crop.setInputCloud(in);
    crop.setMin(Eigen::Vector4f(
      static_cast<float>(cx - xy_range), static_cast<float>(cy - xy_range),
      static_cast<float>(cz - z_range), 1.0f));
    crop.setMax(Eigen::Vector4f(
      static_cast<float>(cx + xy_range), static_cast<float>(cy + xy_range),
      static_cast<float>(cz + z_range), 1.0f));
    crop.filter(*out);
    return out;
  }

  Cloud::Ptr cropAround(const Cloud::Ptr & in, double cx, double cy, double cz) const
  {
    return cropAroundRange(in, cx, cy, cz, roi_xy_, roi_z_);
  }

  static Vec3 deBoor(double u, int p, const std::vector<double> & U, const std::vector<Vec3> & P)
  {
    const int n = static_cast<int>(P.size()) - 1;
    if (n < 0 || p < 0 || static_cast<int>(U.size()) < n + p + 2) return {};

    const double low = U[static_cast<size_t>(p)];
    const double high = U[static_cast<size_t>(n + 1)];
    u = std::max(low, std::min(high, u));

    int k = n;
    if (u < high) {
      for (int i = p; i <= n; ++i) {
        if (u >= U[static_cast<size_t>(i)] && u < U[static_cast<size_t>(i + 1)]) {
          k = i;
          break;
        }
      }
    }

    std::vector<Vec3> d(static_cast<size_t>(p + 1));
    for (int j = 0; j <= p; ++j) {
      const int idx = std::clamp(k - p + j, 0, n);
      d[static_cast<size_t>(j)] = P[static_cast<size_t>(idx)];
    }

    for (int r = 1; r <= p; ++r) {
      for (int j = p; j >= r; --j) {
        const int i = k - p + j;
        const double den = U[static_cast<size_t>(i + p - r + 1)] - U[static_cast<size_t>(i)];
        const double a = std::fabs(den) > 1e-12 ? (u - U[static_cast<size_t>(i)]) / den : 0.0;
        d[static_cast<size_t>(j)] = d[static_cast<size_t>(j - 1)] * (1.0 - a) + d[static_cast<size_t>(j)] * a;
      }
    }
    return d[static_cast<size_t>(p)];
  }

  std::vector<Vec3> sampleBspline(const traj_utils::msg::Bspline & msg) const
  {
    std::vector<Vec3> result;
    const int p = msg.order;
    const int n = static_cast<int>(msg.pos_pts.size()) - 1;
    if (p < 1 || n < p || static_cast<int>(msg.knots.size()) < n + p + 2) return result;

    std::vector<double> knots(msg.knots.begin(), msg.knots.end());
    std::vector<Vec3> ctrl;
    ctrl.reserve(msg.pos_pts.size());
    for (const auto & q : msg.pos_pts) ctrl.push_back({q.x, q.y, q.z});

    const double t0 = knots[static_cast<size_t>(p)];
    const double t1 = knots[static_cast<size_t>(n + 1)];
    if (!(t1 > t0)) return result;

    const int max_samples = 2000;
    Vec3 last{};
    bool have_last = false;
    int generated = 0;
    for (double t = t0; t < t1 && generated < max_samples; t += trajectory_sample_dt_, ++generated) {
      const Vec3 q = deBoor(t, p, knots, ctrl);
      if (!have_last || distance(q, last) >= trajectory_sample_spacing_) {
        result.push_back(q);
        last = q;
        have_last = true;
      }
    }
    const Vec3 end = deBoor(t1, p, knots, ctrl);
    if (result.empty() || distance(result.back(), end) > 0.05) result.push_back(end);
    return result;
  }

  std::vector<Vec3> clipTrajectoryAroundUav(const std::vector<Vec3> & raw, const Vec3 & uav) const
  {
    if (raw.empty()) return {};

    size_t nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < raw.size(); ++i) {
      const double d = distance(raw[i], uav);
      if (d < best) {
        best = d;
        nearest = i;
      }
    }

    size_t first = nearest;
    double back = 0.0;
    while (first > 0) {
      const double step = distance(raw[first], raw[first - 1]);
      if (back + step > corridor_backward_m_) break;
      back += step;
      --first;
    }

    size_t last = nearest;
    double forward = 0.0;
    while (last + 1 < raw.size()) {
      const double step = distance(raw[last], raw[last + 1]);
      if (forward + step > corridor_forward_m_) break;
      forward += step;
      ++last;
    }

    std::vector<Vec3> out;
    out.reserve(last - first + 1);
    for (size_t i = first; i <= last; ++i) out.push_back(raw[i]);

    // If the nearest trajectory point is already far outside the local map, do not
    // let a stale trajectory suppress the current local safety map.
    if (best > std::max(roi_xy_, corridor_forward_m_)) out.clear();
    return out;
  }

  std::vector<Vec3> buildGoalFallback(const Vec3 & uav, const Vec3 & goal) const
  {
    std::vector<Vec3> out;
    Vec3 delta = goal - uav;
    const double len = norm(delta);
    if (len < 1e-3) {
      out.push_back(uav);
      return out;
    }
    const double use_len = std::min(len, corridor_forward_m_);
    const int steps = std::max(1, static_cast<int>(std::ceil(use_len / trajectory_sample_spacing_)));
    out.reserve(static_cast<size_t>(steps + 1));
    for (int i = 0; i <= steps; ++i) {
      const double d = std::min(use_len, static_cast<double>(i) * use_len / static_cast<double>(steps));
      out.push_back(uav + delta * (d / len));
    }
    return out;
  }

  static double scaledPointSegmentDistanceSquared(
    const pcl::PointXYZ & p, const Vec3 & a, const Vec3 & b,
    double radius_xy, double radius_z)
  {
    const Vec3 ps{p.x / radius_xy, p.y / radius_xy, p.z / radius_z};
    const Vec3 as{a.x / radius_xy, a.y / radius_xy, a.z / radius_z};
    const Vec3 bs{b.x / radius_xy, b.y / radius_xy, b.z / radius_z};
    const Vec3 ab = bs - as;
    const Vec3 ap = ps - as;
    const double denom = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
    double t = 0.0;
    if (denom > 1e-12) {
      t = (ap.x * ab.x + ap.y * ab.y + ap.z * ab.z) / denom;
      t = std::clamp(t, 0.0, 1.0);
    }
    const Vec3 q = as + ab * t;
    const Vec3 d = ps - q;
    return d.x * d.x + d.y * d.y + d.z * d.z;
  }

  bool inSafetyBubble(const pcl::PointXYZ & p, const Vec3 & uav) const
  {
    const double dx = (static_cast<double>(p.x) - uav.x) / safety_bubble_xy_;
    const double dy = (static_cast<double>(p.y) - uav.y) / safety_bubble_xy_;
    const double dz = (static_cast<double>(p.z) - uav.z) / safety_bubble_z_;
    return dx * dx + dy * dy + dz * dz <= 1.0;
  }

  bool inTrajectoryCorridor(const pcl::PointXYZ & p, const std::vector<Vec3> & path) const
  {
    if (path.empty()) return false;
    if (path.size() == 1) {
      const Vec3 a = path.front();
      const double dx = (static_cast<double>(p.x) - a.x) / corridor_radius_xy_;
      const double dy = (static_cast<double>(p.y) - a.y) / corridor_radius_xy_;
      const double dz = (static_cast<double>(p.z) - a.z) / corridor_radius_z_;
      return dx * dx + dy * dy + dz * dz <= 1.0;
    }
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      if (scaledPointSegmentDistanceSquared(p, path[i], path[i + 1], corridor_radius_xy_, corridor_radius_z_) <= 1.0) {
        return true;
      }
    }
    return false;
  }

  Cloud::Ptr corridorFilter(const Cloud::Ptr & in, const Vec3 & uav,
                            const std::vector<Vec3> & path) const
  {
    Cloud::Ptr out(new Cloud);
    if (!in || in->empty()) return out;
    if (!corridor_enabled_) {
      *out = *in;
      return out;
    }

    out->points.reserve(in->points.size());
    for (const auto & p : in->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      if (inSafetyBubble(p, uav) || inTrajectoryCorridor(p, path)) {
        out->points.push_back(p);
      }
    }
    out->width = static_cast<uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
    return out;
  }

  void publishCorridorPath(const std::vector<Vec3> & path)
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = now();
    msg.header.frame_id = target_frame_;
    msg.poses.reserve(path.size());
    for (const auto & p : path) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = p.z;
      ps.pose.orientation.w = 1.0;
      msg.poses.push_back(ps);
    }
    corridor_path_pub_->publish(msg);
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
        !std::isfinite(msg->pose.pose.position.z)) {
      have_odom_ = false;
      return;
    }
    cx_ = msg->pose.pose.position.x;
    cy_ = msg->pose.pose.position.y;
    cz_ = msg->pose.pose.position.z;
    velocity_x_=std::isfinite(msg->twist.twist.linear.x)?msg->twist.twist.linear.x:0;
    velocity_y_=std::isfinite(msg->twist.twist.linear.y)?msg->twist.twist.linear.y:0;
    have_odom_ = true;
    odom_stamp_ = std::chrono::steady_clock::now();
  }

  void historyCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!msg) return;
    const auto receipt = std::chrono::steady_clock::now();
    sensor_msgs::msg::PointCloud2 transformed;
    geometry_msgs::msg::TransformStamped alignment;
    bool use_alignment=false;uint64_t projection_revision=0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      projection_revision=alignment_revision_;
      if(require_reference_alignment_&&alignment_received_) {
        alignment=reference_alignment_;
        use_alignment=msg->header.frame_id==alignment.child_frame_id;
        if(!use_alignment&&msg->header.frame_id!=target_frame_)return;
      }
    }
    if(use_alignment) {
      // Use exactly the mapping guard's transform, independent of TF listener
      // discovery/order. No cached provisional projection can become trusted.
      tf2::doTransform(*msg,transformed,alignment);
      transformed.header.frame_id=target_frame_;transformed.header.stamp=msg->header.stamp;
    } else if (!transformToTarget(*msg, transformed)) return;

    double cx, cy, cz;
    bool have;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cx = cx_; cy = cy_; cz = cz_;
      have = px4_slam_ego_bridge::inputFresh(have_odom_, odom_stamp_, odom_timeout_sec_);
    }
    if (!have) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "FAST-LIO history received before /ego/odom; waiting for local cache center");
      return;
    }

    // Convert the global history map once per /Laser_map update, crop it to a broad
    // local cache, then voxel-filter. The 20 Hz fusion loop subsequently extracts only
    // the current trajectory corridor from this cache.
    auto cloud = rosToCloud(transformed);
    cloud = cropAroundRange(cloud, cx, cy, cz,
      35.0 + 12.0 + history_cache_margin_, 25.0 + history_cache_margin_);
    cloud = voxelFilter(cloud, history_voxel_);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      history_cloud_ = cloud;
      have_history_ = true;
      history_stamp_ = receipt;
      history_projection_revision_=projection_revision;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "FAST-LIO local history cache: %zu points", cloud->size());
  }

  void liveCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!msg) return;
    const auto receipt = std::chrono::steady_clock::now();
    sensor_msgs::msg::PointCloud2 transformed;
    if (!transformToTarget(*msg, transformed)) return;
    auto cloud = voxelFilter(rosToCloud(transformed), live_voxel_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      live_cloud_ = cloud;
      have_live_msg_ = true;
      live_stamp_ = receipt;
    }
  }

  void trajectoryCallback(const traj_utils::msg::Bspline::SharedPtr msg)
  {
    if (!msg) return;
    auto sampled = sampleBspline(*msg);
    if (sampled.size() < 2) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Received invalid/too-short EGO B-spline for corridor extraction");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      trajectory_points_ = std::move(sampled);
      have_trajectory_ = true;
      trajectory_id_ = msg->traj_id;
    }
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!msg) return;
    if (!msg->header.frame_id.empty() && msg->header.frame_id != target_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Ignore corridor fallback goal in frame '%s'; expected '%s'",
        msg->header.frame_id.c_str(), target_frame_.c_str());
      return;
    }
    const Vec3 new_goal{msg->pose.position.x, msg->pose.position.y, msg->pose.position.z};
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_goal_ && distance(new_goal, goal_) > goal_change_reset_m_) {
      // Avoid using the previous waypoint's trajectory between waypoint switch and the
      // first new EGO replan. The goal-line corridor is used for this short transition.
      have_trajectory_ = false;
      trajectory_points_.clear();
    }
    goal_ = new_goal;
    have_goal_ = true;
  }

  void modeCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!msg) return;
    const std::string new_mode = normalizeMode(msg->data);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      mode_ = new_mode;
    }
    RCLCPP_WARN(get_logger(), "EGO map source switched to: %s", new_mode.c_str());
    publishStatus();
  }

  bool historyAllowed() const
  {
    return !tracking_stopped_ && !tracking_calibrating_ && (!require_tracking_status_ || tracking_seen_) &&
      history_projection_revision_==alignment_revision_ &&
      (!require_reference_alignment_ || alignment_received_);
  }

  void alignmentCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg)
  {
    if(!require_reference_alignment_||!msg)return;
    const auto &p=msg->transform.translation;const auto &q=msg->transform.rotation;
    const double norm=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
    if(msg->header.frame_id!=target_frame_||msg->child_frame_id.empty()||msg->child_frame_id==target_frame_||
       (msg->header.stamp.sec==0&&msg->header.stamp.nanosec==0)||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||!std::isfinite(norm)||std::fabs(norm-1)>0.001) {
      RCLCPP_ERROR(get_logger(),"Rejected invalid FAST-LIO reference alignment");return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(alignment_received_)return; // One fixed calibration per stack lifetime.
      reference_alignment_=*msg;alignment_received_=true;++alignment_revision_;
    }
    RCLCPP_WARN(get_logger(),"Authoritative FAST-LIO alignment received; wait for a freshly projected history map");
    publishStatus();
  }

  void trackingCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    if(!msg)return;
    const bool stopped=msg->data.rfind("STOPPED",0)==0;
    bool newly_stopped=false,reference_changed=false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracking_seen_=true;
      const bool unavailable=msg->data!="TRACKING_OK";
      // Recovery must receive a new map after the transition. A cached map
      // from before the fault cannot become trusted just by changing status.
      reference_changed=unavailable!=tracking_calibrating_;
      if(reference_changed)++alignment_revision_;
      tracking_calibrating_=unavailable;
      newly_stopped=stopped&&!tracking_stopped_;
      // A changed map origin requires restarting the whole alignment/fusion
      // stack. Never re-enable a stopped cache on a late TRACKING_OK message.
      tracking_stopped_=tracking_stopped_||stopped;
      tracking_status_=msg->data;
    }
    if(reference_changed) {
      // Free-space evidence belongs to one map projection. A corrected scene
      // transform must not inherit cleared voxels or pending rays from it.
      visibility_.clear();pending_visibility_.clear();visibility_status_="REFERENCE_CHANGED";
    }
    if(newly_stopped)RCLCPP_WARN(get_logger(),
      "FAST-LIO tracking stopped: disable history for planning; hybrid mode requires fresh live obstacles. %s",
      msg->data.c_str());
    publishStatus();
  }

  bool refreshConfidenceConfig() {
    const bool enabled=get_parameter("history_confidence_enabled").as_bool();
    if(enabled!=confidence_enabled_) {visibility_.clear();pending_visibility_.clear();}
    confidence_enabled_=enabled;
    visibility_config_.voxel=get_parameter("history_confidence_voxel").as_double();
    visibility_config_.free_margin=get_parameter("history_free_margin").as_double();
    visibility_config_.observations=get_parameter("history_free_observations").as_int();
    return visibility_.configure(visibility_config_);
  }

  void visibilityCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    if(!msg||!confidence_enabled_||msg->header.frame_id.empty()||msg->data.empty()||!msg->width||!msg->height)return;
    const double stamp=rclcpp::Time(msg->header.stamp).seconds();
    if(stamp<=0||stamp<=visibility_.lastStamp())return;
    // A separate raw single-origin LiDAR is essential. /merged_pointcloud
    // contains several sensor origins and cannot support free-space ray tests.
    if(!pending_visibility_.empty()&&stamp<=rclcpp::Time(pending_visibility_.back().msg->header.stamp).seconds())return;
    // Keep only the latest ray bundle and never run the costly historical
    // visibility classifier from this acquisition callback. Skipping old
    // evidence leaves history occupied; it can never clear an unseen obstacle.
    pending_visibility_.clear();
    pending_visibility_.push_back({msg,std::chrono::steady_clock::now()});
  }

  void processVisibility() {
    if(!confidence_enabled_||pending_visibility_.empty())return;
    const auto start=std::chrono::steady_clock::now();
    if(last_visibility_compute_.time_since_epoch().count() &&
       std::chrono::duration<double>(start-last_visibility_compute_).count()<visibility_min_interval_s_)return;
    while(!pending_visibility_.empty()) {
      const auto pending=pending_visibility_.front();
      const auto receipt=std::chrono::steady_clock::now();
      if(std::chrono::duration<double>(receipt-pending.receipt).count()>.20) {
        pending_visibility_.pop_front();visibility_status_="TF_TIMEOUT";continue;
      }
      Cloud::Ptr history;Eigen::Vector3d center;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if(!historyAllowed()||!have_history_||!px4_slam_ego_bridge::inputFresh(have_odom_,odom_stamp_,odom_timeout_sec_,receipt))return;
        history=history_cloud_;center={cx_,cy_,cz_};
      }
      Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
      if(pending.msg->header.frame_id!=target_frame_) {
        try {
          const auto tf=tf_buffer_.lookupTransform(target_frame_,pending.msg->header.frame_id,
            rclcpp::Time(pending.msg->header.stamp),rclcpp::Duration::from_seconds(0));
          const auto &t=tf.transform.translation;const auto &q=tf.transform.rotation;
          const Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
          if(!rotation.coeffs().allFinite()||std::fabs(rotation.norm()-1.)>.001) {
            pending_visibility_.pop_front();visibility_status_="INVALID_TF";continue;
          }
          pose.linear()=rotation.toRotationMatrix();pose.translation()=Eigen::Vector3d(t.x,t.y,t.z);
        } catch(const tf2::TransformException &) {visibility_status_="WAIT_EXACT_TF";return;}
      }
      // Reject delayed/future raw messages rather than applying old rays to the
      // current scene. Receipt freshness alone cannot detect replayed scans.
      const double age=(now()-rclcpp::Time(pending.msg->header.stamp)).seconds();
      if(age>.5||age<-.05) {pending_visibility_.pop_front();visibility_status_="STALE_SCAN";continue;}
      const auto processing_start=std::chrono::steady_clock::now();
      last_visibility_compute_=processing_start;
      const auto raw=rosToCloud(*pending.msg);
      const bool used=visibility_.observe(*raw,*history,pose,rclcpp::Time(pending.msg->header.stamp).seconds(),center);
      visibility_processing_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-processing_start).count();
      visibility_status_=used?"OBSERVED":"NO_VALID_RAYS";
      pending_visibility_.pop_front();
    }
  }

  void publishFused()
  {
    refreshConfidenceConfig();
    // A simulation clock reset invalidates temporal evidence, but an isolated
    // reordered cloud must not reset it.
    if(now().seconds()+1.<visibility_.lastStamp()) {visibility_.clear();pending_visibility_.clear();visibility_status_="CLOCK_RESET";}
    const auto window=get_parameters({"roi_xy","roi_z","forward_bias_m"});
    roi_xy_=window[0].as_double();roi_z_=window[1].as_double();forward_bias_m_=window[2].as_double();
    double cx, cy, cz, vx, vy;
    bool have_odom, have_history, have_live, have_traj, have_goal, history_allowed, initial_history_seen, tracking_seen;
    std::chrono::steady_clock::time_point live_stamp, odom_stamp, history_stamp;
    Cloud::Ptr hist(new Cloud), live(new Cloud);
    std::vector<Vec3> raw_traj;
    Vec3 goal;
    std::string mode;
    int64_t traj_id;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cx = cx_; cy = cy_; cz = cz_;vx=velocity_x_;vy=velocity_y_;
      have_odom = have_odom_;
      have_history = have_history_;
      initial_history_seen=have_history_;
      tracking_seen=tracking_seen_;
      history_allowed=historyAllowed();
      have_history=have_history&&history_allowed;
      have_live = have_live_msg_;
      have_traj = have_trajectory_;
      have_goal = have_goal_;
      live_stamp = live_stamp_;
      odom_stamp = odom_stamp_;
      history_stamp = history_stamp_;
      // Callbacks replace these clouds rather than modifying them in place.
      // Retain a snapshot without copying the complete history cache at 20 Hz.
      if (history_cloud_ && history_allowed) hist = history_cloud_;
      if (live_cloud_) live = live_cloud_;
      raw_traj = trajectory_points_;
      goal = goal_;
      mode = mode_;
      traj_id = trajectory_id_;
    }
    const auto receipt_now = std::chrono::steady_clock::now();
    const bool odom_fresh = px4_slam_ego_bridge::inputFresh(have_odom, odom_stamp, odom_timeout_sec_, receipt_now);
    const bool history_fresh = px4_slam_ego_bridge::inputFresh(have_history, history_stamp, history_timeout_sec_, receipt_now);
    const bool live_fresh = px4_slam_ego_bridge::inputFresh(have_live, live_stamp, live_timeout_sec_, receipt_now);
    if(require_history_at_start_ && mode!="live_only" && (!initial_history_seen ||
       (require_tracking_status_&&!tracking_seen))) {
      publishReadiness(false);
      if(history_topic_=="/inspection_scene/prior_local") {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
          "Waiting for scene relocalization and saved map on %s; check /inspection_scene/status (reason/rms/overlap) and %s",
          history_topic_.c_str(),tracking_status_topic_.c_str());
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
          "Waiting for initial aligned map on %s; check /clock, /ego/fastlio_alignment_status and %s",
          history_topic_.c_str(),tracking_status_topic_.c_str());
      }
      publishStatus();return;
    }
    if (!px4_slam_ego_bridge::mapSourceReady(mode, odom_fresh, have_history, history_fresh, live_fresh)) {
      publishReadiness(false);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Planning input unavailable: mode=%s odom_fresh=%d history_fresh=%d live_fresh=%d; pause cloud output",
        mode.c_str(), odom_fresh ? 1 : 0, history_fresh ? 1 : 0, live_fresh ? 1 : 0);
      publishStatus();
      return;
    }

    const Vec3 uav{cx, cy, cz};

    // Enforce local bounds first. Optional history cropping keeps the trajectory
    // corridor; live obstacle context can remain broad for alternative detours.
    double dx=vx,dy=vy;
    if(std::hypot(dx,dy)<.3) {dx=have_goal?goal.x-cx:0;dy=have_goal?goal.y-cy:0;}
    const double direction_norm=std::hypot(dx,dy);
    double desired_x=0,desired_y=0;
    if(direction_norm>.01) {desired_x=forward_bias_m_*dx/direction_norm;desired_y=forward_bias_m_*dy/direction_norm;}
    const double dt=have_window_offset_?std::clamp(std::chrono::duration<double>(receipt_now-window_update_time_).count(),0.,.2):0;
    const double change=std::hypot(desired_x-window_offset_x_,desired_y-window_offset_y_);
    const double fraction=!have_window_offset_||change<1e-6?1.:std::min(1.,6.*dt/change);
    window_offset_x_+=fraction*(desired_x-window_offset_x_);window_offset_y_+=fraction*(desired_y-window_offset_y_);
    // A shrink must immediately retain the surrounding bubble, even while the
    // window direction is slewing through a turn.
    const double offset=std::hypot(window_offset_x_,window_offset_y_);
    if(offset>forward_bias_m_&&offset>0) {window_offset_x_*=forward_bias_m_/offset;window_offset_y_*=forward_bias_m_/offset;}
    have_window_offset_=true;window_update_time_=receipt_now;
    // Stable 2 m XY / 1 m Z tiles let the bounded A* frontier resume across
    // planning ticks. Continuously moving bounds would restart long-wall search
    // every frame. The parameter guard reserves an extra 2 m for quantization.
    const double wx=std::round((cx+window_offset_x_)/2.)*2.,wy=std::round((cy+window_offset_y_)/2.)*2.;
    const double wz=std::round(cz);
    hist = cropAround(hist, wx, wy, wz);
    live = cropAround(live, wx, wy, wz);

    std::vector<Vec3> corridor_path;
    std::string corridor_source = "BUBBLE";
    if (corridor_enabled_ && have_traj) {
      corridor_path = clipTrajectoryAroundUav(raw_traj, uav);
      if (!corridor_path.empty()) corridor_source = "TRAJECTORY";
    }
    if (corridor_enabled_ && corridor_path.empty() && use_goal_fallback_ && have_goal) {
      corridor_path = buildGoalFallback(uav, goal);
      if (!corridor_path.empty()) corridor_source = "GOAL";
    }
    if (!corridor_enabled_) corridor_source = "ROI";

    visibility_.prune(now().seconds(),Eigen::Vector3d(cx,cy,cz));
    last_suppressed_points_=0;
    if(confidence_enabled_&&mode=="hybrid") {
      Cloud::Ptr trusted(new Cloud);trusted->reserve(hist->size());
      for(const auto &p:*hist) {
        if(visibility_.suppressed(Eigen::Vector3d(p.x,p.y,p.z)))++last_suppressed_points_;
        else trusted->push_back(p);
      }
      hist=trusted;
    }
    hist = corridorFilter(hist, uav, corridor_path);
    // Keep observed wall ends and alternative passages available to the planner.
    // A trajectory-dependent crop must not make an observed obstacle disappear
    // as soon as the optimizer chooses a different side.
    if (!preserve_live_context_) live = corridorFilter(live, uav, corridor_path);
    publishCorridorPath(corridor_path);

    Cloud::Ptr fused(new Cloud);
    if ((mode == "hybrid" || mode == "history_only") && have_history) {
      *fused += *hist;
    }
    if ((mode == "hybrid" || mode == "live_only") && live_fresh) {
      *fused += *live;
    }

    if (!fused->empty()) fused = voxelFilter(fused, output_voxel_);

    if (fused->empty()) {
      const bool legitimate_empty = live_fresh && publish_empty_if_live_fresh_ && mode != "history_only";
      if (!legitimate_empty) {
        publishReadiness(false);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "No usable planning cloud: mode=%s corridor=%s history=%d live_fresh=%d. Hold last EGO map input.",
          mode.c_str(), corridor_source.c_str(), have_history ? 1 : 0, live_fresh ? 1 : 0);
        updateRuntimeStatus(corridor_source, corridor_path.size(), hist->size(), live->size(), 0, traj_id);
        publishStatus();
        return;
      }
    }

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*fused, out);
    // PCL filtering/conversion may take longer than an input deadline. Never
    // refresh the output heartbeat with a snapshot that expired during that work.
    const auto output_now = std::chrono::steady_clock::now();
    if (!px4_slam_ego_bridge::mapSourceReady(mode,
        px4_slam_ego_bridge::inputFresh(have_odom, odom_stamp, odom_timeout_sec_, output_now),
        have_history,
        px4_slam_ego_bridge::inputFresh(have_history, history_stamp, history_timeout_sec_, output_now),
        px4_slam_ego_bridge::inputFresh(have_live, live_stamp, live_timeout_sec_, output_now))) {
      publishReadiness(false);
      publishStatus();
      return;
    }
    out.header.frame_id = target_frame_;
    out.header.stamp = now();
    // Bounds and cloud use exactly the same stamp. GridMap pairs them before
    // accepting a new window; publication ordering across two DDS topics is not assumed.
    visualization_msgs::msg::Marker bounds;
    bounds.header=out.header;bounds.ns="ego_local_window";bounds.id=0;
    bounds.type=visualization_msgs::msg::Marker::CUBE;bounds.action=visualization_msgs::msg::Marker::ADD;
    bounds.pose.position.x=wx;bounds.pose.position.y=wy;bounds.pose.position.z=wz;bounds.pose.orientation.w=1;
    bounds.scale.x=2*roi_xy_;bounds.scale.y=2*roi_xy_;bounds.scale.z=2*roi_z_;
    bounds.color.r=.2f;bounds.color.g=.7f;bounds.color.b=1.f;bounds.color.a=.06f;
    bounds_pub_->publish(bounds);
    cloud_pub_->publish(out);
#ifdef FASTLIO_FUSION_REGRESSION
    regression_bounds_=bounds;
    regression_output_=out;
    regression_published_=true;
#endif
    publishReadiness(true);

    updateRuntimeStatus(corridor_source, corridor_path.size(), hist->size(), live->size(), fused->size(), traj_id);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "EGO local hybrid map: mode=%s corridor=%s samples=%zu history=%zu live=%zu output=%zu live_fresh=%d traj_id=%ld",
      mode.c_str(), corridor_source.c_str(), corridor_path.size(), hist->size(), live->size(), fused->size(),
      live_fresh ? 1 : 0, static_cast<long>(traj_id));
    publishStatus();
    // Historical free-space evidence is advisory. Publish the current obstacle
    // cloud and readiness heartbeat before spending time classifying rays.
    processVisibility();
  }

  void updateRuntimeStatus(const std::string & source, size_t samples,
                           size_t hist, size_t live, size_t out, int64_t traj_id)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    corridor_source_ = source;
    corridor_samples_ = samples;
    last_history_points_ = hist;
    last_live_points_ = live;
    last_output_points_ = out;
    last_traj_id_ = traj_id;
  }

  void publishReadiness(bool ready)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      planning_ready_ = ready;
    }
    std_msgs::msg::Bool msg;
    msg.data = ready;
    planning_ready_pub_->publish(msg);
  }

  void publishStatus()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std_msgs::msg::String s;
    s.data = "mode=" + mode_ +
      " history=" + std::string(have_history_ ? "READY" : "WAIT") +
      " history_usable=" + std::string(have_history_&&historyAllowed() ? "YES" : "NO") +
      " history_age_s=" + (have_history_ ? std::to_string(std::chrono::duration<double>(
        std::chrono::steady_clock::now()-history_stamp_).count()) : "unknown") +
      " reference_alignment=" + (!require_reference_alignment_ ? std::string("NOT_REQUIRED") :
        !alignment_received_ ? "PROVISIONAL" : history_projection_revision_==alignment_revision_ ? "LOCKED" : "WAIT_FRESH_HISTORY") +
      " lio_tracking=" + (tracking_stopped_ ? "STOPPED" : tracking_calibrating_ ? "CALIBRATING" : tracking_seen_ ? "SEEN" : "WAIT") +
      " live=" + std::string(have_live_msg_ ? "SEEN" : "WAIT") +
      " odom=" + std::string(have_odom_ ? "READY" : "WAIT") +
      " planning=" + std::string(planning_ready_ ? "READY" : "WAIT") +
      " corridor=" + std::string(corridor_enabled_ ? corridor_source_ : "ROI") +
      " roi_xy=" + std::to_string(roi_xy_) + " roi_z=" + std::to_string(roi_z_) +
      " forward_bias_m=" + std::to_string(forward_bias_m_) +
      " window_offset_xy=" + std::to_string(window_offset_x_) + "," + std::to_string(window_offset_y_) +
      " samples=" + std::to_string(corridor_samples_) +
      " confidence=" + std::string(confidence_enabled_?"ON":"OFF") +
      " visibility=" + visibility_status_ +
      " visibility_age_s=" + (visibility_.lastStamp()>0?std::to_string(now().seconds()-visibility_.lastStamp()):"unknown") +
      " visibility_ms=" + std::to_string(visibility_processing_ms_) +
      " cleared_voxels=" + std::to_string(visibility_.freeCount()) +
      " suppressed_hist_pts=" + std::to_string(last_suppressed_points_) +
      " confidence_voxels=" + std::to_string(visibility_.size()) +
      " hist_pts=" + std::to_string(last_history_points_) +
      " live_pts=" + std::to_string(last_live_points_) +
      " out_pts=" + std::to_string(last_output_points_) +
      " traj_id=" + std::to_string(last_traj_id_);
    status_pub_->publish(s);
  }

  px4_slam_ego_bridge::HistoryVisibility visibility_;
  px4_slam_ego_bridge::HistoryVisibility::Config visibility_config_;
  bool confidence_enabled_=true;
  std::string visibility_topic_,visibility_status_="WAIT_RAW_SCAN";
  size_t last_suppressed_points_=0;
  double visibility_processing_ms_=0;
  double visibility_min_interval_s_=0.5;
  std::chrono::steady_clock::time_point last_visibility_compute_{};
  struct PendingVisibility {
    sensor_msgs::msg::PointCloud2::ConstSharedPtr msg;
    std::chrono::steady_clock::time_point receipt;
  };
  std::deque<PendingVisibility> pending_visibility_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr visibility_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr confidence_parameters_;
  bool require_history_at_start_{false};
#ifdef FASTLIO_FUSION_REGRESSION
  sensor_msgs::msg::PointCloud2 regression_output_;
  bool regression_published_{false};
#endif
  bool require_tracking_status_{false},tracking_seen_{false},tracking_stopped_{false};
  bool require_reference_alignment_{false},alignment_received_{false},tracking_calibrating_{false};
  geometry_msgs::msg::TransformStamped reference_alignment_;
  uint64_t alignment_revision_{0},history_projection_revision_{0};
  std::string tracking_status_topic_,tracking_status_;
  std::string history_topic_, live_topic_, odom_topic_, trajectory_topic_, goal_topic_;
  std::string output_topic_, mode_topic_, status_topic_, corridor_path_topic_, planning_ready_topic_;
  std::string target_frame_, mode_;
  double roi_xy_{35.0}, roi_z_{20.0};
  double history_voxel_{0.25}, live_voxel_{0.15}, output_voxel_{0.20};
  double history_cache_margin_{8.0};
  double publish_rate_hz_{20.0}, live_timeout_sec_{0.50}, exact_tf_timeout_sec_{0.03};
  double odom_timeout_sec_{1.0}, history_timeout_sec_{2.0};
  bool allow_latest_tf_fallback_{true}, publish_empty_if_live_fresh_{true};

  bool corridor_enabled_{true};
  bool preserve_live_context_{true};
  double corridor_forward_m_{28.0}, corridor_backward_m_{4.0};
  double corridor_radius_xy_{6.0}, corridor_radius_z_{4.0};
  double safety_bubble_xy_{10.0}, safety_bubble_z_{5.0};
  double trajectory_sample_spacing_{0.50}, trajectory_sample_dt_{0.05};
  bool use_goal_fallback_{true};
  double goal_change_reset_m_{0.25};

  std::mutex mutex_;
  double cx_{0.0}, cy_{0.0}, cz_{0.0};
  bool have_odom_{false}, have_history_{false}, have_live_msg_{false};
  bool planning_ready_{false};
  bool have_trajectory_{false}, have_goal_{false};
  int64_t trajectory_id_{-1};
  Vec3 goal_{};
  std::vector<Vec3> trajectory_points_;
  std::chrono::steady_clock::time_point live_stamp_{}, odom_stamp_{}, history_stamp_{};
  Cloud::Ptr history_cloud_{new Cloud};
  Cloud::Ptr live_cloud_{new Cloud};

  std::string corridor_source_{"WAIT"};
  size_t corridor_samples_{0}, last_history_points_{0}, last_live_points_{0}, last_output_points_{0};
  int64_t last_traj_id_{-1};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr history_sub_, live_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr alignment_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr planning_ready_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr corridor_path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoFastlioMapFusion>());
  rclcpp::shutdown();
  return 0;
}
