#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <queue>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

// Display/record the vehicle's measured motion independently of LiDAR, its
// keyframes, and planning targets. This node never publishes control commands.
class EgoFlightPathNode : public rclcpp::Node
{
public:
  explicit EgoFlightPathNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
  : Node("ego_flight_path", options)
  {
    const auto input = declare_parameter<std::string>("input_topic", "/ego/odom");
    const auto output = declare_parameter<std::string>("output_topic", "/ego/flight_path");
    frame_ = declare_parameter<std::string>("frame_id", "ego_map");
    const double sample_rate = declare_parameter<double>("sample_rate_hz", 10.0);
    const double publish_rate = declare_parameter<double>("publish_rate_hz", 2.0);
    const int limit = declare_parameter<int>("max_preview_poses", 20000);
    if (frame_.empty() || !std::isfinite(sample_rate) || sample_rate <= 0 || sample_rate > 100 ||
        !std::isfinite(publish_rate) || publish_rate <= 0 || publish_rate > 20 || limit < 100)
      throw std::invalid_argument("Invalid flight path frame/rate/preview limit");
    sample_interval_ns_ = static_cast<int64_t>(std::llround(1e9 / sample_rate));
    max_poses_ = static_cast<size_t>(limit);
    history_.reserve(max_poses_ + 1);
    const char *home = std::getenv("HOME");
    const auto directory = declare_parameter<std::string>("save_directory",
      std::string(home ? home : "/tmp") + "/.ros/flight_tracks");
    if (!directory.empty()) {
      try {
        std::filesystem::create_directories(directory);
        const auto session = std::chrono::system_clock::now().time_since_epoch().count();
        archive_path_ = (std::filesystem::path(directory) /
          ("flight_path_" + std::to_string(session) + "_" + std::to_string(getpid()) + ".csv")).string();
        archive_.open(archive_path_, std::ios::out);
        archive_ << "stamp_ns,frame_id,x,y,z,qx,qy,qz,qw\n" << std::setprecision(17);
        if (!archive_) throw std::runtime_error("Cannot open flight path CSV");
        archive_enabled_ = true;
        RCLCPP_INFO(get_logger(), "Full sampled flight track CSV: %s", archive_path_.c_str());
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "Flight track archive unavailable: %s; RViz recording continues", e.what());
      }
    }
    publisher_ = create_publisher<nav_msgs::msg::Path>(output, rclcpp::QoS(1).reliable().transient_local());
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(input, rclcpp::SensorDataQoS(),
      std::bind(&EgoFlightPathNode::odometry, this, std::placeholders::_1));
    // A paused clock or missing odometry must retain the last complete track.
    timer_ = create_wall_timer(std::chrono::nanoseconds(static_cast<int64_t>(1e9 / publish_rate)),
      std::bind(&EgoFlightPathNode::publishPath, this));
    RCLCPP_INFO(get_logger(), "Flight track: %s -> %s in %s; independent of LiDAR and mapping status",
      input.c_str(), output.c_str(), frame_.c_str());
  }

private:
#ifdef EGO_FLIGHT_PATH_REGRESSION
  friend class FlightPathRegression;
#endif
  void odometry(nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    if (!msg) return;
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    const int64_t stamp = int64_t(msg->header.stamp.sec)*1000000000LL + msg->header.stamp.nanosec;
    if (msg->header.frame_id != frame_ || stamp <= 0 || stamp <= last_input_ns_ ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || std::fabs(norm-1.0) > .01) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Ignoring invalid, reordered or different-frame odometry; previous flight track retained");
      return;
    }
    last_input_ns_ = stamp;
    latest_.header = msg->header;
    latest_.pose = msg->pose.pose;
    latest_.pose.orientation.x /= norm; latest_.pose.orientation.y /= norm;
    latest_.pose.orientation.z /= norm; latest_.pose.orientation.w /= norm;
    if (last_sample_ns_ > 0 && stamp-last_sample_ns_ < sample_interval_ns_) return;
    last_sample_ns_ = stamp;
    history_.push_back(latest_);
    if (archive_enabled_) {
      archive_ << stamp << ',' << std::quoted(frame_) << ',' << p.x << ',' << p.y << ',' << p.z
        << ',' << latest_.pose.orientation.x << ',' << latest_.pose.orientation.y
        << ',' << latest_.pose.orientation.z << ',' << latest_.pose.orientation.w << '\n';
      checkArchive();
    }
    if (history_.size() > max_poses_) compactPreview();
  }

  // Remove the least geometrically significant interior vertices, preserving
  // the start, end and coverage of the entire flight instead of a rolling tail.
  // CSV retains every sampled pose before this bounded visualization reduction.
  void compactPreview()
  {
    const size_t n = history_.size();
    struct Entry { double error; size_t index, version; };
    struct Greater { bool operator()(const Entry &a, const Entry &b) const {
      return a.error == b.error ? a.index > b.index : a.error > b.error;
    }};
    std::vector<size_t> previous(n), next(n), versions(n, 0);
    std::vector<bool> removed(n, false);
    std::priority_queue<Entry, std::vector<Entry>, Greater> queue;
    for (size_t i=0; i<n; ++i) { previous[i] = i ? i-1 : 0; next[i] = std::min(i+1,n-1); }
    auto enqueue = [&](size_t i) {
      if (i==0 || i==n-1 || removed[i]) return;
      const auto &a=history_[previous[i]].pose.position, &b=history_[i].pose.position,
                 &c=history_[next[i]].pose.position;
      const double dx=c.x-a.x, dy=c.y-a.y, dz=c.z-a.z;
      const double length=dx*dx+dy*dy+dz*dz;
      const double t=length>1e-12 ? std::clamp(((b.x-a.x)*dx+(b.y-a.y)*dy+(b.z-a.z)*dz)/length,0.,1.) : 0.;
      const double ex=b.x-a.x-t*dx, ey=b.y-a.y-t*dy, ez=b.z-a.z-t*dz;
      queue.push({ex*ex+ey*ey+ez*ez,i,++versions[i]});
    };
    for (size_t i=1; i+1<n; ++i) enqueue(i);
    size_t remaining=n;
    const size_t target=max_poses_*3/4;
    while (remaining>target && !queue.empty()) {
      const auto item=queue.top(); queue.pop();
      const size_t i=item.index;
      if (removed[i] || item.version!=versions[i]) continue;
      removed[i]=true; --remaining;
      next[previous[i]]=next[i]; previous[next[i]]=previous[i];
      enqueue(previous[i]); enqueue(next[i]);
    }
    size_t write=0;
    for (size_t i=0; i<n; ++i) if (!removed[i]) {
      if (write!=i) history_[write]=std::move(history_[i]);
      ++write;
    }
    history_.resize(write);
    ++compactions_;
  }

  void checkArchive()
  {
    if (archive_enabled_ && !archive_) {
      archive_enabled_=false;
      RCLCPP_ERROR(get_logger(), "Flight track CSV write failed: %s; RViz recording continues", archive_path_.c_str());
    }
  }

  nav_msgs::msg::Path snapshot() const
  {
    nav_msgs::msg::Path path;
    path.header=latest_.header;
    path.poses=history_;
    if (!path.poses.empty() && path.poses.back().header.stamp!=latest_.header.stamp)
      path.poses.push_back(latest_);
    return path;
  }

  void publishPath()
  {
    if (history_.empty()) return;
    publisher_->publish(snapshot());
    if (archive_enabled_) { archive_.flush(); checkArchive(); }
  }

  std::string frame_, archive_path_;
  int64_t sample_interval_ns_=100000000, last_input_ns_=-1, last_sample_ns_=-1;
  size_t max_poses_=20000, compactions_=0;
  bool archive_enabled_=false;
  std::ofstream archive_;
  geometry_msgs::msg::PoseStamped latest_;
  std::vector<geometry_msgs::msg::PoseStamped> history_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoFlightPathNode>());
  rclcpp::shutdown();
  return 0;
}
