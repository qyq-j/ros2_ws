#include <rclcpp/rclcpp.hpp>
#include <traj_utils/msg/bspline.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

struct Vec3
{
  double x{0}, y{0}, z{0};
  Vec3 operator*(double s) const { return {x*s, y*s, z*s}; }
  Vec3 operator+(const Vec3 & b) const { return {x+b.x, y+b.y, z+b.z}; }
};

class EgoBsplinePathViz : public rclcpp::Node
{
public:
  EgoBsplinePathViz() : Node("ego_bspline_path_viz")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/drone_0_planning/bspline");
    output_topic_ = declare_parameter<std::string>("output_topic", "/local_path_rviz_path");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    sample_dt_ = declare_parameter<double>("sample_dt", 0.08);

    pub_ = create_publisher<nav_msgs::msg::Path>(output_topic_, rclcpp::QoS(1).reliable().transient_local());
    sub_ = create_subscription<traj_utils::msg::Bspline>(
      input_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&EgoBsplinePathViz::callback, this, std::placeholders::_1));
  }

private:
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
      int idx = std::clamp(k - p + j, 0, n);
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

  void callback(const traj_utils::msg::Bspline::SharedPtr msg)
  {
    if (!msg || msg->pos_pts.size() < 2 || msg->knots.size() < 4) return;
    const int p = msg->order;
    std::vector<double> knots(msg->knots.begin(), msg->knots.end());
    std::vector<Vec3> ctrl;
    ctrl.reserve(msg->pos_pts.size());
    for (const auto & q : msg->pos_pts) ctrl.push_back({q.x, q.y, q.z});

    const int n = static_cast<int>(ctrl.size()) - 1;
    if (p < 1 || n < p || static_cast<int>(knots.size()) < n + p + 2) {
      RCLCPP_WARN(get_logger(), "Invalid EGO B-spline: order=%d ctrl=%zu knots=%zu", p, ctrl.size(), knots.size());
      return;
    }

    const double t0 = knots[static_cast<size_t>(p)];
    const double t1 = knots[static_cast<size_t>(n + 1)];
    if (!(t1 > t0)) return;

    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = frame_id_;
    const double dt = std::max(0.02, sample_dt_);
    for (double t = t0; t < t1; t += dt) {
      const Vec3 q = deBoor(t, p, knots, ctrl);
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = q.x;
      ps.pose.position.y = q.y;
      ps.pose.position.z = q.z;
      ps.pose.orientation.w = 1.0;
      path.poses.push_back(ps);
    }
    const Vec3 q = deBoor(t1, p, knots, ctrl);
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = q.x;
    ps.pose.position.y = q.y;
    ps.pose.position.z = q.z;
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
    pub_->publish(path);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string frame_id_;
  double sample_dt_{0.08};
  rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoBsplinePathViz>());
  rclcpp::shutdown();
  return 0;
}
