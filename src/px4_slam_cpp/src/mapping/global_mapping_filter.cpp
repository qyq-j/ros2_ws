#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2/time.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std::chrono_literals;


/* ============================================================
 *                        数据结构
 * ============================================================ */

struct Point3D
{
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};


struct VoxelKey
{
  int x{0};
  int y{0};
  int z{0};

  bool operator==(const VoxelKey & other) const noexcept
  {
    return x == other.x &&
           y == other.y &&
           z == other.z;
  }
};


struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & key) const noexcept
  {
    const std::size_t hx =
      static_cast<std::size_t>(
        static_cast<uint32_t>(key.x)) * 73856093u;

    const std::size_t hy =
      static_cast<std::size_t>(
        static_cast<uint32_t>(key.y)) * 19349663u;

    const std::size_t hz =
      static_cast<std::size_t>(
        static_cast<uint32_t>(key.z)) * 83492791u;

    return hx ^ hy ^ hz;
  }
};


/*
 * 单帧内同一Voxel的点先求均值。
 *
 * 原版本同一帧同一Voxel只保留第一个点：
 *   - 第一个点可能恰好是边缘噪声；
 *   - 点顺序改变会让Voxel代表点抖动。
 *
 * 现在先累计该帧内所有点，再生成一个稳定代表点。
 */
struct FrameVoxelAccumulator
{
  double sum_x{0.0};
  double sum_y{0.0};
  double sum_z{0.0};
  uint32_t point_count{0};

  void add(const Point3D & p)
  {
    sum_x += p.x;
    sum_y += p.y;
    sum_z += p.z;

    if (point_count <
        std::numeric_limits<uint32_t>::max() - 1)
    {
      ++point_count;
    }
  }

  Point3D mean() const
  {
    if (point_count == 0) {
      return Point3D{};
    }

    const double inv =
      1.0 / static_cast<double>(point_count);

    return Point3D{
      static_cast<float>(sum_x * inv),
      static_cast<float>(sum_y * inv),
      static_cast<float>(sum_z * inv)
    };
  }
};


struct VoxelData
{
  /*
   * 该Voxel被多少个不同点云帧命中过。
   *
   * 注意：
   * 同一帧内无论有多少点，hit_count最多增加一次。
   */
  uint32_t hit_count{0};

  /*
   * 多帧融合后的Voxel代表点。
   */
  float mean_x{0.0f};
  float mean_y{0.0f};
  float mean_z{0.0f};

  /*
   * 最近命中时间。
   */
  double last_seen_sec{0.0};
};


/* ============================================================
 *                        工具函数
 * ============================================================ */

static inline float squaredDistance3D(
  const Point3D & a,
  const Point3D & b)
{
  const float dx = a.x - b.x;
  const float dy = a.y - b.y;
  const float dz = a.z - b.z;

  return dx * dx + dy * dy + dz * dz;
}


/* ============================================================
 *                   Global Mapping Node
 * ============================================================ */

class GlobalMappingNode : public rclcpp::Node
{
public:
  GlobalMappingNode()
  : Node("global_mapping_node"),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    /* ========================================================
     * 基础参数
     * ======================================================== */

    input_topic_ =
      declare_parameter<std::string>(
        "input_topic",
        "/merged_pointcloud");

    output_topic_ =
      declare_parameter<std::string>(
        "output_topic",
        "/global_map_cloud");

    map_frame_ =
      declare_parameter<std::string>(
        "map_frame",
        "map");

    base_frame_ =
      declare_parameter<std::string>(
        "base_frame",
        "base_link");

    /*
     * 0.15m边缘更精细，但内存和计算量更高。
     * 0.20m更适合RK3588长期运行。
     */
    resolution_ =
      static_cast<float>(
        declare_parameter<double>(
          "resolution",
          0.20));

    self_filter_radius_ =
      static_cast<float>(
        declare_parameter<double>(
          "self_filter_radius",
          0.40));

    min_sensor_range_ =
      static_cast<float>(
        declare_parameter<double>(
          "min_sensor_range",
          0.30));

    max_sensor_range_ =
      static_cast<float>(
        declare_parameter<double>(
          "max_sensor_range",
          30.0));

    /*
     * 至少被多个不同帧重复观察，才允许进入发布地图。
     *
     * 1：任何单帧噪声都会永久出现。
     * 2：响应快。
     * 3：推荐，噪声抑制和细结构保留较平衡。
     */
    min_hits_to_publish_ =
      static_cast<uint32_t>(
        std::max<int64_t>(
          int64_t{1},
          declare_parameter<int64_t>(
            "min_hits_to_publish",
            int64_t{3})));

    publish_rate_hz_ =
      std::max(
        0.1,
        declare_parameter<double>(
          "publish_rate_hz",
          1.0));

    max_global_voxels_ =
      static_cast<std::size_t>(
        std::max<int64_t>(
          int64_t{10000},
          declare_parameter<int64_t>(
            "max_global_voxels",
            int64_t{2000000})));

    const char * home_env = std::getenv("HOME");
    const std::string default_save_path =
      std::string(home_env ? home_env : "/tmp") +
      "/maps/global_map_filtered.pcd";

    save_path_ =
      declare_parameter<std::string>(
        "save_path",
        default_save_path);

    enable_height_filter_ =
      declare_parameter<bool>(
        "enable_height_filter",
        false);

    min_height_ =
      static_cast<float>(
        declare_parameter<double>(
          "min_height",
          -1000.0));

    max_height_ =
      static_cast<float>(
        declare_parameter<double>(
          "max_height",
          1000.0));


    /* ========================================================
     * 单帧离群点过滤参数
     * ======================================================== */

    enable_frame_outlier_filter_ =
      declare_parameter<bool>(
        "enable_frame_outlier_filter",
        true);

    /*
     * 1表示检查当前Voxel周围的26邻域。
     */
    frame_neighbor_radius_cells_ =
      static_cast<int>(
        std::max<int64_t>(
          int64_t{1},
          declare_parameter<int64_t>(
            "frame_neighbor_radius_cells",
            int64_t{1})));

    /*
     * 单帧Voxel至少需要多少个邻居。
     *
     * 推荐1：
     *   - 删除完全孤立点；
     *   - 不容易误删细电线和物体边缘。
     */
    frame_min_neighbors_ =
      static_cast<int>(
        std::max<int64_t>(
          int64_t{0},
          declare_parameter<int64_t>(
            "frame_min_neighbors",
            int64_t{1})));

    /*
     * 即使没有邻居，如果该Voxel单帧内点数足够多，也保留。
     * 用于保留局部高密度真实表面。
     */
    frame_dense_voxel_keep_points_ =
      static_cast<uint32_t>(
        std::max<int64_t>(
          int64_t{1},
          declare_parameter<int64_t>(
            "frame_dense_voxel_keep_points",
            int64_t{4})));


    /* ========================================================
     * 全局地图邻域过滤参数
     * ======================================================== */

    enable_global_outlier_filter_ =
      declare_parameter<bool>(
        "enable_global_outlier_filter",
        true);

    global_neighbor_radius_cells_ =
      static_cast<int>(
        std::max<int64_t>(
          int64_t{1},
          declare_parameter<int64_t>(
            "global_neighbor_radius_cells",
            int64_t{1})));

    /*
     * 26邻域中至少有2个稳定邻居：
     *   - 面状物体一般有很多邻居；
     *   - 连续电线内部一般至少有前后2个邻居；
     *   - 孤立噪声通常为0。
     */
    global_min_neighbors_ =
      static_cast<int>(
        std::max<int64_t>(
          int64_t{0},
          declare_parameter<int64_t>(
            "global_min_neighbors",
            int64_t{2})));

    /*
     * 如果某个Voxel长期稳定命中，即使邻居不足也保留。
     * 避免误删细导线端点、小绝缘子等真实小目标。
     */
    strong_hit_keep_threshold_ =
      static_cast<uint32_t>(
        std::max<int64_t>(
          int64_t{1},
          declare_parameter<int64_t>(
            "strong_hit_keep_threshold",
            int64_t{8})));


    /* ========================================================
     * 低置信度Voxel老化清理
     * ======================================================== */

    enable_low_confidence_pruning_ =
      declare_parameter<bool>(
        "enable_low_confidence_pruning",
        true);

    /*
     * 未达到min_hits_to_publish的Voxel，超过该时间仍未再次观测，
     * 从全局哈希地图中删除。
     */
    low_confidence_max_age_sec_ =
      std::max(
        0.1,
        declare_parameter<double>(
          "low_confidence_max_age_sec",
          2.0));


    /* ========================================================
     * 多帧融合和发布外观
     * ======================================================== */

    /*
     * 限制历史平均窗口。
     *
     * hit_count很大时若继续使用1/hit_count，
     * 新观测几乎无法修正早期偏差。
     */
    fusion_history_limit_ =
      static_cast<uint32_t>(
        std::max<int64_t>(
          int64_t{2},
          declare_parameter<int64_t>(
            "fusion_history_limit",
            int64_t{20})));

    /*
     * true：发布Voxel中心，边缘更规整、更清晰；
     * false：发布多帧融合后的真实点均值，几何位置更接近原始点云。
     */
    publish_voxel_centers_ =
      declare_parameter<bool>(
        "publish_voxel_centers",
        true);


    /* ========================================================
     * 参数检查
     * ======================================================== */

    if (!(resolution_ > 0.0f) ||
        !std::isfinite(resolution_))
    {
      throw std::runtime_error(
        "resolution must be finite and greater than zero");
    }

    if (!(max_sensor_range_ > min_sensor_range_)) {
      throw std::runtime_error(
        "max_sensor_range must be greater than min_sensor_range");
    }

    global_voxel_map_.reserve(300000);


    /* ========================================================
     * Callback Groups
     * ======================================================== */

    cloud_callback_group_ =
      create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    timer_callback_group_ =
      create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    service_callback_group_ =
      create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions cloud_options;
    cloud_options.callback_group =
      cloud_callback_group_;


    /* ========================================================
     * ROS接口
     * ======================================================== */

    auto cloud_qos =
      rclcpp::QoS(rclcpp::KeepLast(1))
      .best_effort()
      .durability_volatile();

    cloud_sub_ =
      create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_,
        cloud_qos,
        std::bind(
          &GlobalMappingNode::cloudCallback,
          this,
          std::placeholders::_1),
        cloud_options);

    map_pub_ =
      create_publisher<sensor_msgs::msg::PointCloud2>(
        output_topic_,
        rclcpp::QoS(1)
          .reliable()
          .transient_local());

    clear_srv_ =
      create_service<std_srvs::srv::Empty>(
        "/global_mapping/clear",
        std::bind(
          &GlobalMappingNode::clearMapService,
          this,
          std::placeholders::_1,
          std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_callback_group_);

    save_srv_ =
      create_service<std_srvs::srv::Trigger>(
        "/global_mapping/save",
        std::bind(
          &GlobalMappingNode::saveMapService,
          this,
          std::placeholders::_1,
          std::placeholders::_2),
        rmw_qos_profile_services_default,
        service_callback_group_);

    const auto publish_period =
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(
          1.0 / publish_rate_hz_));

    publish_timer_ =
      create_wall_timer(
        publish_period,
        std::bind(
          &GlobalMappingNode::publishGlobalMap,
          this),
        timer_callback_group_);


    /* ========================================================
     * 启动日志
     * ======================================================== */

    RCLCPP_WARN(
      get_logger(),
      "============================================================");

    RCLCPP_WARN(
      get_logger(),
      "Filtered Global Mapping Node Started");

    RCLCPP_INFO(
      get_logger(),
      "Input: %s | Output: %s | Frame: %s",
      input_topic_.c_str(),
      output_topic_.c_str(),
      map_frame_.c_str());

    RCLCPP_INFO(
      get_logger(),
      "Resolution=%.2f m | range=%.2f~%.2f m | self=%.2f m",
      resolution_,
      min_sensor_range_,
      max_sensor_range_,
      self_filter_radius_);

    RCLCPP_INFO(
      get_logger(),
      "Temporal filter: min_hits=%u | low-confidence age=%.2f sec",
      min_hits_to_publish_,
      low_confidence_max_age_sec_);

    RCLCPP_INFO(
      get_logger(),
      "Frame filter: %s | radius=%d | min_neighbors=%d | dense_keep=%u",
      enable_frame_outlier_filter_ ? "ON" : "OFF",
      frame_neighbor_radius_cells_,
      frame_min_neighbors_,
      frame_dense_voxel_keep_points_);

    RCLCPP_INFO(
      get_logger(),
      "Global filter: %s | radius=%d | min_neighbors=%d | strong_keep=%u",
      enable_global_outlier_filter_ ? "ON" : "OFF",
      global_neighbor_radius_cells_,
      global_min_neighbors_,
      strong_hit_keep_threshold_);

    RCLCPP_INFO(
      get_logger(),
      "Publish voxel centers: %s",
      publish_voxel_centers_ ? "YES" : "NO");

    RCLCPP_WARN(
      get_logger(),
      "============================================================");
  }


private:
  using FrameVoxelMap =
    std::unordered_map<
      VoxelKey,
      FrameVoxelAccumulator,
      VoxelKeyHash>;

  using GlobalVoxelMap =
    std::unordered_map<
      VoxelKey,
      VoxelData,
      VoxelKeyHash>;

  using KeySet =
    std::unordered_set<
      VoxelKey,
      VoxelKeyHash>;


  /* ==========================================================
   *                    坐标和Voxel函数
   * ========================================================== */

  VoxelKey pointToVoxelKey(
    const Point3D & p) const
  {
    return VoxelKey{
      static_cast<int>(
        std::floor(p.x / resolution_)),
      static_cast<int>(
        std::floor(p.y / resolution_)),
      static_cast<int>(
        std::floor(p.z / resolution_))
    };
  }


  Point3D voxelCenter(
    const VoxelKey & key) const
  {
    return Point3D{
      (static_cast<float>(key.x) + 0.5f) *
        resolution_,
      (static_cast<float>(key.y) + 0.5f) *
        resolution_,
      (static_cast<float>(key.z) + 0.5f) *
        resolution_
    };
  }


  bool getSensorOriginMap(
    const rclcpp::Time & cloud_time,
    Point3D & origin_map)
  {
    try
    {
      const auto transform =
        tf_buffer_.lookupTransform(
          map_frame_,
          base_frame_,
          cloud_time,
          tf2::durationFromSec(0.05));

      origin_map.x =
        static_cast<float>(
          transform.transform.translation.x);

      origin_map.y =
        static_cast<float>(
          transform.transform.translation.y);

      origin_map.z =
        static_cast<float>(
          transform.transform.translation.z);

      return true;
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Cannot get sensor origin %s -> %s: %s",
        base_frame_.c_str(),
        map_frame_.c_str(),
        ex.what());

      return false;
    }
  }


  /* ==========================================================
   *                     邻域支持计数
   * ========================================================== */

  template<typename ContainerT>
  int countNeighbors(
    const VoxelKey & center,
    const ContainerT & container,
    int radius_cells,
    int early_stop_count =
      std::numeric_limits<int>::max()) const
  {
    int count = 0;

    for (int dz = -radius_cells;
         dz <= radius_cells;
         ++dz)
    {
      for (int dy = -radius_cells;
           dy <= radius_cells;
           ++dy)
      {
        for (int dx = -radius_cells;
             dx <= radius_cells;
             ++dx)
        {
          if (dx == 0 &&
              dy == 0 &&
              dz == 0)
          {
            continue;
          }

          const VoxelKey neighbor{
            center.x + dx,
            center.y + dy,
            center.z + dz
          };

          if (container.find(neighbor) !=
              container.end())
          {
            ++count;

            if (count >= early_stop_count) {
              return count;
            }
          }
        }
      }
    }

    return count;
  }


  /* ==========================================================
   *                       点云回调
   * ========================================================== */

  void cloudCallback(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    using Clock = std::chrono::steady_clock;

    const auto t_begin =
      Clock::now();

    if (!msg ||
        msg->header.frame_id.empty())
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Input cloud is null or frame_id is empty.");

      return;
    }

    try
    {
      const rclcpp::Time cloud_time(
        msg->header.stamp);

      sensor_msgs::msg::PointCloud2 cloud_map;

      /*
       * 使用点云自己的时间戳转换到真正的TF map坐标。
       */
      if (msg->header.frame_id == map_frame_) {
        cloud_map = *msg;
      }
      else {
        const auto transform =
          tf_buffer_.lookupTransform(
            map_frame_,
            msg->header.frame_id,
            cloud_time,
            tf2::durationFromSec(0.05));

        tf2::doTransform(
          *msg,
          cloud_map,
          transform);

        cloud_map.header.frame_id =
          map_frame_;
      }

      Point3D sensor_origin_map;

      const bool have_sensor_origin =
        getSensorOriginMap(
          cloud_time,
          sensor_origin_map);

      const float min_range_sq =
        min_sensor_range_ *
        min_sensor_range_;

      const float max_range_sq =
        max_sensor_range_ *
        max_sensor_range_;

      const float self_filter_sq =
        self_filter_radius_ *
        self_filter_radius_;


      /* ------------------------------------------------------
       * 第一阶段：
       * 单帧点云按Voxel聚合并求均值。
       * ------------------------------------------------------ */

      FrameVoxelMap frame_voxels;

      const std::size_t estimated_points =
        static_cast<std::size_t>(
          cloud_map.width) *
        static_cast<std::size_t>(
          cloud_map.height);

      frame_voxels.reserve(
        std::min<std::size_t>(
          estimated_points,
          100000));

      sensor_msgs::PointCloud2ConstIterator<float>
        iter_x(cloud_map, "x");

      sensor_msgs::PointCloud2ConstIterator<float>
        iter_y(cloud_map, "y");

      sensor_msgs::PointCloud2ConstIterator<float>
        iter_z(cloud_map, "z");

      std::size_t raw_points = 0;
      std::size_t finite_points = 0;
      std::size_t filtered_self = 0;
      std::size_t filtered_range = 0;
      std::size_t filtered_height = 0;

      for (;
           iter_x != iter_x.end();
           ++iter_x, ++iter_y, ++iter_z)
      {
        ++raw_points;

        const Point3D p{
          *iter_x,
          *iter_y,
          *iter_z
        };

        if (!std::isfinite(p.x) ||
            !std::isfinite(p.y) ||
            !std::isfinite(p.z))
        {
          continue;
        }

        ++finite_points;

        if (enable_height_filter_ &&
            (p.z < min_height_ ||
             p.z > max_height_))
        {
          ++filtered_height;
          continue;
        }

        if (have_sensor_origin)
        {
          const float dist_sq =
            squaredDistance3D(
              p,
              sensor_origin_map);

          if (dist_sq <= self_filter_sq) {
            ++filtered_self;
            continue;
          }

          if (dist_sq < min_range_sq ||
              dist_sq > max_range_sq)
          {
            ++filtered_range;
            continue;
          }
        }

        const VoxelKey key =
          pointToVoxelKey(p);

        frame_voxels[key].add(p);
      }


      /* ------------------------------------------------------
       * 第二阶段：
       * 单帧Voxel邻域过滤。
       *
       * 删除：
       *   - 当前帧完全孤立；
       *   - 且Voxel内点数很少；
       * 的离群Voxel。
       * ------------------------------------------------------ */

      std::vector<
        std::pair<VoxelKey, Point3D>>
        accepted_voxels;

      accepted_voxels.reserve(
        frame_voxels.size());

      std::size_t frame_outliers = 0;

      for (const auto & item :
           frame_voxels)
      {
        const VoxelKey & key =
          item.first;

        const FrameVoxelAccumulator & acc =
          item.second;

        bool keep = true;

        if (enable_frame_outlier_filter_ &&
            frame_min_neighbors_ > 0)
        {
          const int neighbors =
            countNeighbors(
              key,
              frame_voxels,
              frame_neighbor_radius_cells_,
              frame_min_neighbors_);

          const bool dense_voxel =
            acc.point_count >=
            frame_dense_voxel_keep_points_;

          if (neighbors <
                frame_min_neighbors_ &&
              !dense_voxel)
          {
            keep = false;
          }
        }

        if (!keep) {
          ++frame_outliers;
          continue;
        }

        accepted_voxels.emplace_back(
          key,
          acc.mean());
      }


      /* ------------------------------------------------------
       * 第三阶段：
       * 写入持久化全局Voxel地图。
       * ------------------------------------------------------ */

      const double stamp_sec =
        now().seconds();

      std::size_t map_size_after = 0;
      bool map_limit_reached = false;

      {
        std::lock_guard<std::mutex> lock(
          map_mutex_);

        for (const auto & item :
             accepted_voxels)
        {
          const VoxelKey & key =
            item.first;

          const Point3D & point =
            item.second;

          auto it =
            global_voxel_map_.find(key);

          if (it ==
              global_voxel_map_.end())
          {
            if (global_voxel_map_.size() >=
                max_global_voxels_)
            {
              map_limit_reached = true;
              break;
            }

            VoxelData voxel;

            voxel.hit_count = 1;
            voxel.mean_x = point.x;
            voxel.mean_y = point.y;
            voxel.mean_z = point.z;
            voxel.last_seen_sec =
              stamp_sec;

            global_voxel_map_.emplace(
              key,
              voxel);
          }
          else {
            VoxelData & voxel =
              it->second;

            if (voxel.hit_count <
                std::numeric_limits<uint32_t>::max() - 1)
            {
              ++voxel.hit_count;
            }

            /*
             * 有限历史平均。
             *
             * 新Voxel快速稳定；
             * 长期Voxel仍允许缓慢修正定位/测量偏差。
             */
            const uint32_t effective_count =
              std::min(
                voxel.hit_count,
                fusion_history_limit_);

            const float alpha =
              1.0f /
              static_cast<float>(
                effective_count);

            voxel.mean_x +=
              alpha *
              (point.x - voxel.mean_x);

            voxel.mean_y +=
              alpha *
              (point.y - voxel.mean_y);

            voxel.mean_z +=
              alpha *
              (point.z - voxel.mean_z);

            voxel.last_seen_sec =
              stamp_sec;
          }
        }

        map_size_after =
          global_voxel_map_.size();
      }

      if (map_limit_reached)
      {
        RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "Global map reached max_global_voxels=%zu.",
          max_global_voxels_);
      }

      const auto t_end =
        Clock::now();

      const double callback_ms =
        std::chrono::duration<double, std::milli>(
          t_end - t_begin).count();

      RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "[MAPPING] raw=%zu finite=%zu frame_voxels=%zu "
        "frame_outliers=%zu accepted=%zu global=%zu "
        "self_drop=%zu range_drop=%zu height_drop=%zu "
        "time=%.2fms",
        raw_points,
        finite_points,
        frame_voxels.size(),
        frame_outliers,
        accepted_voxels.size(),
        map_size_after,
        filtered_self,
        filtered_range,
        filtered_height,
        callback_ms);
    }
    catch (const tf2::TransformException & ex)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Mapping TF failed: %s -> %s | %s",
        msg->header.frame_id.c_str(),
        map_frame_.c_str(),
        ex.what());
    }
    catch (const std::exception & ex)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "Mapping callback error: %s",
        ex.what());
    }
  }


  /* ==========================================================
   *          低置信度老化 + 全局邻域过滤 + 地图快照
   * ========================================================== */

  std::vector<Point3D>
  buildFilteredSnapshot()
  {
    std::vector<Point3D> output;

    const double current_sec =
      now().seconds();

    std::lock_guard<std::mutex> lock(
      map_mutex_);


    /* --------------------------------------------------------
     * 删除长时间未再次命中的低置信度Voxel。
     * -------------------------------------------------------- */

    std::size_t pruned_voxels = 0;

    if (enable_low_confidence_pruning_)
    {
      for (auto it =
             global_voxel_map_.begin();
           it !=
             global_voxel_map_.end();)
      {
        const VoxelData & voxel =
          it->second;

        const double age =
          current_sec -
          voxel.last_seen_sec;

        if (voxel.hit_count <
              min_hits_to_publish_ &&
            age >
              low_confidence_max_age_sec_)
        {
          it =
            global_voxel_map_.erase(it);

          ++pruned_voxels;
        }
        else {
          ++it;
        }
      }
    }


    /* --------------------------------------------------------
     * 构造已经通过时序命中阈值的候选集合。
     * -------------------------------------------------------- */

    KeySet stable_keys;
    stable_keys.reserve(
      global_voxel_map_.size());

    for (const auto & item :
         global_voxel_map_)
    {
      if (item.second.hit_count >=
          min_hits_to_publish_)
      {
        stable_keys.insert(
          item.first);
      }
    }

    output.reserve(
      stable_keys.size());

    std::size_t global_outliers = 0;


    /* --------------------------------------------------------
     * 全局邻域支持过滤。
     * -------------------------------------------------------- */

    for (const auto & key :
         stable_keys)
    {
      const auto it =
        global_voxel_map_.find(key);

      if (it ==
          global_voxel_map_.end())
      {
        continue;
      }

      const VoxelData & voxel =
        it->second;

      bool keep = true;

      if (enable_global_outlier_filter_ &&
          global_min_neighbors_ > 0)
      {
        const int neighbors =
          countNeighbors(
            key,
            stable_keys,
            global_neighbor_radius_cells_,
            global_min_neighbors_);

        const bool strongly_confirmed =
          voxel.hit_count >=
          strong_hit_keep_threshold_;

        if (neighbors <
              global_min_neighbors_ &&
            !strongly_confirmed)
        {
          keep = false;
        }
      }

      if (!keep) {
        ++global_outliers;
        continue;
      }

      if (publish_voxel_centers_) {
        output.push_back(
          voxelCenter(key));
      }
      else {
        output.push_back(
          Point3D{
            voxel.mean_x,
            voxel.mean_y,
            voxel.mean_z
          });
      }
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "[FILTER] stored=%zu stable=%zu published=%zu "
      "global_outliers=%zu pruned_low_conf=%zu",
      global_voxel_map_.size(),
      stable_keys.size(),
      output.size(),
      global_outliers,
      pruned_voxels);

    return output;
  }


  /* ==========================================================
   *                       发布地图
   * ========================================================== */

  void publishGlobalMap()
  {
    const auto points =
      buildFilteredSnapshot();

    sensor_msgs::msg::PointCloud2 msg;

    msg.header.stamp =
      now();

    msg.header.frame_id =
      map_frame_;

    msg.height = 1;
    msg.width =
      static_cast<uint32_t>(
        points.size());

    msg.is_dense = true;

    sensor_msgs::PointCloud2Modifier
      modifier(msg);

    modifier.setPointCloud2FieldsByString(
      1,
      "xyz");

    modifier.resize(
      points.size());

    sensor_msgs::PointCloud2Iterator<float>
      iter_x(msg, "x");

    sensor_msgs::PointCloud2Iterator<float>
      iter_y(msg, "y");

    sensor_msgs::PointCloud2Iterator<float>
      iter_z(msg, "z");

    for (const auto & point :
         points)
    {
      *iter_x = point.x;
      *iter_y = point.y;
      *iter_z = point.z;

      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    map_pub_->publish(msg);
  }


  /* ==========================================================
   *                       清空地图
   * ========================================================== */

  void clearMapService(
    const std::shared_ptr<
      std_srvs::srv::Empty::Request>
      /*request*/,
    std::shared_ptr<
      std_srvs::srv::Empty::Response>
      /*response*/)
  {
    std::size_t old_size = 0;

    {
      std::lock_guard<std::mutex> lock(
        map_mutex_);

      old_size =
        global_voxel_map_.size();

      global_voxel_map_.clear();
    }

    RCLCPP_WARN(
      get_logger(),
      "Global map cleared: %zu voxels removed.",
      old_size);

    publishGlobalMap();
  }


  /* ==========================================================
   *                       保存地图
   * ========================================================== */

  void saveMapService(
    const std::shared_ptr<
      std_srvs::srv::Trigger::Request>
      /*request*/,
    std::shared_ptr<
      std_srvs::srv::Trigger::Response>
      response)
  {
    const auto points =
      buildFilteredSnapshot();

    if (points.empty())
    {
      response->success = false;
      response->message =
        "Filtered global map is empty.";

      return;
    }

    std::string error_message;

    if (!savePcdAscii(
        save_path_,
        points,
        error_message))
    {
      response->success = false;
      response->message =
        error_message;

      return;
    }

    response->success = true;
    response->message =
      "Saved " +
      std::to_string(points.size()) +
      " filtered points to " +
      save_path_;

    RCLCPP_WARN(
      get_logger(),
      "%s",
      response->message.c_str());
  }


  bool savePcdAscii(
    const std::string & file_path,
    const std::vector<Point3D> & points,
    std::string & error_message) const
  {
    try
    {
      const std::filesystem::path path(
        file_path);

      if (path.has_parent_path())
      {
        std::error_code ec;

        std::filesystem::create_directories(
          path.parent_path(),
          ec);

        if (ec)
        {
          error_message =
            "Cannot create directory: " +
            path.parent_path().string() +
            " | " +
            ec.message();

          return false;
        }
      }

      std::ofstream ofs(
        file_path);

      if (!ofs.is_open())
      {
        error_message =
          "Cannot open file: " +
          file_path;

        return false;
      }

      ofs << "# .PCD v0.7 - Point Cloud Data file format\n";
      ofs << "VERSION 0.7\n";
      ofs << "FIELDS x y z\n";
      ofs << "SIZE 4 4 4\n";
      ofs << "TYPE F F F\n";
      ofs << "COUNT 1 1 1\n";
      ofs << "WIDTH " << points.size() << "\n";
      ofs << "HEIGHT 1\n";
      ofs << "VIEWPOINT 0 0 0 1 0 0 0\n";
      ofs << "POINTS " << points.size() << "\n";
      ofs << "DATA ascii\n";

      ofs <<
        std::fixed <<
        std::setprecision(6);

      for (const auto & point :
           points)
      {
        ofs <<
          point.x << ' ' <<
          point.y << ' ' <<
          point.z << '\n';
      }

      if (!ofs.good())
      {
        error_message =
          "I/O error while writing: " +
          file_path;

        return false;
      }

      return true;
    }
    catch (const std::exception & ex)
    {
      error_message =
        std::string(
          "PCD save exception: ") +
        ex.what();

      return false;
    }
  }


private:
  /* ==========================================================
   *                         ROS接口
   * ========================================================== */

  rclcpp::Subscription<
    sensor_msgs::msg::PointCloud2>::SharedPtr
    cloud_sub_;

  rclcpp::Publisher<
    sensor_msgs::msg::PointCloud2>::SharedPtr
    map_pub_;

  rclcpp::Service<
    std_srvs::srv::Empty>::SharedPtr
    clear_srv_;

  rclcpp::Service<
    std_srvs::srv::Trigger>::SharedPtr
    save_srv_;

  rclcpp::TimerBase::SharedPtr
    publish_timer_;

  rclcpp::CallbackGroup::SharedPtr
    cloud_callback_group_;

  rclcpp::CallbackGroup::SharedPtr
    timer_callback_group_;

  rclcpp::CallbackGroup::SharedPtr
    service_callback_group_;


  /* ==========================================================
   *                           TF
   * ========================================================== */

  tf2_ros::Buffer
    tf_buffer_;

  tf2_ros::TransformListener
    tf_listener_;


  /* ==========================================================
   *                           参数
   * ========================================================== */

  std::string input_topic_;
  std::string output_topic_;

  std::string map_frame_;
  std::string base_frame_;

  float resolution_{0.20f};

  float self_filter_radius_{0.40f};
  float min_sensor_range_{0.30f};
  float max_sensor_range_{30.0f};

  uint32_t min_hits_to_publish_{3};

  double publish_rate_hz_{1.0};

  std::size_t
    max_global_voxels_{2000000};

  std::string save_path_;

  bool enable_height_filter_{false};
  float min_height_{-1000.0f};
  float max_height_{1000.0f};

  bool enable_frame_outlier_filter_{true};
  int frame_neighbor_radius_cells_{1};
  int frame_min_neighbors_{1};
  uint32_t
    frame_dense_voxel_keep_points_{4};

  bool enable_global_outlier_filter_{true};
  int global_neighbor_radius_cells_{1};
  int global_min_neighbors_{2};
  uint32_t
    strong_hit_keep_threshold_{8};

  bool
    enable_low_confidence_pruning_{true};

  double
    low_confidence_max_age_sec_{2.0};

  uint32_t
    fusion_history_limit_{20};

  bool
    publish_voxel_centers_{true};


  /* ==========================================================
   *                       全局Voxel地图
   * ========================================================== */

  mutable std::mutex
    map_mutex_;

  GlobalVoxelMap
    global_voxel_map_;
};


/* ============================================================
 *                           main
 * ============================================================ */

int main(
  int argc,
  char ** argv)
{
  rclcpp::init(
    argc,
    argv);

  auto node =
    std::make_shared<
      GlobalMappingNode>();

  rclcpp::executors::
    MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(),
      3);

  executor.add_node(
    node);

  executor.spin();

  rclcpp::shutdown();

  return 0;
}