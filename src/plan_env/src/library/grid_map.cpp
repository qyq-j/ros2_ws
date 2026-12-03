#include <utility>
#include <algorithm>
#include <cmath>

#include "plan_env/grid_map.h"

// #define current_img_ md_.depth_image_[image_cnt_ & 1]
// #define last_img_ md_.depth_image_[!(image_cnt_ & 1)]
using namespace std;
void GridMap::initMap(rclcpp::Node::SharedPtr node)
{
    node_ = std::move(node);

    /* get parameter */
    double x_size, y_size, z_size;
    node_->declare_parameter("grid_map/resolution", -1.0);
    node_->declare_parameter("grid_map/map_size_x", -1.0);
    node_->declare_parameter("grid_map/map_size_y", -1.0);
    node_->declare_parameter("grid_map/map_size_z", -1.0);
    node_->declare_parameter("grid_map/local_update_range_x", -1.0);
    node_->declare_parameter("grid_map/local_update_range_y", -1.0);
    node_->declare_parameter("grid_map/local_update_range_z", -1.0);
    node_->declare_parameter("grid_map/obstacles_inflation", -1.0);
    node_->declare_parameter("grid_map/fx", -1.0);
    node_->declare_parameter("grid_map/fy", -1.0);
    node_->declare_parameter("grid_map/cx", -1.0);
    node_->declare_parameter("grid_map/cy", -1.0);
    node_->declare_parameter("grid_map/use_depth_filter", true);
    node_->declare_parameter("grid_map/depth_filter_tolerance", -1.0);
    node_->declare_parameter("grid_map/depth_filter_maxdist", -1.0);
    node_->declare_parameter("grid_map/depth_filter_mindist", -1.0);
    node_->declare_parameter("grid_map/depth_filter_margin", -1);
    node_->declare_parameter("grid_map/k_depth_scaling_factor", -1.0);
    node_->declare_parameter("grid_map/skip_pixel", -1);
    node_->declare_parameter("grid_map/p_hit", 0.70);
    node_->declare_parameter("grid_map/p_miss", 0.35);
    node_->declare_parameter("grid_map/p_min", 0.12);
    node_->declare_parameter("grid_map/p_max", 0.97);
    node_->declare_parameter("grid_map/p_occ", 0.80);
    node_->declare_parameter("grid_map/min_ray_length", -0.1);
    node_->declare_parameter("grid_map/max_ray_length", -0.1);
    node_->declare_parameter("grid_map/visualization_truncate_height", -0.1);
    node_->declare_parameter("grid_map/virtual_ceil_height", -0.1);
    node_->declare_parameter("grid_map/virtual_ceil_yp", -0.1);
    node_->declare_parameter("grid_map/virtual_ceil_yn", -0.1);
    node_->declare_parameter("grid_map/show_occ_time", false);
    node_->declare_parameter("grid_map/pose_type", 1);
    node_->declare_parameter("grid_map/frame_id", "world");
    node_->declare_parameter("grid_map/local_map_margin", 1);
    node_->declare_parameter("grid_map/ground_height", 1.0);
    node_->declare_parameter("grid_map/odom_depth_timeout", 1.0);
    node_->declare_parameter("grid_map/rolling_map_enabled", true);
    node_->declare_parameter("grid_map/rolling_preserve_obstacles", false);
    node_->declare_parameter("grid_map/rolling_recenter_threshold_xy", 2.0);
    node_->declare_parameter("grid_map/rolling_recenter_threshold_z", 1.0);
    node_->declare_parameter("grid_map/cloud_clear_before_insert", true);
    node_->declare_parameter("grid_map/accept_empty_cloud_heartbeat", true);

    node_->get_parameter("grid_map/resolution", mp_.resolution_);
    node_->get_parameter("grid_map/map_size_x", x_size);
    node_->get_parameter("grid_map/map_size_y", y_size);
    node_->get_parameter("grid_map/map_size_z", z_size);
    node_->get_parameter("grid_map/local_update_range_x", mp_.local_update_range_(0));
    node_->get_parameter("grid_map/local_update_range_y", mp_.local_update_range_(1));
    node_->get_parameter("grid_map/local_update_range_z", mp_.local_update_range_(2));
    node_->get_parameter("grid_map/obstacles_inflation", mp_.obstacles_inflation_);
    node_->get_parameter("grid_map/fx", mp_.fx_);
    node_->get_parameter("grid_map/fy", mp_.fy_);
    node_->get_parameter("grid_map/cx", mp_.cx_);
    node_->get_parameter("grid_map/cy", mp_.cy_);
    node_->get_parameter("grid_map/use_depth_filter", mp_.use_depth_filter_);
    node_->get_parameter("grid_map/depth_filter_tolerance", mp_.depth_filter_tolerance_);
    node_->get_parameter("grid_map/depth_filter_maxdist", mp_.depth_filter_maxdist_);
    node_->get_parameter("grid_map/depth_filter_mindist", mp_.depth_filter_mindist_);
    node_->get_parameter("grid_map/depth_filter_margin", mp_.depth_filter_margin_);
    node_->get_parameter("grid_map/k_depth_scaling_factor", mp_.k_depth_scaling_factor_);
    node_->get_parameter("grid_map/skip_pixel", mp_.skip_pixel_);
    node_->get_parameter("grid_map/p_hit", mp_.p_hit_);
    node_->get_parameter("grid_map/p_miss", mp_.p_miss_);
    node_->get_parameter("grid_map/p_min", mp_.p_min_);
    node_->get_parameter("grid_map/p_max", mp_.p_max_);
    node_->get_parameter("grid_map/p_occ", mp_.p_occ_);
    node_->get_parameter("grid_map/min_ray_length", mp_.min_ray_length_);
    node_->get_parameter("grid_map/max_ray_length", mp_.max_ray_length_);
    node_->get_parameter("grid_map/visualization_truncate_height", mp_.visualization_truncate_height_);
    node_->get_parameter("grid_map/virtual_ceil_height", mp_.virtual_ceil_height_);
    node_->get_parameter("grid_map/virtual_ceil_yp", mp_.virtual_ceil_yp_);
    node_->get_parameter("grid_map/virtual_ceil_yn", mp_.virtual_ceil_yn_);
    node_->get_parameter("grid_map/show_occ_time", mp_.show_occ_time_);
    node_->get_parameter("grid_map/pose_type", mp_.pose_type_);
    node_->get_parameter("grid_map/frame_id", mp_.frame_id_);
    node_->get_parameter("grid_map/local_map_margin", mp_.local_map_margin_);
    node_->get_parameter("grid_map/ground_height", mp_.ground_height_);
    node_->get_parameter("grid_map/odom_depth_timeout", mp_.odom_depth_timeout_);
    node_->get_parameter("grid_map/rolling_map_enabled", mp_.rolling_map_enabled_);
    node_->get_parameter("grid_map/rolling_preserve_obstacles", mp_.rolling_preserve_obstacles_);
    node_->get_parameter("grid_map/rolling_recenter_threshold_xy", mp_.rolling_recenter_threshold_xy_);
    node_->get_parameter("grid_map/rolling_recenter_threshold_z", mp_.rolling_recenter_threshold_z_);
    node_->get_parameter("grid_map/cloud_clear_before_insert", mp_.cloud_clear_before_insert_);
    node_->get_parameter("grid_map/accept_empty_cloud_heartbeat", mp_.accept_empty_cloud_heartbeat_);

    // virtual_ceil_height is an absolute ego_map Z height. Do NOT clamp it to the
    // current rolling-map top, otherwise a small rolling map creates a fake occupied
    // plane at its upper boundary. Bounds are checked when the virtual ceiling is inserted.

    mp_.resolution_inv_ = 1 / mp_.resolution_;
    // A rolling local map is centered around the local origin initially and then
    // follows the aircraft in all three axes. A fixed map keeps the legacy
    // ground-height-based Z origin.
    mp_.map_origin_ = Eigen::Vector3d(
        -x_size / 2.0,
        -y_size / 2.0,
        mp_.rolling_map_enabled_ ? -z_size / 2.0 : mp_.ground_height_);
    mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

    // A rolling map must always keep its local fusion box inside the allocated window.
    // Clamp overly large values (the previous launch used 30 m even with a 25 m map).
    const double max_local_x = std::max(mp_.resolution_ * 4.0, 0.45 * x_size);
    const double max_local_y = std::max(mp_.resolution_ * 4.0, 0.45 * y_size);
    mp_.local_update_range_(0) = std::min(mp_.local_update_range_(0), max_local_x);
    mp_.local_update_range_(1) = std::min(mp_.local_update_range_(1), max_local_y);
    mp_.local_update_range_(2) = std::min(mp_.local_update_range_(2), std::max(mp_.resolution_ * 4.0, 0.45 * z_size));

    const double safe_threshold_x = std::max(mp_.resolution_, x_size * 0.5 - mp_.local_update_range_(0) - 2.0 * mp_.resolution_);
    const double safe_threshold_y = std::max(mp_.resolution_, y_size * 0.5 - mp_.local_update_range_(1) - 2.0 * mp_.resolution_);
    const double safe_threshold_z = std::max(mp_.resolution_, z_size * 0.5 - mp_.local_update_range_(2) - 2.0 * mp_.resolution_);
    mp_.rolling_recenter_threshold_xy_ = std::max(
        mp_.resolution_, std::min(mp_.rolling_recenter_threshold_xy_, std::min(safe_threshold_x, safe_threshold_y)));
    mp_.rolling_recenter_threshold_z_ = std::max(
        mp_.resolution_, std::min(mp_.rolling_recenter_threshold_z_, safe_threshold_z));

    mp_.prob_hit_log_ = logit(mp_.p_hit_);
    mp_.prob_miss_log_ = logit(mp_.p_miss_);
    mp_.clamp_min_log_ = logit(mp_.p_min_);
    mp_.clamp_max_log_ = logit(mp_.p_max_);
    mp_.min_occupancy_log_ = logit(mp_.p_occ_);
    mp_.unknown_flag_ = 0.01;

    cout << "hit: " << mp_.prob_hit_log_ << endl;
    cout << "miss: " << mp_.prob_miss_log_ << endl;
    cout << "min log: " << mp_.clamp_min_log_ << endl;
    cout << "max: " << mp_.clamp_max_log_ << endl;
    cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

    for (int i = 0; i < 3; ++i)
        mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

    mp_.map_min_boundary_ = mp_.map_origin_;
    mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;

    // initialize data buffers

    int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

    md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
    md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);

    md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
    md_.count_hit_ = vector<short>(buffer_size, 0);
    md_.flag_rayend_ = vector<char>(buffer_size, -1);
    md_.flag_traverse_ = vector<char>(buffer_size, -1);

    md_.raycast_num_ = 0;

    md_.proj_points_.resize(640 * 480 / mp_.skip_pixel_ / mp_.skip_pixel_);
    md_.proj_points_cnt = 0;

    md_.cam2body_ << 0.0, 0.0, 1.0, 0.0,
        -1.0, 0.0, 0.0, 0.0,
        0.0, -1.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 1.0;

    const auto bounds_topic=node_->declare_parameter<std::string>("grid_map/cloud_bounds_topic","");
    require_cloud_bounds_=!bounds_topic.empty();
    if(require_cloud_bounds_)cloud_bounds_sub_=node_->create_subscription<visualization_msgs::msg::Marker>(
        bounds_topic,rclcpp::QoS(8).reliable(),std::bind(&GridMap::cloudBoundsCallback,this,std::placeholders::_1));

    /* init callback */

    // 初始化 message_filters::Subscriber
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
        node_, "grid_map/depth", rclcpp::QoS(50).best_effort().get_rmw_qos_profile());

    extrinsic_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "/vins_estimator/extrinsic", 10,
        std::bind(&GridMap::extrinsicCallback, this, std::placeholders::_1));

    if (mp_.pose_type_ == POSE_STAMPED)
    {
        pose_sub_ = std::make_shared<message_filters::Subscriber<geometry_msgs::msg::PoseStamped>>(
            node_, "grid_map/pose", rclcpp::QoS(25).get_rmw_qos_profile());

        sync_image_pose_ = std::make_shared<message_filters::Synchronizer<SyncPolicyImagePose>>(
            SyncPolicyImagePose(100), *depth_sub_, *pose_sub_);
        sync_image_pose_->registerCallback(
            std::bind(&GridMap::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
    }
    else if (mp_.pose_type_ == ODOMETRY)
    {
        odom_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
            node_, "grid_map/odom", rclcpp::QoS(100).best_effort().get_rmw_qos_profile());

        sync_image_odom_ = std::make_shared<message_filters::Synchronizer<SyncPolicyImageOdom>>(
            SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_);
        sync_image_odom_->registerCallback(
            std::bind(&GridMap::depthOdomCallback, this, std::placeholders::_1, std::placeholders::_2));
    }

    // 使用独立的里程计和点云订阅
    indep_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        "grid_map/cloud", rclcpp::QoS(1), std::bind(&GridMap::cloudCallback, this, std::placeholders::_1));

    indep_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "grid_map/odom", rclcpp::QoS(100).best_effort(), std::bind(&GridMap::odomCallback, this, std::placeholders::_1));

    // 定时器
    occ_timer_ = node_->create_wall_timer(
        std::chrono::duration<double>(0.05),
        std::bind(&GridMap::updateOccupancyCallback, this));

    vis_timer_ = node_->create_wall_timer(
        std::chrono::duration<double>(0.11),
        std::bind(&GridMap::visCallback, this));

    // 发布者
    map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy", 10);
    map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy_inflate", 10);

    md_.occ_need_update_ = false;
    md_.local_updated_ = false;
    md_.has_first_depth_ = false;
    md_.has_odom_ = false;
    md_.has_cloud_ = false;
    md_.image_cnt_ = 0;

    md_.fuse_time_ = 0.0;
    md_.update_num_ = 0;
    md_.max_fuse_time_ = 0.0;

    md_.flag_depth_odom_timeout_ = true;
    md_.flag_use_depth_fusion = false;

    RCLCPP_WARN(node_->get_logger(),
        "GridMap rolling=%s size=[%.1f %.1f %.1f] local_update=[%.1f %.1f %.1f] recenter_xy=%.2fm recenter_z=%.2fm cloud_clear=%s empty_heartbeat=%s origin=[%.2f %.2f %.2f]",
        mp_.rolling_map_enabled_ ? "ON" : "OFF",
        mp_.map_size_(0), mp_.map_size_(1), mp_.map_size_(2),
        mp_.local_update_range_(0), mp_.local_update_range_(1), mp_.local_update_range_(2),
        mp_.rolling_recenter_threshold_xy_, mp_.rolling_recenter_threshold_z_,
        mp_.cloud_clear_before_insert_ ? "ON" : "OFF",
        mp_.accept_empty_cloud_heartbeat_ ? "ON" : "OFF",
        mp_.map_origin_(0), mp_.map_origin_(1), mp_.map_origin_(2));

    // rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
    // rand_noise2_ = normal_distribution<double>(0, 0.2);
    // random_device rd;
    // eng_ = default_random_engine(rd());
}

void GridMap::shiftRollingMap3D(const Eigen::Vector3i& shift_voxels)
{
    if (shift_voxels.x() == 0 && shift_voxels.y() == 0 && shift_voxels.z() == 0)
        return;

    const int nx = mp_.map_voxel_num_(0);
    const int ny = mp_.map_voxel_num_(1);
    const int nz = mp_.map_voxel_num_(2);
    const int buffer_size = nx * ny * nz;

    std::vector<double> new_occ(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
    std::vector<char> new_inf(buffer_size, 0);

    // Preserve only cells that overlap the shifted world-space window.
    // For live point-cloud fusion the launch disables preservation, so every
    // frame is rebuilt from the current /ego/cloud_map and stale ghosts cannot survive.
    if (mp_.rolling_preserve_obstacles_)
    {
        for (int x = 0; x < nx; ++x)
            for (int y = 0; y < ny; ++y)
                for (int z = 0; z < nz; ++z)
                {
                    const int new_x = x - shift_voxels.x();
                    const int new_y = y - shift_voxels.y();
                    const int new_z = z - shift_voxels.z();
                    if (new_x < 0 || new_x >= nx ||
                        new_y < 0 || new_y >= ny ||
                        new_z < 0 || new_z >= nz)
                        continue;

                    const int old_addr = x * ny * nz + y * nz + z;
                    const int new_addr = new_x * ny * nz + new_y * nz + new_z;
                    new_occ[new_addr] = md_.occupancy_buffer_[old_addr];
                    new_inf[new_addr] = md_.occupancy_buffer_inflate_[old_addr];
                }
    }

    md_.occupancy_buffer_.swap(new_occ);
    md_.occupancy_buffer_inflate_.swap(new_inf);

    // Raycast bookkeeping is index based; after a rolling-window shift every
    // cached index belongs to a different world position and must be reset.
    std::fill(md_.count_hit_and_miss_.begin(), md_.count_hit_and_miss_.end(), 0);
    std::fill(md_.count_hit_.begin(), md_.count_hit_.end(), 0);
    std::fill(md_.flag_rayend_.begin(), md_.flag_rayend_.end(), -1);
    std::fill(md_.flag_traverse_.begin(), md_.flag_traverse_.end(), -1);
    std::queue<Eigen::Vector3i> empty_queue;
    md_.cache_voxel_.swap(empty_queue);

    mp_.map_origin_ += shift_voxels.cast<double>() * mp_.resolution_;
    mp_.map_min_boundary_ = mp_.map_origin_;
    mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;

    Eigen::Vector3d local_min = md_.camera_pos_ - mp_.local_update_range_;
    Eigen::Vector3d local_max = md_.camera_pos_ + mp_.local_update_range_;
    posToIndex(local_min, md_.local_bound_min_);
    posToIndex(local_max, md_.local_bound_max_);
    boundIndex(md_.local_bound_min_);
    boundIndex(md_.local_bound_max_);

    RCLCPP_INFO(node_->get_logger(),
        "Rolling GridMap shifted [%d %d %d] voxels ([%.2f %.2f %.2f] m), new XYZ=[%.2f..%.2f, %.2f..%.2f, %.2f..%.2f]",
        shift_voxels.x(), shift_voxels.y(), shift_voxels.z(),
        shift_voxels.x() * mp_.resolution_,
        shift_voxels.y() * mp_.resolution_,
        shift_voxels.z() * mp_.resolution_,
        mp_.map_min_boundary_(0), mp_.map_max_boundary_(0),
        mp_.map_min_boundary_(1), mp_.map_max_boundary_(1),
        mp_.map_min_boundary_(2), mp_.map_max_boundary_(2));
}

void GridMap::maybeRecenterRollingMap(const Eigen::Vector3d& center)
{
    if (!mp_.rolling_map_enabled_ || !center.allFinite())
        return;

    const Eigen::Vector3d current_center = mp_.map_origin_ + 0.5 * mp_.map_size_;
    const Eigen::Vector3d delta = center - current_center;

    const bool need_xy = std::fabs(delta.x()) >= mp_.rolling_recenter_threshold_xy_ ||
                         std::fabs(delta.y()) >= mp_.rolling_recenter_threshold_xy_;
    const bool need_z = std::fabs(delta.z()) >= mp_.rolling_recenter_threshold_z_;
    if (!need_xy && !need_z)
        return;

    // Align shifts to voxel boundaries so retained cells keep exact world coordinates.
    Eigen::Vector3i shift_voxels(
        need_xy ? static_cast<int>(std::llround(delta.x() * mp_.resolution_inv_)) : 0,
        need_xy ? static_cast<int>(std::llround(delta.y() * mp_.resolution_inv_)) : 0,
        need_z  ? static_cast<int>(std::llround(delta.z() * mp_.resolution_inv_)) : 0);

    shiftRollingMap3D(shift_voxels);
}

void GridMap::resetBuffer()
{
    Eigen::Vector3d min_pos = mp_.map_min_boundary_;
    Eigen::Vector3d max_pos = mp_.map_max_boundary_;

    resetBuffer(min_pos, max_pos);

    md_.local_bound_min_ = Eigen::Vector3i::Zero();
    md_.local_bound_max_ = mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
}

void GridMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{
    Eigen::Vector3i min_id, max_id;
    posToIndex(min_pos, min_id);
    posToIndex(max_pos, max_id);

    boundIndex(min_id);
    boundIndex(max_id);

    /* reset occ and dist buffer */
    for (int x = min_id(0); x <= max_id(0); ++x)
        for (int y = min_id(1); y <= max_id(1); ++y)
            for (int z = min_id(2); z <= max_id(2); ++z)
            {
                md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
            }
}

int GridMap::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
    if (occ != 1 && occ != 0)
        return INVALID_IDX;

    Eigen::Vector3i id;
    posToIndex(pos, id);
    int idx_ctns = toAddress(id);

    md_.count_hit_and_miss_[idx_ctns] += 1;

    if (md_.count_hit_and_miss_[idx_ctns] == 1)
    {
        md_.cache_voxel_.push(id);
    }

    if (occ == 1)
        md_.count_hit_[idx_ctns] += 1;

    return idx_ctns;
}

void GridMap::projectDepthImage()
{
    // md_.proj_points_.clear();
    md_.proj_points_cnt = 0;

    uint16_t* row_ptr;
    // int cols = current_img_.cols, rows = current_img_.rows;
    int cols = md_.depth_image_.cols;
    int rows = md_.depth_image_.rows;
    int skip_pix = mp_.skip_pixel_;

    double depth;

    Eigen::Matrix3d camera_r = md_.camera_r_m_;

    if (!mp_.use_depth_filter_)
    {
        for (int v = 0; v < rows; v += skip_pix)
        {
            row_ptr = md_.depth_image_.ptr<uint16_t>(v);

            for (int u = 0; u < cols; u += skip_pix)
            {
                Eigen::Vector3d proj_pt;
                depth = (*row_ptr++) / mp_.k_depth_scaling_factor_;
                proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
                proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
                proj_pt(2) = depth;

                proj_pt = camera_r * proj_pt + md_.camera_pos_;

                if (u == 320 && v == 240)
                    std::cout << "depth: " << depth << std::endl;
                md_.proj_points_[md_.proj_points_cnt++] = proj_pt;
            }
        }
    }
    /* use depth filter */
    else
    {
        if (!md_.has_first_depth_)
            md_.has_first_depth_ = true;
        else
        {
            Eigen::Vector3d pt_cur, pt_world, pt_reproj;

            Eigen::Matrix3d last_camera_r_inv;
            last_camera_r_inv = md_.last_camera_r_m_.inverse();
            const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

            for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
            {
                row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

                for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
                     u += mp_.skip_pixel_)
                {
                    depth = (*row_ptr) * inv_factor;
                    row_ptr = row_ptr + mp_.skip_pixel_;

                    // filter depth
                    // depth += rand_noise_(eng_);
                    // if (depth > 0.01) depth += rand_noise2_(eng_);

                    if (*row_ptr == 0)
                    {
                        depth = mp_.max_ray_length_ + 0.1;
                    }
                    else if (depth < mp_.depth_filter_mindist_)
                    {
                        continue;
                    }
                    else if (depth > mp_.depth_filter_maxdist_)
                    {
                        depth = mp_.max_ray_length_ + 0.1;
                    }

                    // project to world frame
                    pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
                    pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
                    pt_cur(2) = depth;

                    pt_world = camera_r * pt_cur + md_.camera_pos_;
                    // if (!isInMap(pt_world)) {
                    //   pt_world = closetPointInMap(pt_world, md_.camera_pos_);
                    // }

                    md_.proj_points_[md_.proj_points_cnt++] = pt_world;

                    // check consistency with last image, disabled...
                    if (false)
                    {
                        pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
                        double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
                        double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

                        if (uu >= 0 && uu < cols && vv >= 0 && vv < rows)
                        {
                            if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                                pt_reproj.z()) < mp_.depth_filter_tolerance_)
                            {
                                md_.proj_points_[md_.proj_points_cnt++] = pt_world;
                            }
                        }
                        else
                        {
                            md_.proj_points_[md_.proj_points_cnt++] = pt_world;
                        }
                    }
                }
            }
        }
    }

    /* maintain camera pose for consistency check */

    md_.last_camera_pos_ = md_.camera_pos_;
    md_.last_camera_r_m_ = md_.camera_r_m_;
    md_.last_depth_image_ = md_.depth_image_;
}

void GridMap::raycastProcess()
{
    // if (md_.proj_points_.size() == 0)
    if (md_.proj_points_cnt == 0)
        return;

    rclcpp::Time t1, t2;

    md_.raycast_num_ += 1;

    int vox_idx;
    double length;

    // bounding box of updated region
    double min_x = mp_.map_max_boundary_(0);
    double min_y = mp_.map_max_boundary_(1);
    double min_z = mp_.map_max_boundary_(2);

    double max_x = mp_.map_min_boundary_(0);
    double max_y = mp_.map_min_boundary_(1);
    double max_z = mp_.map_min_boundary_(2);

    RayCaster raycaster;
    Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
    Eigen::Vector3d ray_pt, pt_w;

    for (int i = 0; i < md_.proj_points_cnt; ++i)
    {
        pt_w = md_.proj_points_[i];

        // set flag for projected point

        if (!isInMap(pt_w))
        {
            pt_w = closetPointInMap(pt_w, md_.camera_pos_);

            length = (pt_w - md_.camera_pos_).norm();
            if (length > mp_.max_ray_length_)
            {
                pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
            }
            vox_idx = setCacheOccupancy(pt_w, 0);
        }
        else
        {
            length = (pt_w - md_.camera_pos_).norm();

            if (length > mp_.max_ray_length_)
            {
                pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
                vox_idx = setCacheOccupancy(pt_w, 0);
            }
            else
            {
                vox_idx = setCacheOccupancy(pt_w, 1);
            }
        }

        max_x = max(max_x, pt_w(0));
        max_y = max(max_y, pt_w(1));
        max_z = max(max_z, pt_w(2));

        min_x = min(min_x, pt_w(0));
        min_y = min(min_y, pt_w(1));
        min_z = min(min_z, pt_w(2));

        // raycasting between camera center and point

        if (vox_idx != INVALID_IDX)
        {
            if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
            {
                continue;
            }
            else
            {
                md_.flag_rayend_[vox_idx] = md_.raycast_num_;
            }
        }

        raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

        while (raycaster.step(ray_pt))
        {
            Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
            length = (tmp - md_.camera_pos_).norm();

            // if (length < mp_.min_ray_length_) break;

            vox_idx = setCacheOccupancy(tmp, 0);

            if (vox_idx != INVALID_IDX)
            {
                if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
                {
                    break;
                }
                else
                {
                    md_.flag_traverse_[vox_idx] = md_.raycast_num_;
                }
            }
        }
    }

    min_x = min(min_x, md_.camera_pos_(0));
    min_y = min(min_y, md_.camera_pos_(1));
    min_z = min(min_z, md_.camera_pos_(2));

    max_x = max(max_x, md_.camera_pos_(0));
    max_y = max(max_y, md_.camera_pos_(1));
    max_z = max(max_z, md_.camera_pos_(2));
    max_z = max(max_z, mp_.ground_height_);

    posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
    posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
    boundIndex(md_.local_bound_min_);
    boundIndex(md_.local_bound_max_);

    md_.local_updated_ = true;

    // update occupancy cached in queue
    Eigen::Vector3d local_range_min = md_.camera_pos_ - mp_.local_update_range_;
    Eigen::Vector3d local_range_max = md_.camera_pos_ + mp_.local_update_range_;

    Eigen::Vector3i min_id, max_id;
    posToIndex(local_range_min, min_id);
    posToIndex(local_range_max, max_id);
    boundIndex(min_id);
    boundIndex(max_id);

    // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

    while (!md_.cache_voxel_.empty())
    {
        Eigen::Vector3i idx = md_.cache_voxel_.front();
        int idx_ctns = toAddress(idx);
        md_.cache_voxel_.pop();

        double log_odds_update =
            md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns]
                ? mp_.prob_hit_log_
                : mp_.prob_miss_log_;

        md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

        if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
        {
            continue;
        }
        else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
        {
            md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
            continue;
        }

        bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
            idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
        if (!in_local)
        {
            md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
        }

        md_.occupancy_buffer_[idx_ctns] =
            std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                     mp_.clamp_max_log_);
    }
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d& pt, const Eigen::Vector3d& camera_pt)
{
    Eigen::Vector3d diff = pt - camera_pt;
    Eigen::Vector3d max_tc = mp_.map_max_boundary_ - camera_pt;
    Eigen::Vector3d min_tc = mp_.map_min_boundary_ - camera_pt;

    double min_t = 1000000;

    for (int i = 0; i < 3; ++i)
    {
        if (fabs(diff[i]) > 0)
        {
            double t1 = max_tc[i] / diff[i];
            if (t1 > 0 && t1 < min_t)
                min_t = t1;

            double t2 = min_tc[i] / diff[i];
            if (t2 > 0 && t2 < min_t)
                min_t = t2;
        }
    }

    return camera_pt + (min_t - 1e-3) * diff;
}

void GridMap::clearAndInflateLocalMap()
{
    /*clear outside local*/
    const int vec_margin = 5;
    // Eigen::Vector3i min_vec_margin = min_vec - Eigen::Vector3i(vec_margin,
    // vec_margin, vec_margin); Eigen::Vector3i max_vec_margin = max_vec +
    // Eigen::Vector3i(vec_margin, vec_margin, vec_margin);

    Eigen::Vector3i min_cut = md_.local_bound_min_ -
        Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
    Eigen::Vector3i max_cut = md_.local_bound_max_ +
        Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
    boundIndex(min_cut);
    boundIndex(max_cut);

    Eigen::Vector3i min_cut_m = min_cut - Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
    Eigen::Vector3i max_cut_m = max_cut + Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
    boundIndex(min_cut_m);
    boundIndex(max_cut_m);

    // clear data outside the local range

    for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
        for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
        {
            for (int z = min_cut_m(2); z < min_cut(2); ++z)
            {
                int idx = toAddress(x, y, z);
                md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
            }

            for (int z = max_cut(2) + 1; z <= max_cut_m(2); ++z)
            {
                int idx = toAddress(x, y, z);
                md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
            }
        }

    for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
        for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
        {
            for (int y = min_cut_m(1); y < min_cut(1); ++y)
            {
                int idx = toAddress(x, y, z);
                md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
            }

            for (int y = max_cut(1) + 1; y <= max_cut_m(1); ++y)
            {
                int idx = toAddress(x, y, z);
                md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
            }
        }

    for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
        for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
        {
            for (int x = min_cut_m(0); x < min_cut(0); ++x)
            {
                int idx = toAddress(x, y, z);
                md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
            }

            for (int x = max_cut(0) + 1; x <= max_cut_m(0); ++x)
            {
                int idx = toAddress(x, y, z);
                md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
            }
        }

    // inflate occupied voxels to compensate robot size

    int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
    // int inf_step_z = 1;
    vector<Eigen::Vector3i> inf_pts(pow(2 * inf_step + 1, 3));
    // inf_pts.resize(4 * inf_step + 3);
    Eigen::Vector3i inf_pt;

    // clear outdated data
    for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
        for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
            for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
            {
                md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
            }

    // inflate obstacles
    for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
        for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
            for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
            {
                if (md_.occupancy_buffer_[toAddress(x, y, z)] > mp_.min_occupancy_log_)
                {
                    inflatePoint(Eigen::Vector3i(x, y, z), inf_step, inf_pts);

                    for (int k = 0; k < (int)inf_pts.size(); ++k)
                    {
                        inf_pt = inf_pts[k];
                        int idx_inf = toAddress(inf_pt);
                        if (idx_inf < 0 ||
                            idx_inf >= mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2))
                        {
                            continue;
                        }
                        md_.occupancy_buffer_inflate_[idx_inf] = 1;
                    }
                }
            }

    // add virtual ceiling to limit flight height
    if (mp_.virtual_ceil_height_ > -0.5)
    {
        const int ceil_id = static_cast<int>(
            std::floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_)) - 1;
        if (ceil_id >= 0 && ceil_id < mp_.map_voxel_num_(2))
        {
            for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
                for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
                {
                    md_.occupancy_buffer_inflate_[toAddress(x, y, ceil_id)] = 1;
                }
        }
    }
}

void GridMap::visCallback()
{
    publishMapInflate(true);
    publishMap();
}

void GridMap::updateOccupancyCallback()
{
    const bool timed_out = input_watchdog_.timedOut(mp_.odom_depth_timeout_);
    if (timed_out && !md_.flag_depth_odom_timeout_)
    {
        RCLCPP_ERROR(node_->get_logger(), "Planning odometry or cloud/depth input lost (receipt timeout %.2fs)",
                     mp_.odom_depth_timeout_);
    }
    md_.flag_depth_odom_timeout_ = timed_out;
    if (!md_.occ_need_update_ || timed_out)
        return;

    /* update occupancy */
    // ros::Time t1, t2, t3, t4;
    // t1 = ros::Time::now();

    projectDepthImage();
    // t2 = ros::Time::now();
    raycastProcess();
    // t3 = ros::Time::now();

    if (md_.local_updated_)
        clearAndInflateLocalMap();

    // t4 = ros::Time::now();

    // cout << setprecision(7);
    // cout << "t2=" << (t2-t1).toSec() << " t3=" << (t3-t2).toSec() << " t4=" << (t4-t3).toSec() << endl;;

    // md_.fuse_time_ += (t2 - t1).toSec();
    // md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

    // if (mp_.show_occ_time_)
    //   ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
    //            md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

    md_.occ_need_update_ = false;
    md_.local_updated_ = false;
}

void GridMap::depthPoseCallback(const sensor_msgs::msg::Image::ConstPtr& img,
                                const geometry_msgs::msg::PoseStamped::ConstPtr& pose)
{
    if (!img || !pose)
        return;
    const auto& p = pose->pose.position;
    const auto& q = pose->pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
        q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z < 1e-12)
        return;
    /* get depth image */
    cv_bridge::CvImagePtr cv_ptr;
    cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
    {
        (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
    }
    cv_ptr->image.copyTo(md_.depth_image_);

    // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

    /* get pose */
    md_.camera_pos_(0) = pose->pose.position.x;
    md_.camera_pos_(1) = pose->pose.position.y;
    md_.camera_pos_(2) = pose->pose.position.z;
    md_.camera_r_m_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                         pose->pose.orientation.y, pose->pose.orientation.z)
        .toRotationMatrix();
    if (isInMap(md_.camera_pos_))
    {
        md_.has_odom_ = true;
        input_watchdog_.noteOdometry();
        input_watchdog_.noteObservation();
        md_.update_num_ += 1;
        md_.occ_need_update_ = true;
    }
    else
    {
        md_.occ_need_update_ = false;
    }

    md_.flag_use_depth_fusion = true;
}

void GridMap::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
    if (!odom || !std::isfinite(odom->pose.pose.position.x) ||
        !std::isfinite(odom->pose.pose.position.y) || !std::isfinite(odom->pose.pose.position.z))
        return;
    if (md_.has_first_depth_)
        return;
    md_.camera_pos_(0) = odom->pose.pose.position.x;
    md_.camera_pos_(1) = odom->pose.pose.position.y;
    md_.camera_pos_(2) = odom->pose.pose.position.z;

    md_.has_odom_ = true;
    input_watchdog_.noteOdometry();
}

void GridMap::cloudBoundsCallback(visualization_msgs::msg::Marker::ConstSharedPtr msg)
{
    if(!msg||msg->header.frame_id!=mp_.frame_id_||msg->ns!="ego_local_window"||msg->id!=0||
       msg->type!=visualization_msgs::msg::Marker::CUBE||msg->action!=visualization_msgs::msg::Marker::ADD)return;
    const Eigen::Vector3d center(msg->pose.position.x,msg->pose.position.y,msg->pose.position.z);
    const Eigen::Vector3d extent(msg->scale.x,msg->scale.y,msg->scale.z);
    const auto &q=msg->pose.orientation;
    if(!center.allFinite()||!extent.allFinite()||(extent.array()<2).any()||(extent.array()>200).any()||
       !std::isfinite(q.w)||std::fabs(q.w-1)>1e-6||q.x!=0||q.y!=0||q.z!=0)return;
    const int64_t stamp=rclcpp::Time(msg->header.stamp).nanoseconds();
    if(stamp<=accepted_cloud_stamp_||stamp<=0)return;
    cloud_bounds_queue_.push_back(msg);
    while(cloud_bounds_queue_.size()>8)cloud_bounds_queue_.pop_front();
    if(pending_bounded_cloud_&&pending_bounded_cloud_->header.stamp==msg->header.stamp) {
        const auto pending=pending_bounded_cloud_;cloudCallback(pending);
    }
}

void GridMap::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstPtr& img)
{
    if (!img)
        return;
    visualization_msgs::msg::Marker::ConstSharedPtr matched_bounds;
    if(require_cloud_bounds_) {
        const int64_t stamp=rclcpp::Time(img->header.stamp).nanoseconds();
        if(img->header.frame_id!=mp_.frame_id_||stamp<=accepted_cloud_stamp_||stamp<=0)return;
        if(pending_bounded_cloud_!=img) {
            if(pending_bounded_cloud_&&stamp<rclcpp::Time(pending_bounded_cloud_->header.stamp).nanoseconds())return;
            pending_bounded_cloud_=img;pending_cloud_receipt_=std::chrono::steady_clock::now();
        }
        if(std::chrono::duration<double>(std::chrono::steady_clock::now()-pending_cloud_receipt_).count()>mp_.odom_depth_timeout_)return;
        for(auto it=cloud_bounds_queue_.rbegin();it!=cloud_bounds_queue_.rend();++it)
            if((*it)->header.stamp==img->header.stamp) {matched_bounds=*it;break;}
        if(!matched_bounds)return; // Keep the previous paired map; never apply an unmatched size.
    }

    pcl::PointCloud<pcl::PointXYZ> latest_cloud;
    pcl::fromROSMsg(*img, latest_cloud);

    // IMPORTANT: an empty cloud can be a valid sensor heartbeat. In this project
    // merge_pointclouds intentionally publishes a zero-point PointCloud2 when at
    // least one configured sensor is fresh but no obstacle return exists. Do not
    // confuse that state with sensor loss. True sensor loss produces no message.
    md_.has_cloud_ = true;

    if (!md_.has_odom_ || !input_watchdog_.odometryFresh(mp_.odom_depth_timeout_))
    {
        std::cout << "no odom!" << std::endl;
        return;
    }

    if (!md_.camera_pos_.allFinite())
        return;

    const bool empty_cloud = latest_cloud.points.empty();
    if (empty_cloud && !mp_.accept_empty_cloud_heartbeat_)
        return;

    if(matched_bounds) {
        const auto &p=matched_bounds->pose.position;const auto &scale=matched_bounds->scale;
        const Eigen::Vector3d center(p.x,p.y,p.z),extent(scale.x,scale.y,scale.z);
        // Both messages have passed validation; commit bounds with this cloud.
        cloud_bounds_min_=center-.5*extent;cloud_bounds_max_=center+.5*extent;
        cloud_bounds_valid_=true;accepted_cloud_stamp_=rclcpp::Time(img->header.stamp).nanoseconds();
        pending_bounded_cloud_.reset();
    }
    input_watchdog_.noteObservation();

    // Keep the finite voxel window centered on the aircraft in X/Y/Z even when
    // the fresh scan contains zero obstacle points. This is the key to maintaining
    // planning at high altitude / open space.
    maybeRecenterRollingMap(md_.camera_pos_);

    // /ego/cloud_map is a live local obstacle cloud. Rebuild the inflated occupancy
    // from every fresh frame, including an empty frame. A fresh empty frame therefore
    // means "currently no obstacle returns" rather than "mapping stopped".
    if (mp_.cloud_clear_before_insert_)
    {
        std::fill(md_.occupancy_buffer_inflate_.begin(), md_.occupancy_buffer_inflate_.end(), 0);
    }
    else if (!empty_cloud)
    {
        this->resetBuffer(md_.camera_pos_ - mp_.local_update_range_,
                          md_.camera_pos_ + mp_.local_update_range_);
    }

    // Always refresh the local bounds around the vehicle. Otherwise an empty cloud
    // leaves the previous bounds frozen and RViz/planning can appear to stop even
    // though odometry and sensor heartbeats are healthy.
    if (empty_cloud)
    {
        Eigen::Vector3d local_min = md_.camera_pos_ - mp_.local_update_range_;
        Eigen::Vector3d local_max = md_.camera_pos_ + mp_.local_update_range_;
        posToIndex(local_min, md_.local_bound_min_);
        posToIndex(local_max, md_.local_bound_max_);
        boundIndex(md_.local_bound_min_);
        boundIndex(md_.local_bound_max_);

        RCLCPP_INFO_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000,
            "Fresh empty cloud heartbeat: rolling map kept alive at ENU=(%.2f %.2f %.2f)",
            md_.camera_pos_(0), md_.camera_pos_(1), md_.camera_pos_(2));
        return;
    }

    pcl::PointXYZ pt;
    Eigen::Vector3d p3d, p3d_inf;

    int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
    int inf_step_z = 1;

    double max_x, max_y, max_z, min_x, min_y, min_z;

    min_x = mp_.map_max_boundary_(0);
    min_y = mp_.map_max_boundary_(1);
    min_z = mp_.map_max_boundary_(2);

    max_x = mp_.map_min_boundary_(0);
    max_y = mp_.map_min_boundary_(1);
    max_z = mp_.map_min_boundary_(2);

    for (size_t i = 0; i < latest_cloud.points.size(); ++i)
    {
        pt = latest_cloud.points[i];
        p3d(0) = pt.x, p3d(1) = pt.y, p3d(2) = pt.z;

        /* point inside update range */
        Eigen::Vector3d devi = p3d - md_.camera_pos_;
        Eigen::Vector3i inf_pt;

        if (require_cloud_bounds_ ? insideCloudBounds(p3d) :
            (fabs(devi(0)) < mp_.local_update_range_(0) && fabs(devi(1)) < mp_.local_update_range_(1) &&
             fabs(devi(2)) < mp_.local_update_range_(2)))
        {
            /* inflate the point */
            // 点云膨胀
            for (int x = -inf_step; x <= inf_step; ++x)
                for (int y = -inf_step; y <= inf_step; ++y)
                    for (int z = -inf_step_z; z <= inf_step_z; ++z)
                    {
                        p3d_inf(0) = pt.x + x * mp_.resolution_;
                        p3d_inf(1) = pt.y + y * mp_.resolution_;
                        p3d_inf(2) = pt.z + z * mp_.resolution_;

                        max_x = max(max_x, p3d_inf(0));
                        max_y = max(max_y, p3d_inf(1));
                        max_z = max(max_z, p3d_inf(2));

                        min_x = min(min_x, p3d_inf(0));
                        min_y = min(min_y, p3d_inf(1));
                        min_z = min(min_z, p3d_inf(2));

                        posToIndex(p3d_inf, inf_pt);

                        if (!isInMap(inf_pt))
                            continue;

                        int idx_inf = toAddress(inf_pt);

                        md_.occupancy_buffer_inflate_[idx_inf] = 1;
                    }
        }
    }

    min_x = min(min_x, md_.camera_pos_(0));
    min_y = min(min_y, md_.camera_pos_(1));
    min_z = min(min_z, md_.camera_pos_(2));

    max_x = max(max_x, md_.camera_pos_(0));
    max_y = max(max_y, md_.camera_pos_(1));
    max_z = max(max_z, md_.camera_pos_(2));

    max_z = max(max_z, mp_.ground_height_);

    posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
    posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);

    // 更新局部地图边界
    boundIndex(md_.local_bound_min_);
    boundIndex(md_.local_bound_max_);

    // add virtual ceiling to limit flight height
    // 添加虚拟天花板控制飞行高度
    if (mp_.virtual_ceil_height_ > -0.5)
    {
        const int ceil_id = static_cast<int>(
            std::floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_)) - 1;
        if (ceil_id >= 0 && ceil_id < mp_.map_voxel_num_(2))
        {
            for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
                for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
                {
                    md_.occupancy_buffer_inflate_[toAddress(x, y, ceil_id)] = 1;
                }
        }
    }
}

void GridMap::publishMap()
{
    if (map_pub_->get_subscription_count() <= 0)
        return;

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    Eigen::Vector3i min_cut = md_.local_bound_min_;
    Eigen::Vector3i max_cut = md_.local_bound_max_;

    int lmm = mp_.local_map_margin_ / 2;
    min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
    max_cut += Eigen::Vector3i(lmm, lmm, lmm);

    boundIndex(min_cut);
    boundIndex(max_cut);

    for (int x = min_cut(0); x <= max_cut(0); ++x)
        for (int y = min_cut(1); y <= max_cut(1); ++y)
            for (int z = min_cut(2); z <= max_cut(2); ++z)
            {
                if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.min_occupancy_log_)
                    continue;

                Eigen::Vector3d pos;
                indexToPos(Eigen::Vector3i(x, y, z), pos);
                if (pos(2) > mp_.visualization_truncate_height_)
                    continue;

                pt.x = pos(0);
                pt.y = pos(1);
                pt.z = pos(2);
                cloud.push_back(pt);
            }

    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = mp_.frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;

    pcl::toROSMsg(cloud, cloud_msg);
    map_pub_->publish(cloud_msg);
}

void GridMap::publishMapInflate(bool all_info)
{
    if (map_inf_pub_->get_subscription_count() <= 0)
        return;

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    Eigen::Vector3i min_cut = md_.local_bound_min_;
    Eigen::Vector3i max_cut = md_.local_bound_max_;

    if (all_info)
    {
        int lmm = mp_.local_map_margin_;
        min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
        max_cut += Eigen::Vector3i(lmm, lmm, lmm);
    }

    boundIndex(min_cut);
    boundIndex(max_cut);

    for (int x = min_cut(0); x <= max_cut(0); ++x)
        for (int y = min_cut(1); y <= max_cut(1); ++y)
            for (int z = min_cut(2); z <= max_cut(2); ++z)
            {
                if (md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 0)
                    continue;

                Eigen::Vector3d pos;
                indexToPos(Eigen::Vector3i(x, y, z), pos);
                if (pos(2) > mp_.visualization_truncate_height_)
                    continue;

                pt.x = pos(0);
                pt.y = pos(1);
                pt.z = pos(2);
                cloud.push_back(pt);
            }

    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = mp_.frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;

    pcl::toROSMsg(cloud, cloud_msg);
    map_inf_pub_->publish(cloud_msg);

    // RCLCPP_INFO(rclcpp::get_logger("publishMapInflate"), "pub map");
}

bool GridMap::odomValid() { return md_.has_odom_ && input_watchdog_.odometryFresh(mp_.odom_depth_timeout_); }

bool GridMap::hasDepthObservation() { return md_.has_first_depth_; }

Eigen::Vector3d GridMap::getOrigin() { return mp_.map_origin_; }

// int GridMap::getVoxelNum() {
//   return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
// }

void GridMap::getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size)
{
    ori = mp_.map_origin_, size = mp_.map_size_;
    if(require_cloud_bounds_) {
        if(!cloud_bounds_valid_) {size.setZero();return;}
        const double margin=mp_.obstacles_inflation_+mp_.resolution_;
        const Eigen::Vector3d maximum=(mp_.map_origin_+mp_.map_size_).cwiseMin(cloud_bounds_max_-Eigen::Vector3d::Constant(margin));
        ori=ori.cwiseMax(cloud_bounds_min_+Eigen::Vector3d::Constant(margin));
        size=(maximum-ori).cwiseMax(0.0);
    }
}

void GridMap::extrinsicCallback(const nav_msgs::msg::Odometry::ConstPtr& odom)
{
    Eigen::Quaterniond cam2body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                       odom->pose.pose.orientation.x,
                                                       odom->pose.pose.orientation.y,
                                                       odom->pose.pose.orientation.z);
    Eigen::Matrix3d cam2body_r_m = cam2body_q.toRotationMatrix();
    md_.cam2body_.block<3, 3>(0, 0) = cam2body_r_m;
    md_.cam2body_(0, 3) = odom->pose.pose.position.x;
    md_.cam2body_(1, 3) = odom->pose.pose.position.y;
    md_.cam2body_(2, 3) = odom->pose.pose.position.z;
    md_.cam2body_(3, 3) = 1.0;
}

void GridMap::depthOdomCallback(const sensor_msgs::msg::Image::ConstPtr& img,
                                const nav_msgs::msg::Odometry::ConstPtr& odom)
{
    if (!img || !odom)
        return;
    const auto& p = odom->pose.pose.position;
    const auto& q = odom->pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
        q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z < 1e-12)
        return;
    /* get pose */
    Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                   odom->pose.pose.orientation.x,
                                                   odom->pose.pose.orientation.y,
                                                   odom->pose.pose.orientation.z);
    Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
    Eigen::Matrix4d body2world;
    body2world.block<3, 3>(0, 0) = body_r_m;
    body2world(0, 3) = odom->pose.pose.position.x;
    body2world(1, 3) = odom->pose.pose.position.y;
    body2world(2, 3) = odom->pose.pose.position.z;
    body2world(3, 3) = 1.0;

    Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
    md_.camera_pos_(0) = cam_T(0, 3);
    md_.camera_pos_(1) = cam_T(1, 3);
    md_.camera_pos_(2) = cam_T(2, 3);
    md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);

    /* get depth image */
    cv_bridge::CvImagePtr cv_ptr;
    cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
    {
        (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
    }
    cv_ptr->image.copyTo(md_.depth_image_);

    md_.occ_need_update_ = true;
    md_.flag_use_depth_fusion = true;
    md_.has_odom_ = md_.camera_pos_.allFinite();
    if (md_.has_odom_ && md_.camera_r_m_.allFinite())
    {
        input_watchdog_.noteOdometry();
        input_watchdog_.noteObservation();
    }
}
