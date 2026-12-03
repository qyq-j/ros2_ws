// MB-01A: LIO incremental rolling occupancy + motion-aware explicit ray evidence.
// Simulation integration, validation required before flight. Never infer free space from a missing point.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_msgs/msg/obstacle_distance.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {
constexpr double PI = 3.14159265358979323846;
constexpr uint16_t UNKNOWN = std::numeric_limits<uint16_t>::max();
using Steady = std::chrono::steady_clock;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Vec = Eigen::Vector3d;
using Isometry = Eigen::Isometry3d;
using Quat = Eigen::Quaterniond;
int64_t ns(const builtin_interfaces::msg::Time &t) {
  return t.sec < 0 || t.nanosec >= 1000000000u ? -1 : int64_t(t.sec)*1000000000LL+t.nanosec;
}
double seconds_since(Steady::time_point t) {
  if (t == Steady::time_point{}) return std::numeric_limits<double>::infinity();
  return std::chrono::duration<double>(Steady::now()-t).count();
}
bool box_contains(const Vec &v, const Vec &half) {
  return (v.cwiseAbs().array() <= half.array()).all();
}
bool finite(const Vec &p) { return p.allFinite(); }
struct VoxelKey {
  int x{},y{},z{};
  bool operator==(const VoxelKey &o) const { return x==o.x && y==o.y && z==o.z; }
};
struct VoxelHash {
  std::size_t operator()(const VoxelKey &k) const {
    uint64_t a=uint32_t(k.x)*73856093u, b=uint32_t(k.y)*19349663u, c=uint32_t(k.z)*83492791u;
    return static_cast<std::size_t>(a^b^c);
  }
};
struct Voxel {
  int64_t last_hit_ns=0;
  uint32_t free_frame=0;
  uint8_t free_votes=0;
  // MB01A_CP_V7_REDPPOINT_BODY_MASK
  // Store the actual echo position: a voxel center can move a hit by 0.173 m.
  Vec last_hit_world=Vec::Zero();
};
struct Pose {
  int64_t stamp=0;
  Vec translation=Vec::Zero();
  Quat rotation=Quat::Identity();  // T_camera_init_lidar_imu
};
struct Ray {
  Vec origin=Vec::Zero();
  Vec endpoint=Vec::Zero();
};
struct RayFrame {
  int64_t stamp=0;
  std::vector<Ray> rays;
};
Isometry make_mount(const std::vector<double> &v) {
  if (v.size()!=6) throw std::invalid_argument("base_to_sensor requires six XYZ/RPY entries");
  for (double x:v) if (!std::isfinite(x)) throw std::invalid_argument("non-finite mounting");
  Isometry tf=Isometry::Identity(); tf.translation()=Vec(v[0],v[1],v[2]);
  tf.linear()=(Eigen::AngleAxisd(v[5],Vec::UnitZ())*
               Eigen::AngleAxisd(v[4],Vec::UnitY())*
               Eigen::AngleAxisd(v[3],Vec::UnitX())).toRotationMatrix();
  return tf;
}
Isometry world_sensor(const Pose &p) {
  Isometry t=Isometry::Identity();t.translation()=p.translation;t.linear()=p.rotation.toRotationMatrix();return t;
}
Eigen::Matrix3d world_to_level_frd(const Isometry &world_base) {
  const auto &r=world_base.linear();
  const double yaw=std::atan2(r(1,0),r(0,0));
  return Vec(1.,-1.,-1.).asDiagonal()*
         Eigen::AngleAxisd(-yaw,Vec::UnitZ()).toRotationMatrix();
}
int wrapped(int x,int m) { return (x%m+m)%m; }
} // namespace

class LocalObstacleMapper final : public rclcpp::Node {
public:
  LocalObstacleMapper():rclcpp::Node("local_obstacle_mapper") {
    const auto mount=declare_parameter<std::vector<double>>("base_to_sensor",{.08,0.,.08,0.,.122173048,0.});
    body_sensor_=make_mount(mount);
    px4_ns_=declare_parameter<std::string>("px4_namespace","uav_1");
    while(!px4_ns_.empty()&&px4_ns_[0]=='/')px4_ns_.erase(0,1);
    world_frame_=declare_parameter<std::string>("world_frame","camera_init");
    map_source_=declare_parameter<std::string>("map_source","incremental");
    if(map_source_!="incremental" && map_source_!="laser_map_roi")
      throw std::invalid_argument("map_source must be incremental or laser_map_roi");
    history_timeout_=declare_parameter<double>("history_map_timeout_s",8.0);
    cache_margin_=declare_parameter<double>("history_roi_margin_m",4.0);
    output_range_=declare_parameter<double>("output_range_m",3.0);
    strict_free_=declare_parameter<bool>("strict_free_encoding",true);
    // // MB01A_CP_V5_EVIDENCE_BACKED_OPEN_SPACE
    // Only a sector with multiple independently observed angular cells
    // reaching output_range_m can be marked free. Unknown stays 65535.
    free_sector_min_subbins_=declare_parameter<int>("free_sector_min_subbins",3);
    publish_outside_position_=declare_parameter<bool>("publish_outside_position_mode",true);
    if(free_sector_min_subbins_<3 || free_sector_min_subbins_>5)
      throw std::invalid_argument("free_sector_min_subbins must be 3..5");
    // Ray-only operation needs fresh measured rays; never infer free space from an empty /Laser_map.
    ray_only_fallback_=declare_parameter<bool>("ray_only_on_history_stale",true);
    px4_timestamp_mode_=declare_parameter<std::string>("px4_timestamp_mode","vehicle_status");
    if(px4_timestamp_mode_!="vehicle_status" && px4_timestamp_mode_!="system")
      throw std::invalid_argument("px4_timestamp_mode must be vehicle_status or system");
    max_history_roi_points_=declare_parameter<int>("max_history_roi_points",120000);
    if(history_timeout_<=2.0 || history_timeout_>30.0 ||
       cache_margin_<2.0 || cache_margin_>8.0 ||
       output_range_<1.0 || output_range_>8.0 ||
       max_history_roi_points_<1000 || max_history_roi_points_>500000)
      throw std::invalid_argument("invalid history ROI parameters");
    lidar_body_frame_=declare_parameter<std::string>("lidar_body_frame","body");
    ray_frame_=declare_parameter<std::string>("ray_frame","mid360s");
    roi_=declare_parameter<double>("roi_radius_m",8.0);
    ray_processing_range_=declare_parameter<double>("ray_processing_range_m",8.0);
    voxel_size_=declare_parameter<double>("voxel_size_m",0.2);
    roi_z_half_=declare_parameter<double>("roi_z_half_m",2.0);
    height_up_=declare_parameter<double>("height_above_m",0.6);
    height_down_=declare_parameter<double>("height_below_m",0.45);
    inflation_=declare_parameter<double>("inflation_radius_m",0.4);
    free_min_=declare_parameter<double>("min_proven_free_m",1.5);
    motion_margin_=declare_parameter<double>("ray_motion_margin_m",0.15);
    max_origin_shift_=declare_parameter<double>("max_ray_origin_shift_m",0.25);
    ray_window_=declare_parameter<double>("ray_history_s",0.45);
    obstacle_ttl_=declare_parameter<double>("obstacle_occupancy_ttl_s",4.0);
    sensor_timeout_=declare_parameter<double>("sensor_timeout_s",0.35);
    lidar_cloud_timeout_=declare_parameter<double>("registered_cloud_timeout_s",0.6);
    pose_match_=declare_parameter<double>("pose_match_tolerance_s",0.16);
    max_rays_=declare_parameter<int>("max_rays_per_frame",6000);
    self_half_=declare_parameter<std::vector<double>>("self_filter_half_size_m",{.36,.36,.20});
    enabled_=declare_parameter<bool>("publish_to_px4",false);
    if(ray_processing_range_<2.0 || ray_processing_range_>roi_ ||
       roi_<2 || roi_>15 || roi_z_half_<.5 || roi_z_half_>5.0 || voxel_size_<.08 || voxel_size_>.5 ||
       height_up_<=0 || height_down_<=0 || inflation_<.2 || inflation_>1.0 ||
       free_min_<.5 || free_min_>roi_ || ray_window_<=0 || ray_window_>1.0 ||
       obstacle_ttl_<.5 || sensor_timeout_<.15 || sensor_timeout_>1.0 ||
       pose_match_<=0 || pose_match_>.3 || max_rays_<500 || max_rays_>30000 ||
       self_half_.size()!=3) throw std::invalid_argument("invalid local map parameters");
    for(double v:self_half_)if(!std::isfinite(v)||v<0)throw std::invalid_argument("invalid self_filter_half_size_m");
    self_size_=Vec(self_half_[0],self_half_[1],self_half_[2]);
    max_ray_length_=declare_parameter<double>("max_ray_length_m",100.0);
    if(max_ray_length_<roi_||max_ray_length_>150)throw std::invalid_argument("invalid max_ray_length_m");
    if(output_range_>roi_)throw std::invalid_argument("output_range_m must be <= roi_radius_m");

    // /Odometry is camera_init -> LIO 'body' (the LiDAR IMU frame). It is NOT PX4 /odom.
    const auto odom_topic=declare_parameter<std::string>("lio_odom_topic","/Odometry");
    const auto cloud_topic=declare_parameter<std::string>("registered_cloud_topic","/cloud_registered");
    const auto rays_topic=declare_parameter<std::string>("ray_cloud_topic","/mid360s/obstacle_ray_cloud");
    auto sensor=rclcpp::SensorDataQoS().keep_last(5);
    odom_sub_=create_subscription<Odom>(odom_topic,sensor,[this](Odom::ConstSharedPtr m){onOdom(*m);});
    if(map_source_=="incremental") {
      cloud_sub_=create_subscription<Cloud>(cloud_topic,sensor,[this](Cloud::ConstSharedPtr m){
        pending_cloud_=std::move(m);processPendingCloud();
      });
    } else {
      const auto map_topic=declare_parameter<std::string>("history_map_topic","/Laser_map");
      history_sub_=create_subscription<Cloud>(map_topic,rclcpp::QoS(1).reliable(),
        [this](Cloud::ConstSharedPtr m){onHistory(*m);});
    }
    rays_sub_=create_subscription<Cloud>(rays_topic,sensor,[this](Cloud::ConstSharedPtr m){
      if(m->header.frame_id!=ray_frame_ || ns(m->header.stamp)<=0)return;
      pending_=std::move(m);processPending();
    });
    tracking_sub_=create_subscription<std_msgs::msg::String>("/fastlio/tracking_status",
      rclcpp::QoS(1).reliable().transient_local(),[this](std_msgs::msg::String::ConstSharedPtr m){
        tracking_state_=m->data;
        bool good=m->data.rfind("TRACKING_OK",0)==0;
        if(!good && tracking_ok_)clearMap("LIO_TRACKING_LOST");
        tracking_ok_=good;tracking_receipt_=Steady::now();
      });
    vehicle_sub_=create_subscription<px4_msgs::msg::VehicleStatus>(
      "/"+px4_ns_+"/fmu/out/vehicle_status_v1",sensor,
      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr m){
        position_mode_=m->nav_state==px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
        vehicle_stamp_us_=m->timestamp;
        vehicle_receipt_=Steady::now();
      });
    candidate_pub_=create_publisher<px4_msgs::msg::ObstacleDistance>("~/candidate",sensor);
    status_pub_=create_publisher<std_msgs::msg::String>("~/status",rclcpp::QoS(1).reliable().transient_local());
    // RViz defaults to RELIABLE for PointCloud2, unlike SensorDataQoS.
    occupied_pub_=create_publisher<Cloud>("~/occupied_cloud",rclcpp::QoS(1).reliable());
    if(enabled_) px4_pub_=create_publisher<px4_msgs::msg::ObstacleDistance>(
      "/"+px4_ns_+"/fmu/in/obstacle_distance",rclcpp::QoS(1).best_effort());
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this]{publish();});
    status_timer_=create_wall_timer(std::chrono::milliseconds(250),[this]{publishStatus();});
    viz_timer_=create_wall_timer(std::chrono::milliseconds(500),[this]{publishOccupied();});
    RCLCPP_WARN(get_logger(),"MB-01A mapper: %s; ROI %.1fm, voxel %.2fm; old manual_collision_assist must be STOPPED before live mode",
      enabled_?"LIVE PX4 output":"DRY-RUN candidate only",roi_,voxel_size_);
  }
private:
  VoxelKey key(const Vec &p)const {
    return {int(std::floor(p.x()/voxel_size_)),int(std::floor(p.y()/voxel_size_)),int(std::floor(p.z()/voxel_size_))};
  }
  Vec center(const VoxelKey &k)const {
    return voxel_size_*Vec(k.x+.5,k.y+.5,k.z+.5);
  }
  // FAST-LIO only publishes tracking_status when the state CHANGES.
  // It is a latched state, not a 1 Hz heartbeat. Odometry/cloud/ray
  // freshness is checked separately in ready().
  bool trackingFresh()const {return tracking_ok_;}
  bool poseFresh()const {return !poses_.empty()&&seconds_since(odom_receipt_)<sensor_timeout_;}
  void clearMap(const char *why){
    voxels_.clear();ray_frames_.clear();pending_.reset();pending_cloud_.reset();reason_=why;
    history_points_.clear();history_receipt_={};history_overflow_=false;
    last_ray_ns_=0;last_cloud_ns_=0;
  }
  bool findPose(int64_t stamp,Pose &out)const {
    if(poses_.empty()||stamp<=0)return false;
    if(stamp<=poses_.front().stamp){
      if(double(poses_.front().stamp-stamp)*1e-9>pose_match_)return false;
      out=poses_.front();return true;
    }
    if(stamp>=poses_.back().stamp){
      if(double(stamp-poses_.back().stamp)*1e-9>pose_match_)return false;
      out=poses_.back();return true;
    }
    for(size_t i=1;i<poses_.size();++i){
      const auto &a=poses_[i-1],&b=poses_[i];
      if(stamp<b.stamp){
        if((stamp-a.stamp)*1e-9>pose_match_||(b.stamp-stamp)*1e-9>pose_match_)return false;
        const double f=double(stamp-a.stamp)/double(b.stamp-a.stamp);
        out.stamp=stamp;
        out.translation=a.translation+f*(b.translation-a.translation);
        out.rotation=a.rotation.slerp(f,b.rotation).normalized();
        return true;
      }
    }
    return false;
  }
  void onOdom(const Odom &m){
    if(m.header.frame_id!=world_frame_ || m.child_frame_id!=lidar_body_frame_)return;
    const int64_t t=ns(m.header.stamp);
    const auto &v=m.pose.pose.orientation;
    Quat q(v.w,v.x,v.y,v.z);
    Vec p(m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z);
    if(t<=0||!finite(p)||!q.coeffs().allFinite()||q.norm()<.5||q.norm()>1.5)return;
    q.normalize();
    if(!poses_.empty()){
      const auto &prev=poses_.back();
      if(t<=prev.stamp){if(t<prev.stamp){poses_.clear();clearMap("ODOM_TIME_REGRESSION");}else return;}
      else {
        double dt=(t-prev.stamp)*1e-9;
        if((p-prev.translation).norm()>std::max(.8,4*dt+.2)||
           prev.rotation.angularDistance(q)>std::max(.7,2*dt+.1)){
          poses_.clear();clearMap("LIO_POSE_JUMP");
        }
      }
    }
    poses_.push_back({t,p,q});
    while(poses_.size()>60 || (poses_.size()>1&&t-poses_.front().stamp>2000000000LL))poses_.pop_front();
    odom_receipt_=Steady::now();
    processPending();
    processPendingCloud();
  }
  bool fieldsValid(const Cloud &m,bool rays=false)const {
    if(m.is_bigendian||!m.width||!m.height||m.point_step<12||
      uint64_t(m.row_step)<uint64_t(m.width)*m.point_step||
      uint64_t(m.row_step)*m.height>m.data.size())return false;
    for(const std::string &name:{"x","y","z"}){
      auto it=std::find_if(m.fields.begin(),m.fields.end(),[&](const auto &f){return f.name==name;});
      if(it==m.fields.end()||it->datatype!=sensor_msgs::msg::PointField::FLOAT32||it->count!=1 ||
         uint64_t(it->offset)+sizeof(float)>m.point_step)return false;
    }
    if(rays){
      auto it=std::find_if(m.fields.begin(),m.fields.end(),[&](const auto &f){return f.name=="ray_return";});
      if(it==m.fields.end()||it->datatype!=sensor_msgs::msg::PointField::UINT8||it->count!=1 ||
         uint64_t(it->offset)+1>m.point_step)return false;
    }
    return true;
  }
  void markHit(const Vec &world,int64_t stamp){
    auto &v=voxels_[key(world)];v.last_hit_ns=stamp;v.free_votes=0;
    v.last_hit_world=world;
  }
  void processPendingCloud(){
    if(!pending_cloud_||!trackingFresh())return;
    const auto cloud_processing_started=Steady::now();
    const auto m_ptr=pending_cloud_;
    const auto &m=*m_ptr;
    if(m.header.frame_id!=world_frame_||!fieldsValid(m)){pending_cloud_.reset();return;}
    int64_t t=ns(m.header.stamp);Pose pose;
    if(t<=0){pending_cloud_.reset();return;}
    if(t<last_cloud_ns_){clearMap("REGISTERED_CLOUD_TIME_REGRESSION");return;}
    if(t==last_cloud_ns_){pending_cloud_.reset();return;}
    if(!findPose(t,pose))return;
    pending_cloud_.reset();
    const auto world_base=world_sensor(pose)*body_sensor_.inverse();
    const Vec base_pos=world_base.translation();
    sensor_msgs::PointCloud2ConstIterator<float> x(m,"x"),y(m,"y"),z(m,"z");
    size_t accepted=0;
    for(size_t i=0,n=size_t(m.width)*m.height;i<n;++i,++x,++y,++z){
      Vec p(*x,*y,*z);
      if(!finite(p)|| (p-base_pos).head<2>().norm()>roi_ ||
         std::abs(p.z()-base_pos.z())>roi_z_half_)continue;
      const Vec body=world_base.inverse()*p;
      if(box_contains(body,self_size_))continue;
      markHit(p,t);++accepted;
    }
    last_cloud_ns_=t;cloud_receipt_=Steady::now();accepted_cloud_points_=accepted;
    prune(t,base_pos);
    cloud_processing_ms_=std::chrono::duration<double,std::milli>(
      Steady::now()-cloud_processing_started).count();
  }
  // No second historical occupancy grid. Retain only Fast-LIO map points in
  // a world-frame ROI cache; direct ray hits remain in a short-lived voxel cache.
  // A new full /Laser_map message replaces the cached ROI (not incremental append).
  void onHistory(const Cloud &m){
    if(map_source_!="laser_map_roi" || poses_.empty() || !trackingFresh())return;
    if(m.header.frame_id!=world_frame_ || ns(m.header.stamp)<=0 || !fieldsValid(m)){
      reason_="INVALID_HISTORY_MAP";return;
    }
    const auto started=Steady::now();
    const auto base=world_sensor(poses_.back())*body_sensor_.inverse();
    const Vec c=base.translation();
    const double bound=roi_+cache_margin_;
    std::vector<Vec> candidate;
    candidate.reserve(std::min<size_t>(size_t(m.width)*m.height,30000));
    sensor_msgs::PointCloud2ConstIterator<float> x(m,"x"),y(m,"y"),z(m,"z");
    bool overflow=false;
    for(size_t i=0,n=size_t(m.width)*m.height;i<n;++i,++x,++y,++z){
      const Vec p(*x,*y,*z);
      if(!finite(p))continue;
      const Vec delta=p-c;
      if(delta.head<2>().squaredNorm()>bound*bound ||
         std::abs(delta.z())>roi_z_half_+cache_margin_)continue;
      if(candidate.size()>=size_t(max_history_roi_points_)){overflow=true;break;}
      candidate.push_back(p);
    }
    history_points_.swap(candidate);
    history_cache_origin_=c;
    history_overflow_=overflow;
    history_receipt_=Steady::now();
    history_scan_stamp_=ns(m.header.stamp);
    history_processing_ms_=std::chrono::duration<double,std::milli>(Steady::now()-started).count();
    if(overflow){history_points_.clear();reason_="HISTORY_ROI_POINT_LIMIT_EXCEEDED";}
  }

  bool historyFresh()const {
    if(map_source_!="laser_map_roi")return true;
    if(history_overflow_ || seconds_since(history_receipt_)>history_timeout_ || poses_.empty())return false;
    const auto base=world_sensor(poses_.back())*body_sensor_.inverse();
    return (base.translation()-history_cache_origin_).head<2>().norm()<cache_margin_;
  }

  void onRayFree(const Ray &r,int64_t time,uint32_t frame_no,bool hit){
    const Vec diff=r.endpoint-r.origin;
    const double length=diff.norm();
    if(length<.4)return;
    // The hit voxel itself, and a margin before it, are NEVER cleared.
    const double travel=std::max(0.,length-(hit?.4:0.));
    const Vec dir=diff/length;
    const int steps=int(std::ceil(travel/voxel_size_));
    VoxelKey prev{std::numeric_limits<int>::max(),0,0};
    for(int j=1;j<=steps;++j){
      double d=std::min(travel,j*voxel_size_);
      const auto k=key(r.origin+d*dir);
      if(k==prev)continue;
      prev=k;
      auto it=voxels_.find(k);
      if(it==voxels_.end())continue;
      auto &v=it->second;
      if(v.free_frame!=frame_no){
        v.free_frame=frame_no;
        if(v.free_votes<255)++v.free_votes;
      }
      // Three INDEPENDENT frames of free evidence; don't erase a fresh hit.
      // A single non-repeat scan can graze a static wall. Keep a recent
      // hit until at least five DISTINCT frames report free space.
      if(v.free_votes>=5 && time-v.last_hit_ns>600000000LL)voxels_.erase(it);
    }
  }
  void processPending(){
    if(!pending_||!trackingFresh())return;
    const auto ray_processing_started=Steady::now();
    const auto m=pending_;
    const int64_t t=ns(m->header.stamp);
    Pose pose;
    if(!findPose(t,pose))return; // Wait for bracketing /Odometry callback.
    pending_.reset();
    if(!fieldsValid(*m,true)){reason_="INVALID_RAY_CLOUD_FIELDS";return;}
    if(last_ray_ns_ && t<=last_ray_ns_){if(t<last_ray_ns_)clearMap("RAY_TIME_REGRESSION");return;}
    const auto sensor=world_sensor(pose);
    const Vec sensor_origin=sensor.translation();
    const size_t n=size_t(m->width)*m->height;
    last_ray_hit_count_=0;last_ray_nohit_count_=0;
    const size_t stride=std::max<size_t>(1,(n+size_t(max_rays_)-1)/size_t(max_rays_));
    sensor_msgs::PointCloud2ConstIterator<float> x(*m,"x"),y(*m,"y"),z(*m,"z");
    sensor_msgs::PointCloud2ConstIterator<uint8_t> kind(*m,"ray_return");
    RayFrame frame;frame.stamp=t;frame.rays.reserve(std::min(n,size_t(max_rays_)));
    ++ray_frame_seq_;if(ray_frame_seq_==0)ray_frame_seq_=1;
    for(size_t i=0;i<n;++i,++x,++y,++z,++kind){
      if(i%stride)continue;
      Vec point(*x,*y,*z);
      const unsigned char k=*kind;
      if(!finite(point)||(k!=1&&k!=2))continue;
      if(k==1)++last_ray_hit_count_;else ++last_ray_nohit_count_;
      const double full_len=point.norm();
      if(full_len<.2||full_len>max_ray_length_+.5)continue;
      // Both a hit and its free-ray suffix must be dropped for an own-body hit.
      if(k==1 && box_contains(body_sensor_*point,self_size_))continue;
      const double use_len=std::min(full_len,ray_processing_range_);
      const Vec end=sensor* (point*(use_len/full_len));
      const bool within_roi_hit=k==1 && full_len<=ray_processing_range_;
      const Ray r{sensor_origin,end};
      onRayFree(r,t,ray_frame_seq_,within_roi_hit);
      if(within_roi_hit)markHit(end,t);
      frame.rays.push_back(r);
    }
    if(frame.rays.empty()){reason_="NO_VALID_RAYS";return;}
    sampled_rays_=frame.rays.size();
    ray_frames_.push_back(std::move(frame));
    last_ray_ns_=t;ray_receipt_=Steady::now();
    const auto base=world_sensor(pose)*body_sensor_.inverse();
    prune(t,base.translation());
    reason_="RAYS_ACCUMULATED";
    ray_processing_ms_=std::chrono::duration<double,std::milli>(
      Steady::now()-ray_processing_started).count();
  }
  void prune(int64_t now_ns,const Vec &base){
    while(!ray_frames_.empty() && (now_ns-ray_frames_.front().stamp)*1e-9>ray_window_)
      ray_frames_.pop_front();
    for(auto it=voxels_.begin();it!=voxels_.end();){
      const Vec delta=center(it->first)-base;
      if((now_ns-it->second.last_hit_ns)*1e-9>obstacle_ttl_ ||
         delta.head<2>().norm()>roi_+voxel_size_ ||
         std::abs(delta.z())>roi_z_half_+voxel_size_)it=voxels_.erase(it);
      else ++it;
    }
  }
  bool ready()const {
    return trackingFresh() && poseFresh() && seconds_since(ray_receipt_)<sensor_timeout_ &&
           (map_source_=="laser_map_roi" ? (historyFresh() || ray_only_fallback_) :
             seconds_since(cloud_receipt_)<lidar_cloud_timeout_) &&
           seconds_since(vehicle_receipt_)<1.0 &&
           (px4_timestamp_mode_!="vehicle_status" || vehicle_stamp_us_>0) &&
           (position_mode_ || publish_outside_position_) && !poses_.empty();
  }
  void publish(){
    if(!ready()){reason_=!trackingFresh()?"TRACKING_NOT_OK":!poseFresh()?"ODOM_STALE":
      seconds_since(ray_receipt_)>=sensor_timeout_?"RAYS_STALE":
      (map_source_=="laser_map_roi"?!historyFresh():
       seconds_since(cloud_receipt_)>=lidar_cloud_timeout_)?
       (map_source_=="laser_map_roi"?"HISTORY_MAP_STALE_OR_OUT_OF_ROI":"REGISTERED_CLOUD_STALE"):
       (px4_timestamp_mode_=="vehicle_status"&&vehicle_stamp_us_==0)?"PX4_TIMESTAMP_MISSING":
       "NOT_POSITION_MODE";return;}
    // Never replay stale ray scans as new observations. All time gates above are receipt based.
    const auto publish_processing_started=Steady::now();
    const auto base=world_sensor(poses_.back())*body_sensor_.inverse();
    const auto world_frd=world_to_level_frd(base);
    const Vec basepos=base.translation();
    const Vec current_sensor=poses_.back().translation;
    prune(poses_.back().stamp,basepos);
    std::array<uint16_t,72> obstacle{},dist{};obstacle.fill(UNKNOWN);dist.fill(UNKNOWN);
    const double radius=inflation_+0.5*std::sqrt(3.0)*voxel_size_;
    size_t obstacle_voxels=0;
    size_t v7_masked_history=0, v7_masked_live=0;
    auto applyWorldHit=[&](const Vec &p_world,bool historical){
      // A point strictly inside the measured aircraft body is a self echo or
      // inconsistent map geometry. Do not mask near-body points outside hull.
      // Use CURRENT time pose so historical maps cannot reinsert own-body hits.
      if(box_contains(base.inverse()*p_world,self_size_)){
        if(historical)++v7_masked_history;else ++v7_masked_live;
        return;
      }
      const Vec p=world_frd*(p_world-basepos);
      if(p.z() < -height_up_ || p.z() > height_down_)return;
      const double d=p.head<2>().norm();
      if(!std::isfinite(d)||d<.15||d>roi_)return;
      ++obstacle_voxels;
      if(d>output_range_)return;
      const double angle=std::atan2(p.y(),p.x());
      const double width=d<=radius?PI:(std::asin(std::min(1.0,radius/d))+2*PI/72);
      const uint16_t cm=uint16_t(std::floor(std::max(.2,d-voxel_size_/2)*100));
      const double step=2*PI/72;
      const int start=int(std::llround(angle/step));
      const int span=std::min(36,int(std::ceil(width/step))+1);
      for(int j=-span;j<=span;++j){
        const int i=wrapped(start+j,72);
        if(std::abs(std::remainder((i*step)-angle,2*PI))<=width)
          obstacle[i]=std::min(obstacle[i],cm);
      }
    };
    for(const auto &entry:voxels_)applyWorldHit(entry.second.last_hit_world,false);
    // A missing historical map is not a reason to stop if the current
    // sensor provides valid rays. Do not use expired map geometry.
    if(map_source_=="laser_map_roi" && historyFresh()){
      for(const auto &p:history_points_)applyWorldHit(p,true);
    }
    // Recent world-fixed rays are reprojected into CURRENT body frame. Only
    // origins within 25 cm of the current LiDAR origin can certify clearance.
    std::array<uint16_t,360> free_cell{};free_cell.fill(0);
    for(const auto &frame:ray_frames_){
      if(frame.stamp>poses_.back().stamp+50000000LL ||
         (poses_.back().stamp-frame.stamp)*1e-9>ray_window_)continue;
      for(const auto &r:frame.rays){
        const double origin_shift=(r.origin-current_sensor).norm();
        if(origin_shift>max_origin_shift_)continue;
        const Vec origin=world_frd*(r.origin-basepos);
        const Vec diff=world_frd*(r.endpoint-r.origin);
        const double length=diff.norm();
        if(length<.2||origin.z()<-height_up_||origin.z()>height_down_)continue;
        const Vec dir=diff/length;
        double extent=length;
        if(dir.z()>1e-9)extent=std::min(extent,(height_down_-origin.z())/dir.z());
        if(dir.z()<-1e-9)extent=std::min(extent,(-height_up_-origin.z())/dir.z());
        const double clearance=extent*dir.head<2>().norm()-origin.head<2>().norm()-motion_margin_-origin_shift;
        if(!std::isfinite(clearance)||clearance<free_min_)continue;
        const double a=std::atan2(dir.y(),dir.x())*180./PI;
        const uint16_t cm=uint16_t(std::floor(std::min(clearance,roi_)*100));
        for(int c=int(std::floor(a));c<=int(std::ceil(a));++c){
          if(std::abs(a-c)>.55)continue;
          auto &v=free_cell[wrapped(c,360)];v=std::max(v,cm);
        }
      }
    }
    known_=0;occupied_sectors_=0;free_sectors_=0;partial_free_sectors_=0;
    const uint16_t output_range_cm=uint16_t(std::ceil(output_range_*100));
    for(int i=0;i<72;++i){
      // Mid360S nonrepetitive scan: count measured 1-degree subcells.
      // Do not infer clearance from an empty /Laser_map: only reprojected
      // ray_return=1/2 evidence contributes to free_cell[].
      int full_range_subbins=0;
      bool left_edge=false,right_edge=false;
      uint16_t legacy_safe=UNKNOWN;
      bool all_five=true;
      for(int offset=-2;offset<=2;++offset){
        const auto v=free_cell[wrapped(i*5+offset,360)];
        if(v>=output_range_cm){
          ++full_range_subbins;
          if(offset==-2)left_edge=true;
          if(offset==2)right_edge=true;
        }
        if(v==0){all_five=false;}
        else legacy_safe=std::min(legacy_safe,v);
      }
      if(full_range_subbins>0)++partial_free_sectors_;
      if(obstacle[i]!=UNKNOWN){
        // Any current or mapped obstacle inside the output range overrides free.
        dist[i]=obstacle[i];++occupied_sectors_;
      }else if(map_source_=="laser_map_roi" && strict_free_){
        if(full_range_subbins>=free_sector_min_subbins_ && left_edge && right_edge){
          // PX4: max_distance+1 is measured no obstacle within range;
          // 65535 (UNKNOWN) remains for unmeasured directions.
          dist[i]=output_range_cm+1;++free_sectors_;
        }
      }else if(all_five && legacy_safe!=UNKNOWN &&
               legacy_safe>=uint16_t(std::floor(free_min_*100))){
        dist[i]=legacy_safe;++free_sectors_;
      }
      if(dist[i]!=UNKNOWN)++known_;
    }
    px4_msgs::msg::ObstacleDistance out;
    // // MB01A_CP_V4_PX4_TIME_DOMAIN
    // PX4 CP compares the published timestamp to its own hrt clock.
    // VehicleStatus.timestamp comes from the SAME PX4 uORB clock domain.
    // Estimate PX4 time at publish using steady elapsed since reception,
    // then backdate by the REAL age of the ray evidence (not a new scan).
    const int64_t ray_age_us=std::max<int64_t>(0,
      int64_t(seconds_since(ray_receipt_)*1e6));
    if(px4_timestamp_mode_=="vehicle_status"){
      const int64_t status_age_us=std::max<int64_t>(0,
        int64_t(seconds_since(vehicle_receipt_)*1e6));
      const uint64_t px4_now=vehicle_stamp_us_+uint64_t(status_age_us);
      out.timestamp=px4_now>uint64_t(ray_age_us)?
        px4_now-uint64_t(ray_age_us):uint64_t(1);
    }else{
      const int64_t sim_elapsed=std::max<int64_t>(0,now().nanoseconds()-last_ray_ns_);
      out.timestamp=uint64_t(std::max<int64_t>(1,
        int64_t(system_clock_.now().nanoseconds()/1000)-sim_elapsed/1000));
    }
    out.increment=5.f;out.angle_offset=0.f;
    out.frame=out.MAV_FRAME_BODY_FRD;out.sensor_type=out.MAV_DISTANCE_SENSOR_LASER;
    out.min_distance=20;out.max_distance=uint16_t(std::ceil(
      (map_source_=="laser_map_roi"?output_range_:roi_)*100));
    out.distances=dist;
    // Diagnostics: a jump between known/unknown sectors can explain
    // stop-go behavior when PX4 CP_GO_NO_DATA=0. No safety relaxation.
    switched_unknown_sectors_=0;large_distance_step_sectors_=0;
    if(previous_output_valid_)for(size_t i=0;i<72;++i){
      const bool old_known=previous_output_[i]!=UNKNOWN;
      const bool new_known=dist[i]!=UNKNOWN;
      if(old_known!=new_known)++switched_unknown_sectors_;
      if(old_known&&new_known&&
         std::abs(int(previous_output_[i])-int(dist[i]))>50)
        ++large_distance_step_sectors_;
    }
    v7_projection_masked_history_=v7_masked_history;
    v7_projection_masked_live_=v7_masked_live;
    previous_output_=dist;previous_output_valid_=true;
    candidate_pub_->publish(out);
    if(enabled_){
      // One writer only. If another node is publishing to PX4, refuse live output.
      if(count_publishers("/"+px4_ns_+"/fmu/in/obstacle_distance")>1){
        reason_="PX4_OBSTACLE_PUBLISHER_CONFLICT";return;
      }
      px4_pub_->publish(out);
    }
    ++published_;last_near_obstacle_voxels_=obstacle_voxels;
    reason_=known_==0 ? (enabled_?"LIVE_PUBLISHED_ALL_UNKNOWN":"DRY_RUN_ALL_UNKNOWN")
                         : (enabled_?"LIVE_PUBLISHED":"DRY_RUN_CANDIDATE_PUBLISHED");
    if(map_source_=="laser_map_roi" && !historyFresh())
      reason_ += "_RAY_ONLY";
    output_processing_ms_=std::chrono::duration<double,std::milli>(
      Steady::now()-publish_processing_started).count();
  }
  void publishOccupied(){
    if(!occupied_pub_->get_subscription_count()||poses_.empty())return;
    Cloud out;out.header.frame_id=world_frame_;out.header.stamp=now();
    // Visualize the same local ROI used by the projection, not the full map.
    const auto base=world_sensor(poses_.back())*body_sensor_.inverse();
    const auto inverse_base=base.inverse();
    const Vec c=base.translation();
    std::vector<Vec> pts;
    pts.reserve(voxels_.size()+(map_source_=="laser_map_roi"?history_points_.size():0));
    size_t masked_history=0,masked_live=0;
    size_t kept_history=0,kept_live=0;
    const auto add=[&](const Vec &p,bool historical){
      const auto d=p-c;
      if(d.head<2>().squaredNorm()>roi_*roi_ || std::abs(d.z())>roi_z_half_)return;
      if(box_contains(inverse_base*p,self_size_)){
        if(historical)++masked_history;else ++masked_live;
        return;
      }
      pts.push_back(p);
      if(historical)++kept_history;else ++kept_live;
    };
    // Visualize exactly the same hit geometry as Collision Prevention.
    for(const auto &entry:voxels_)add(entry.second.last_hit_world,false);
    if(map_source_=="laser_map_roi" && historyFresh())
      for(const auto &p:history_points_)add(p,true);
    v7_visual_masked_history_=masked_history;
    v7_visual_masked_live_=masked_live;
    v7_visual_kept_history_=kept_history;
    v7_visual_kept_live_=kept_live;
    sensor_msgs::PointCloud2Modifier modifier(out);
    modifier.setPointCloud2FieldsByString(1,"xyz");modifier.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> x(out,"x"),y(out,"y"),z(out,"z");
    for(const auto &p:pts){*x=float(p.x());*y=float(p.y());*z=float(p.z());++x;++y;++z;}
    occupied_pub_->publish(out);
  }
  void publishStatus(){
    nlohmann::json j={
      {"mode",enabled_?"LIVE_PX4":"DRY_RUN"},
      {"map_source",map_source_},
      {"history_roi_points",history_points_.size()},
      {"history_map_age_s",std::isfinite(seconds_since(history_receipt_))?nlohmann::json(seconds_since(history_receipt_)):nlohmann::json(nullptr)},
      {"history_processing_ms",history_processing_ms_},
      {"history_map_overflow",history_overflow_},
      {"output_range_m",output_range_},
      {"strict_free_encoding",strict_free_},
      {"ray_only_on_history_stale",ray_only_fallback_},
      {"ray_only_active",map_source_=="laser_map_roi"&&!historyFresh()&&ray_only_fallback_},
      {"px4_timestamp_mode",px4_timestamp_mode_},
      {"px4_vehicle_status_timestamp_us",vehicle_stamp_us_},
      {"ray_hit_count_last_frame",last_ray_hit_count_},
      {"ray_nohit_count_last_frame",last_ray_nohit_count_},
      {"free_sector_min_subbins",free_sector_min_subbins_},
      {"publish_outside_position_mode",publish_outside_position_},
      {"partial_free_coverage_sectors",partial_free_sectors_},
      {"empty_laser_map_roi",map_source_=="laser_map_roi"&&history_points_.empty()},
      {"reason",reason_},
      {"ready",ready()},
      {"tracking_ok",trackingFresh()},
      {"tracking_status_raw",tracking_state_},
      {"tracking_status_age_s",std::isfinite(seconds_since(tracking_receipt_))?
         nlohmann::json(seconds_since(tracking_receipt_)):nlohmann::json(nullptr)},
      {"position_mode",position_mode_},
      {"registered_cloud_age_s",std::isfinite(seconds_since(cloud_receipt_))?nlohmann::json(seconds_since(cloud_receipt_)):nlohmann::json(nullptr)},
      {"ray_cloud_age_s",std::isfinite(seconds_since(ray_receipt_))?nlohmann::json(seconds_since(ray_receipt_)):nlohmann::json(nullptr)},
      {"odom_age_s",std::isfinite(seconds_since(odom_receipt_))?nlohmann::json(seconds_since(odom_receipt_)):nlohmann::json(nullptr)},
      {"occupied_voxels",voxels_.size()},
      {"v7_projection_masked_history_self",v7_projection_masked_history_},
      {"v7_projection_masked_live_self",v7_projection_masked_live_},
      {"v7_visual_masked_history_self",v7_visual_masked_history_},
      {"v7_visual_masked_live_self",v7_visual_masked_live_},
      {"v7_visual_kept_history",v7_visual_kept_history_},
      {"v7_visual_kept_live",v7_visual_kept_live_},
      {"collision_slab_voxels",last_near_obstacle_voxels_},
      {"ray_history_frames",ray_frames_.size()},
      {"sampled_rays_last_frame",sampled_rays_},
      {"registered_points_last_frame",accepted_cloud_points_},
      {"known_sectors",known_},
      {"occupied_sectors",occupied_sectors_},
      {"certified_free_sectors",free_sectors_},
      {"unknown_sectors",72-known_},
      {"published_scans",published_},
      {"ray_processing_range_m",ray_processing_range_},
      {"ray_processing_ms",ray_processing_ms_},
      {"cloud_processing_ms",cloud_processing_ms_},
      {"output_processing_ms",output_processing_ms_},
      {"switched_unknown_sectors",switched_unknown_sectors_},
      {"large_distance_step_sectors",large_distance_step_sectors_}
    };
    std_msgs::msg::String m;m.data=j.dump();status_pub_->publish(m);
  }
  Isometry body_sensor_=Isometry::Identity();
  Vec self_size_=Vec(.36,.36,.20);
  std::vector<double> self_half_;
  std::string px4_ns_,world_frame_,lidar_body_frame_,ray_frame_,reason_="WAIT_INPUT";
  std::string map_source_="incremental";
  double history_timeout_=8.0,cache_margin_=4.0,output_range_=3.0,history_processing_ms_=0.0;
  int max_history_roi_points_=120000;
  bool strict_free_=true,history_overflow_=false,ray_only_fallback_=true;
  bool publish_outside_position_=true;
  int free_sector_min_subbins_=3;
  size_t partial_free_sectors_=0;
  std::string px4_timestamp_mode_="vehicle_status";
  uint64_t vehicle_stamp_us_=0;
  size_t last_ray_hit_count_=0,last_ray_nohit_count_=0;
  int64_t history_scan_stamp_=0;
  Vec history_cache_origin_=Vec::Zero();
  std::vector<Vec> history_points_;
  std::string tracking_state_="WAIT_TRACKING_STATUS";
  double roi_,voxel_size_,roi_z_half_,height_up_,height_down_,inflation_,free_min_,motion_margin_;
  double ray_processing_range_=8.0;
  double ray_processing_ms_=0,cloud_processing_ms_=0,output_processing_ms_=0;
  double max_origin_shift_,ray_window_,obstacle_ttl_,sensor_timeout_,lidar_cloud_timeout_,pose_match_,max_ray_length_;
  int max_rays_;
  bool enabled_=false,tracking_ok_=false,position_mode_=false;
  std::deque<Pose> poses_;
  std::deque<RayFrame> ray_frames_;
  std::unordered_map<VoxelKey,Voxel,VoxelHash> voxels_;
  Cloud::ConstSharedPtr pending_,pending_cloud_;
  uint32_t ray_frame_seq_=0;
  int64_t last_ray_ns_=0,last_cloud_ns_=0;
  size_t sampled_rays_=0,accepted_cloud_points_=0,last_near_obstacle_voxels_=0;
  size_t v7_projection_masked_history_=0,v7_projection_masked_live_=0;
  size_t v7_visual_masked_history_=0,v7_visual_masked_live_=0;
  size_t v7_visual_kept_history_=0,v7_visual_kept_live_=0;
  size_t known_=0,occupied_sectors_=0,free_sectors_=0,published_=0;
  size_t switched_unknown_sectors_=0,large_distance_step_sectors_=0;
  std::array<uint16_t,72> previous_output_{};
  bool previous_output_valid_=false;
  Steady::time_point odom_receipt_{},cloud_receipt_{},ray_receipt_{},tracking_receipt_{},vehicle_receipt_{},history_receipt_{};
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_,rays_sub_,history_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
  rclcpp::Publisher<px4_msgs::msg::ObstacleDistance>::SharedPtr candidate_pub_,px4_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr occupied_pub_;
  rclcpp::TimerBase::SharedPtr timer_,status_timer_,viz_timer_;
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<LocalObstacleMapper>());}
  catch(const std::exception &e){RCLCPP_FATAL(rclcpp::get_logger("local_obstacle_mapper"),"Fatal: %s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
