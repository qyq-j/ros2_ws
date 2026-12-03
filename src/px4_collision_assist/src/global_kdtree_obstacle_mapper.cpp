// MB01A_CP_V10_GLOBAL_KDTREE_WITH_ROTOR_MASK
// 3-D map-index lookups + explicit short-term live ray evidence.
// No rolling ROI cloud, no persistent local occupancy grid.
// Safety: unknown space stays 65535; real hits override free; no flight commands.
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
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {
constexpr double PI=3.14159265358979323846;
constexpr uint16_t UNKNOWN=65535;
using Steady=std::chrono::steady_clock;
using Cloud=sensor_msgs::msg::PointCloud2;
using Odom=nav_msgs::msg::Odometry;
using Vec=Eigen::Vector3d;
using Quat=Eigen::Quaterniond;
using Iso=Eigen::Isometry3d;
int64_t ns(const builtin_interfaces::msg::Time &t){
  return t.sec<0||t.nanosec>=1000000000u ? -1 : int64_t(t.sec)*1000000000LL+t.nanosec;
}
double age(Steady::time_point t){
  if(t==Steady::time_point{})return std::numeric_limits<double>::infinity();
  return std::chrono::duration<double>(Steady::now()-t).count();
}
bool inside(const Vec &p,const Vec &half){return (p.cwiseAbs().array()<=half.array()).all();}
int wrap(int a,int n){return (a%n+n)%n;}
Iso mount(const std::vector<double> &v){
  if(v.size()!=6)throw std::invalid_argument("base_to_sensor requires XYZ RPY (6 values)");
  for(double x:v)if(!std::isfinite(x))throw std::invalid_argument("invalid base_to_sensor");
  Iso t=Iso::Identity();t.translation()=Vec(v[0],v[1],v[2]);
  t.linear()=(Eigen::AngleAxisd(v[5],Vec::UnitZ())*Eigen::AngleAxisd(v[4],Vec::UnitY())*
              Eigen::AngleAxisd(v[3],Vec::UnitX())).toRotationMatrix();
  return t;
}
struct Pose{int64_t stamp=0;Vec t=Vec::Zero();Quat q=Quat::Identity();};
Iso worldSensor(const Pose &p){Iso t=Iso::Identity();t.translation()=p.t;t.linear()=p.q.toRotationMatrix();return t;}
Eigen::Matrix3d worldToLevelFrd(const Iso &body){
  const auto &r=body.linear();const double yaw=std::atan2(r(1,0),r(0,0));
  return Vec(1.,-1.,-1.).asDiagonal()*Eigen::AngleAxisd(-yaw,Vec::UnitZ()).toRotationMatrix();
}
struct GridKey{int x=0,y=0,z=0;bool operator==(const GridKey &o)const{return x==o.x&&y==o.y&&z==o.z;}};
struct GridHash{size_t operator()(const GridKey &k)const{
  return size_t(uint32_t(k.x)*73856093u ^ uint32_t(k.y)*19349663u ^ uint32_t(k.z)*83492791u);
}};
GridKey gridKey(const Vec &p,double resolution){
  return {int(std::floor(p.x()/resolution)),int(std::floor(p.y()/resolution)),int(std::floor(p.z()/resolution))};
}
bool validCloud(const Cloud &m,bool with_kind=false){
  if(m.is_bigendian||!m.width||!m.height||m.point_step<12||
     uint64_t(m.row_step)<uint64_t(m.width)*m.point_step||
     uint64_t(m.row_step)*m.height>m.data.size())return false;
  for(const auto &name: {"x","y","z"}){
    auto f=std::find_if(m.fields.begin(),m.fields.end(),[&](const auto &v){return v.name==name;});
    if(f==m.fields.end()||f->datatype!=sensor_msgs::msg::PointField::FLOAT32||f->count!=1||
       uint64_t(f->offset)+4>m.point_step)return false;
  }
  if(with_kind){
    auto f=std::find_if(m.fields.begin(),m.fields.end(),[](const auto &v){return v.name=="ray_return";});
    if(f==m.fields.end()||f->datatype!=sensor_msgs::msg::PointField::UINT8||f->count!=1||
       uint64_t(f->offset)+1>m.point_step)return false;
  }
  return true;
}
// Read-only 3D KD-tree. Built once per global map update on a worker thread.
// Query allocates no internal mutable state and is safe on an immutable snapshot.
class KDTree3 {
public:
  explicit KDTree3(std::vector<Vec> points):pts_(std::move(points)){
    order_.resize(pts_.size());for(size_t i=0;i<order_.size();++i)order_[i]=int(i);
    nodes_.reserve(pts_.size());root_=build(0,int(order_.size()),0);
    order_.clear();order_.shrink_to_fit();
  }
  size_t size()const{return pts_.size();}
  const Vec &point(int i)const{return pts_[size_t(i)];}
  // Returns false on budget exhaustion: caller must fail closed, not truncate hits.
  bool radius(const Vec &at,double r,size_t cap,std::vector<int> &out)const{
    out.clear();return search(root_,at,r*r,cap,out);
  }
private:
  struct Node{int point=-1,left=-1,right=-1,axis=0;};
  int build(int first,int end,int depth){
    if(first>=end)return -1;
    const int axis=depth%3,mid=first+(end-first)/2;
    std::nth_element(order_.begin()+first,order_.begin()+mid,order_.begin()+end,
      [&](int a,int b){return pts_[size_t(a)][axis]<pts_[size_t(b)][axis];});
    const int n=int(nodes_.size());nodes_.push_back({order_[mid],-1,-1,axis});
    const int left=build(first,mid,depth+1),right=build(mid+1,end,depth+1);
    nodes_[size_t(n)].left=left;nodes_[size_t(n)].right=right;return n;
  }
  bool search(int n,const Vec &p,double r2,size_t cap,std::vector<int> &out)const{
    if(n<0)return true;
    const auto &node=nodes_[size_t(n)];const Vec &q=pts_[size_t(node.point)];
    const double delta=p[node.axis]-q[node.axis];
    const int near=delta<0?node.left:node.right,far=delta<0?node.right:node.left;
    if(!search(near,p,r2,cap,out))return false;
    if((p-q).squaredNorm()<=r2){if(out.size()>=cap)return false;out.push_back(node.point);}
    if(delta*delta<=r2 && !search(far,p,r2,cap,out))return false;
    return true;
  }
  std::vector<Vec> pts_;std::vector<int> order_;std::vector<Node> nodes_;int root_=-1;
};
struct Rotor{Vec c;double r=0,h=0;};
bool rotorContains(const Vec &p,const std::vector<Rotor> &disks){
  for(const auto &disk:disks){
    const double dx=p.x()-disk.c.x(),dy=p.y()-disk.c.y();
    if(dx*dx+dy*dy<=disk.r*disk.r&&std::abs(p.z()-disk.c.z())<=disk.h)return true;
  }
  return false;
}
std::vector<Rotor> rotorDisks(const std::vector<double> &p){
  if(p.size()!=20)throw std::invalid_argument("rotor_disks_xyzrh requires four SDF-derived disks");
  std::vector<Rotor> result;
  for(size_t i=0;i<p.size();i+=5){
    for(size_t j=0;j<5;++j)if(!std::isfinite(p[i+j]))throw std::invalid_argument("nonfinite rotor disk");
    if(p[i+3]<.05||p[i+3]>.25||p[i+4]<.005||p[i+4]>.10)throw std::invalid_argument("rotor radius/height invalid");
    result.push_back({Vec(p[i],p[i+1],p[i+2]),p[i+3],p[i+4]});
  }return result;
}
struct Snapshot{
  std::shared_ptr<const KDTree3> tree;
  Steady::time_point receipt{};
  int64_t source_stamp=0;
  size_t raw_count=0,discard_self=0,discard_rotor=0,distinct_count=0;
  double build_ms=0;
};
struct BodyFootprint{Vec p;Quat q;};
struct Ray{Vec origin,endpoint;bool hit=false;};
struct RayFrame{int64_t stamp=0;std::vector<Ray> rays;};
struct MapJob{Cloud::ConstSharedPtr msg;std::vector<BodyFootprint> footprints;uint64_t generation=0;};
} // namespace

class LocalObstacleMapper:public rclcpp::Node{
public:
  LocalObstacleMapper():Node("local_obstacle_mapper"){
    const auto sensor_mount=declare_parameter<std::vector<double>>("base_to_sensor",{.08,0.,.12,0.,.122173048,0.});
    body_sensor_=mount(sensor_mount);
    self_half_=declare_parameter<std::vector<double>>("self_filter_half_size_m",{.36,.36,.20});
    if(self_half_.size()!=3)throw std::invalid_argument("self_filter_half_size_m requires 3 values");
    for(double x:self_half_)if(!std::isfinite(x)||x<=0)throw std::invalid_argument("invalid self half-size");
    self_=Vec(self_half_[0],self_half_[1],self_half_[2]);
    rotors_=rotorDisks(declare_parameter<std::vector<double>>("rotor_disks_xyzrh",std::vector<double>{}));
    ns_=declare_parameter<std::string>("px4_namespace","uav_1");
    while(!ns_.empty()&&ns_.front()=='/')ns_.erase(0,1);
    frame_=declare_parameter<std::string>("world_frame","camera_init");
    lidar_frame_=declare_parameter<std::string>("lidar_body_frame","body");
    ray_frame_=declare_parameter<std::string>("ray_frame","mid360s");
    const auto source=declare_parameter<std::string>("map_source","laser_map_kdtree");
    if(source!="laser_map_kdtree"&&source!="laser_map_roi")
      throw std::invalid_argument("v9 supports laser_map_kdtree (legacy laser_map_roi alias), not incremental");
    map_source_alias_=source=="laser_map_roi";
    map_timeout_=declare_parameter<double>("history_map_timeout_s",8.0);
    output_range_=declare_parameter<double>("output_range_m",3.0);
    index_leaf_=declare_parameter<double>("global_index_voxel_m",0.20);
    query_radius_=declare_parameter<double>("global_query_radius_m",4.0);
    index_limit_=declare_parameter<int>("global_index_max_points",500000);
    query_limit_=declare_parameter<int>("global_query_max_points",100000);
    sweep_enabled_=declare_parameter<bool>("history_swept_body_mask_enabled",true);
    sweep_capacity_=declare_parameter<int>("history_swept_max_poses",25000);
    height_up_=declare_parameter<double>("height_above_m",0.6);
    height_down_=declare_parameter<double>("height_below_m",0.45);
    inflation_=declare_parameter<double>("inflation_radius_m",0.4);
    min_free_=declare_parameter<double>("min_proven_free_m",1.5);
    origin_shift_limit_=declare_parameter<double>("max_ray_origin_shift_m",0.25);
    ray_window_=declare_parameter<double>("ray_history_s",0.45);
    ray_range_=declare_parameter<double>("ray_processing_range_m",8.0);
    ray_max_range_=declare_parameter<double>("max_ray_length_m",100.0);
    motion_margin_=declare_parameter<double>("ray_motion_margin_m",0.15);
    sensor_timeout_=declare_parameter<double>("sensor_timeout_s",0.35);
    pose_tolerance_=declare_parameter<double>("pose_match_tolerance_s",0.16);
    max_rays_=declare_parameter<int>("max_rays_per_frame",6000);
    free_subbins_=declare_parameter<int>("free_sector_min_subbins",3);
    strict_free_=declare_parameter<bool>("strict_free_encoding",true);
    ray_fallback_=declare_parameter<bool>("ray_only_on_history_stale",true);
    outside_pos_=declare_parameter<bool>("publish_outside_position_mode",true);
    px4_time_=declare_parameter<std::string>("px4_timestamp_mode","vehicle_status");
    live_=declare_parameter<bool>("publish_to_px4",false);
    // Declare legacy parameters to keep old launch overrides harmless, but do not use their ROI/voxel caches.
    (void)declare_parameter<double>("roi_radius_m",8.0);
    (void)declare_parameter<double>("roi_z_half_m",2.0);
    (void)declare_parameter<double>("voxel_size_m",0.2);
    (void)declare_parameter<double>("history_roi_margin_m",4.0);
    (void)declare_parameter<int>("max_history_roi_points",120000);
    (void)declare_parameter<double>("obstacle_occupancy_ttl_s",4.0);
    (void)declare_parameter<double>("registered_cloud_timeout_s",0.6);
    if(map_timeout_<=0||map_timeout_>60||output_range_<1||output_range_>8||
       index_leaf_<.08||index_leaf_>.8||query_radius_<output_range_+inflation_+.1||query_radius_>20||
       index_limit_<10000||query_limit_<1000||sweep_capacity_<500||sweep_capacity_>100000||
       max_rays_<500||max_rays_>30000||height_up_<=0||height_down_<=0||inflation_<.2||inflation_>1||
       ray_range_<output_range_||ray_max_range_<ray_range_||sensor_timeout_<.15||sensor_timeout_>1||
       ray_window_<=0||ray_window_>1||free_subbins_<3||free_subbins_>5||
       (px4_time_!="vehicle_status"&&px4_time_!="system"))
      throw std::invalid_argument("v9 invalid KD-tree or collision parameters");
    const auto odom_topic=declare_parameter<std::string>("lio_odom_topic","/Odometry");
    const auto map_topic=declare_parameter<std::string>("history_map_topic","/Laser_map");
    const auto rays_topic=declare_parameter<std::string>("ray_cloud_topic","/mid360s/obstacle_ray_cloud_rotor_filtered");
    const auto sensor=rclcpp::SensorDataQoS().keep_last(5);
    odom_sub_=create_subscription<Odom>(odom_topic,sensor,[this](Odom::ConstSharedPtr m){onOdom(*m);});
    history_sub_=create_subscription<Cloud>(map_topic,rclcpp::QoS(1).reliable(),
      [this](Cloud::ConstSharedPtr m){onHistory(std::move(m));});
    ray_sub_=create_subscription<Cloud>(rays_topic,sensor,[this](Cloud::ConstSharedPtr m){
      if(m->header.frame_id!=ray_frame_||ns(m->header.stamp)<=0)return;
      pending_ray_=std::move(m);processPendingRay();
    });
    tracking_sub_=create_subscription<std_msgs::msg::String>("/fastlio/tracking_status",
      rclcpp::QoS(1).reliable().transient_local(),[this](std_msgs::msg::String::ConstSharedPtr m){
        const bool ok=m->data.rfind("TRACKING_OK",0)==0;
        if(!ok&&tracking_ok_)reset("LIO_TRACKING_LOST");
        tracking_ok_=ok;tracking_receipt_=Steady::now();tracking_raw_=m->data;
      });
    vehicle_sub_=create_subscription<px4_msgs::msg::VehicleStatus>(
      "/"+ns_+"/fmu/out/vehicle_status_v1",sensor,
      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr m){
        position_mode_=m->nav_state==px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
        vehicle_stamp_=m->timestamp;vehicle_receipt_=Steady::now();
      });
    candidate_pub_=create_publisher<px4_msgs::msg::ObstacleDistance>("~/candidate",sensor);
    status_pub_=create_publisher<std_msgs::msg::String>("~/status",rclcpp::QoS(1).reliable().transient_local());
    visual_pub_=create_publisher<Cloud>("~/occupied_cloud",sensor);
    if(live_)px4_pub_=create_publisher<px4_msgs::msg::ObstacleDistance>(
      "/"+ns_+"/fmu/in/obstacle_distance",rclcpp::QoS(1).best_effort());
    worker_=std::thread([this]{indexLoop();});
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this]{publish();});
    status_timer_=create_wall_timer(std::chrono::milliseconds(250),[this]{status();});
    visual_timer_=create_wall_timer(std::chrono::milliseconds(500),[this]{visualize();});
    RCLCPP_WARN(get_logger(),"MB01A V10 ROTOR MASK + GLOBAL KD-TREE; %s; index leaf %.2fm query %.2fm; no local occupancy grid",
      live_?"LIVE_PX4":"DRY_RUN",index_leaf_,query_radius_);
  }
  ~LocalObstacleMapper()override{
    {std::lock_guard<std::mutex> lock(job_mutex_);worker_stop_=true;queued_=MapJob{};}
    job_cv_.notify_all();if(worker_.joinable())worker_.join();
  }
private:
  // /fastlio/tracking_status may be event-driven, not a heartbeat.
  // Keep TRACKING_OK latched until a STOPPED/FAULT update; live odometry is
  // independently required by ready() to establish ongoing liveness.
  bool trackFresh()const{return tracking_ok_;}
  bool odomFresh()const{return !poses_.empty()&&age(odom_receipt_)<sensor_timeout_;}
  std::shared_ptr<const Snapshot> snapshot()const{
    std::lock_guard<std::mutex> lock(snapshot_mutex_);return snapshot_;
  }
  void reset(const char *why){
    ++generation_;ray_frames_.clear();pending_ray_.reset();poses_.clear();swept_.clear();
    ray_receipt_={};odom_receipt_={};last_ray_ns_=0;reason_=why;last_visual_.clear();
    {std::lock_guard<std::mutex> lock(snapshot_mutex_);snapshot_.reset();}
    {std::lock_guard<std::mutex> lock(job_mutex_);queued_=MapJob{};}
  }
  void onOdom(const Odom &m){
    if(m.header.frame_id!=frame_||m.child_frame_id!=lidar_frame_)return;
    const int64_t t=ns(m.header.stamp);const auto &v=m.pose.pose.orientation;
    Quat q(v.w,v.x,v.y,v.z);Vec p(m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z);
    if(t<=0||!p.allFinite()||!q.coeffs().allFinite()||q.norm()<.5||q.norm()>1.5)return;
    q.normalize();
    if(!poses_.empty()){
      const auto &prev=poses_.back();
      if(t<=prev.stamp){if(t<prev.stamp)reset("ODOM_TIME_REGRESSION");else return;}
      else{
        const double dt=(t-prev.stamp)*1e-9;
        if((p-prev.t).norm()>std::max(.8,4*dt+.2)||
           prev.q.angularDistance(q)>std::max(.7,2*dt+.1))reset("LIO_POSE_JUMP");
      }
    }
    poses_.push_back({t,p,q});
    while(poses_.size()>60||(poses_.size()>1&&t-poses_.front().stamp>2000000000LL))poses_.pop_front();
    odom_receipt_=Steady::now();
    if(trackFresh()&&sweep_enabled_){
      const Iso body=worldSensor(poses_.back())*body_sensor_.inverse();
      const BodyFootprint f{body.translation(),Quat(body.rotation())};
      if(swept_.empty()||(f.p-swept_.back().p).norm()>.10||
         f.q.angularDistance(swept_.back().q)>.16){
        if(swept_.size()<size_t(sweep_capacity_))swept_.push_back(f);
        else sweep_full_=true;
      }
    }
    processPendingRay();
  }
  bool findPose(int64_t t,Pose &out)const{
    if(poses_.empty()||t<=0)return false;
    if(t<=poses_.front().stamp){
      if((poses_.front().stamp-t)*1e-9>pose_tolerance_)return false;
      out=poses_.front();return true;
    }
    if(t>=poses_.back().stamp){
      if((t-poses_.back().stamp)*1e-9>pose_tolerance_)return false;
      out=poses_.back();return true;
    }
    for(size_t i=1;i<poses_.size();++i){
      const auto &a=poses_[i-1],&b=poses_[i];
      if(t<b.stamp){
        if((t-a.stamp)*1e-9>pose_tolerance_||(b.stamp-t)*1e-9>pose_tolerance_)return false;
        const double f=double(t-a.stamp)/double(b.stamp-a.stamp);
        out={t,a.t+f*(b.t-a.t),a.q.slerp(f,b.q).normalized()};return true;
      }
    }
    return false;
  }
  void onHistory(Cloud::ConstSharedPtr m){
    if(!trackFresh()||m->header.frame_id!=frame_||ns(m->header.stamp)<=0||!validCloud(*m)){
      ++invalid_history_;return;
    }
    // Never copy/voxelize or build a global tree on the 10 Hz control executor.
    MapJob job;job.msg=std::move(m);job.generation=generation_.load();
    if(sweep_enabled_)job.footprints=swept_;
    {std::lock_guard<std::mutex> lock(job_mutex_);
      if(queued_.msg)++skipped_map_updates_;
      queued_=std::move(job);
    }
    job_cv_.notify_one();
  }
  void indexLoop(){
    for(;;){
      MapJob job;
      {
        std::unique_lock<std::mutex> lock(job_mutex_);
        job_cv_.wait(lock,[&]{return worker_stop_||bool(queued_.msg);});
        if(worker_stop_)return;
        job=std::move(queued_);queued_=MapJob{};
      }
      auto begin=Steady::now();
      const Cloud &m=*job.msg;
      // Hash historical aircraft footprints, then remove only returns strictly
      // inside an aircraft body. This masks old-path self echoes, not nearby walls.
      std::unordered_map<GridKey,std::vector<int>,GridHash> swept_index;
      if(sweep_enabled_){
        for(size_t i=0;i<job.footprints.size();++i)
          swept_index[gridKey(job.footprints[i].p,1.)].push_back(int(i));
      }
      auto selfEcho=[&](const Vec &p) -> int {
        if(swept_index.empty())return false;
        const auto key=gridKey(p,1.);
        for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy)for(int dz=-1;dz<=1;++dz){
          GridKey n{key.x+dx,key.y+dy,key.z+dz};const auto it=swept_index.find(n);
          if(it==swept_index.end())continue;
          for(int i:it->second){
            const auto &f=job.footprints[size_t(i)];
            if((f.p-p).squaredNorm()>.8*.8)continue;
            const Vec local=f.q.conjugate()*(p-f.p);
            if(inside(local,self_))return 1;
            if(rotorContains(local,rotors_))return 2;
          }
        }
        return false;
      };
      size_t raw=0,masked=0,rotor_masked=0;
      std::unordered_set<GridKey,GridHash> unique;
      std::vector<Vec> points;
      const size_t n=size_t(m.width)*m.height;
      unique.reserve(std::min(n,size_t(index_limit_)));points.reserve(std::min(n,size_t(index_limit_)));
      sensor_msgs::PointCloud2ConstIterator<float> x(m,"x"),y(m,"y"),z(m,"z");
      bool overflow=false;
      for(size_t i=0;i<n;++i,++x,++y,++z){
        const Vec p(*x,*y,*z);if(!p.allFinite())continue;
        ++raw;
        const int echo=selfEcho(p);
        if(echo){++masked;if(echo==2)++rotor_masked;continue;}
        const auto key=gridKey(p,index_leaf_);
        if(!unique.insert(key).second)continue;
        if(points.size()>=size_t(index_limit_)){overflow=true;break;}
        points.push_back(p); // real hit, not the center of its voxel
      }
      auto candidate=std::make_shared<Snapshot>();
      candidate->raw_count=raw;candidate->discard_self=masked;candidate->discard_rotor=rotor_masked;
      candidate->distinct_count=points.size();candidate->source_stamp=ns(m.header.stamp);
      if(!overflow)candidate->tree=std::make_shared<KDTree3>(std::move(points));
      candidate->build_ms=std::chrono::duration<double,std::milli>(Steady::now()-begin).count();
      candidate->receipt=Steady::now();
      if(job.generation!=generation_.load())continue; // reject map prepared before LIO reset
      {std::lock_guard<std::mutex> lock(snapshot_mutex_);snapshot_=candidate;}
      map_overflow_.store(overflow);
      index_build_ms_.store(candidate->build_ms);
      index_build_peak_ms_.store(std::max(index_build_peak_ms_.load(),candidate->build_ms));
      ++index_versions_;
    }
  }
  void processPendingRay(){
    if(!pending_ray_||!trackFresh())return;
    auto begin=Steady::now();const auto m=pending_ray_;const int64_t t=ns(m->header.stamp);
    Pose pose;if(!findPose(t,pose))return;
    pending_ray_.reset();
    if(!validCloud(*m,true)){reason_="INVALID_RAY_CLOUD_FIELDS";return;}
    if(last_ray_ns_&&t<=last_ray_ns_){if(t<last_ray_ns_)reset("RAY_TIME_REGRESSION");return;}
    const Iso sensor=worldSensor(pose);
    RayFrame frame;frame.stamp=t;
    const size_t n=size_t(m->width)*m->height;
    const size_t stride=std::max<size_t>(1,(n+size_t(max_rays_)-1)/size_t(max_rays_));
    frame.rays.reserve(std::min(n,size_t(max_rays_)));
    sensor_msgs::PointCloud2ConstIterator<float> x(*m,"x"),y(*m,"y"),z(*m,"z");
    sensor_msgs::PointCloud2ConstIterator<uint8_t> kind(*m,"ray_return");
    last_ray_hits_=0;last_ray_nohits_=0;last_rotor_guard_hits_=0;
    for(size_t i=0;i<n;++i,++x,++y,++z,++kind){
      if(i%stride)continue;
      const Vec p(*x,*y,*z);const uint8_t k=*kind;
      if(!p.allFinite()||(k!=1&&k!=2))continue;
      const double length=p.norm();
      if(length<.2||length>ray_max_range_+.5)continue;
      if(k==1){
        const Vec body_hit=body_sensor_*p;
        if(inside(body_hit,self_))continue;
        if(rotorContains(body_hit,rotors_)){++last_rotor_guard_hits_;continue;}
      }
      if(k==1)++last_ray_hits_;else ++last_ray_nohits_;
      const double len=std::min(length,ray_range_);
      Ray r{sensor.translation(),sensor*(p*(len/length)),k==1&&length<=ray_range_};
      frame.rays.push_back(std::move(r));
    }
    if(frame.rays.empty()){reason_="NO_VALID_RAYS";return;}
    sampled_rays_=frame.rays.size();ray_frames_.push_back(std::move(frame));
    last_ray_ns_=t;ray_receipt_=Steady::now();
    while(!ray_frames_.empty()&&(t-ray_frames_.front().stamp)*1e-9>ray_window_)
      ray_frames_.pop_front();
    ray_ms_=std::chrono::duration<double,std::milli>(Steady::now()-begin).count();
  }
  bool ready()const{
    return trackFresh()&&odomFresh()&&age(ray_receipt_)<sensor_timeout_&&
      age(vehicle_receipt_)<1.0&&(px4_time_!="vehicle_status"||vehicle_stamp_>0)&&
      (outside_pos_||position_mode_)&&!poses_.empty();
  }
  void projectHit(const Vec &p_world,const Iso &body,const Eigen::Matrix3d &to_frd,
                  double point_inflation,std::array<uint16_t,72> &obstacles,
                  std::vector<Vec> &visual,size_t &applied)const{
    // Known actual body interior cannot contain a stationary external obstacle.
    const Vec body_point=body.inverse()*p_world;
    if(inside(body_point,self_)||rotorContains(body_point,rotors_))return;
    const Vec p=to_frd*(p_world-body.translation());
    if(p.z() < -height_up_||p.z()>height_down_)return;
    const double d=p.head<2>().norm();
    if(!std::isfinite(d)||d>output_range_+point_inflation)return;
    ++applied;
    if(d>output_range_)return; // still needed for search margin, but not within PX4 advertised range
    const double a=std::atan2(p.y(),p.x());
    const double width=d<=point_inflation?PI:std::asin(std::min(1.,point_inflation/d))+2*PI/72;
    const uint16_t cm=uint16_t(std::floor(std::max(.2,d-index_leaf_*.5)*100));
    const double step=2*PI/72;
    const int center=int(std::llround(a/step));
    const int span=std::min(36,int(std::ceil(width/step))+1);
    for(int j=-span;j<=span;++j){
      const int i=wrap(center+j,72);
      if(std::abs(std::remainder(i*step-a,2*PI))<=width)obstacles[size_t(i)]=std::min(obstacles[size_t(i)],cm);
    }
    visual.push_back(p_world);
  }
  void publish(){
    if(!ready()){
      reason_=!trackFresh()?"TRACKING_NOT_OK":!odomFresh()?"ODOM_STALE":
        age(ray_receipt_)>=sensor_timeout_?"RAYS_STALE":
        age(vehicle_receipt_)>=1.?"PX4_STATUS_STALE":
        px4_time_=="vehicle_status"&&vehicle_stamp_==0?"PX4_TIMESTAMP_MISSING":"NOT_POSITION_MODE";
      last_visual_.clear();return;
    }
    auto begin=Steady::now();
    const Iso body=worldSensor(poses_.back())*body_sensor_.inverse();
    const Eigen::Matrix3d to_frd=worldToLevelFrd(body);
    const Vec sensor_at=poses_.back().t;
    auto map=snapshot();const bool map_good=map&&map->tree&&!map_overflow_.load()&&
      age(map->receipt)<=map_timeout_;
    if(!map_good&&!ray_fallback_){reason_="HISTORY_INDEX_NOT_READY";last_visual_.clear();return;}
    std::array<uint16_t,72> obstacle{},distance{};obstacle.fill(UNKNOWN);distance.fill(UNKNOWN);
    size_t applied=0;std::vector<Vec> rendered;
    size_t from_map=0,from_live=0;
    const double index_inflation=inflation_+0.5*std::sqrt(3.)*index_leaf_;
    if(map_good){
      std::vector<int> results;
      const auto started=Steady::now();
      if(!map->tree->radius(body.translation(),query_radius_,size_t(query_limit_),results)){
        reason_="KD_QUERY_POINT_LIMIT";last_visual_.clear();++query_overflows_;return;
      }
      index_query_points_=results.size();
      for(int idx:results)projectHit(map->tree->point(idx),body,to_frd,index_inflation,obstacle,rendered,applied);
      from_map=applied;
      query_ms_=std::chrono::duration<double,std::milli>(Steady::now()-started).count();
      query_peak_ms_=std::max(query_peak_ms_,query_ms_);
    }else{index_query_points_=0;query_ms_=0;}
    std::array<uint16_t,360> free_cells{};free_cells.fill(0);
    for(const auto &frame:ray_frames_){
      if(frame.stamp>poses_.back().stamp+50000000LL||
         (poses_.back().stamp-frame.stamp)*1e-9>ray_window_)continue;
      for(const auto &r:frame.rays){
        const double shift=(r.origin-sensor_at).norm();if(shift>origin_shift_limit_)continue;
        if(r.hit)projectHit(r.endpoint,body,to_frd,inflation_,obstacle,rendered,applied);
        const Vec origin=to_frd*(r.origin-body.translation());
        const Vec diff=to_frd*(r.endpoint-r.origin);const double len=diff.norm();
        if(len<.2||origin.z() < -height_up_||origin.z()>height_down_)continue;
        const Vec dir=diff/len;
        double extent=len;
        if(dir.z()>1e-9)extent=std::min(extent,(height_down_-origin.z())/dir.z());
        if(dir.z()<-1e-9)extent=std::min(extent,(-height_up_-origin.z())/dir.z());
        if(r.hit)extent=std::min(extent,std::max(0.,len-.4));
        const double clearance=extent*dir.head<2>().norm()-origin.head<2>().norm()-motion_margin_-shift;
        if(!std::isfinite(clearance)||clearance<min_free_)continue;
        const double a=std::atan2(dir.y(),dir.x())*180./PI;
        const uint16_t cm=uint16_t(std::floor(std::min(clearance,ray_range_)*100));
        for(int c=int(std::floor(a));c<=int(std::ceil(a));++c){
          if(std::abs(a-c)>.55)continue;
          auto &v=free_cells[size_t(wrap(c,360))];v=std::max(v,cm);
        }
      }
    }
    from_live=applied-from_map;
    last_map_projected_=from_map;last_live_projected_=from_live;
    occupied_=known_=free_=partial_free_=0;
    const uint16_t max_cm=uint16_t(std::ceil(output_range_*100));
    for(int i=0;i<72;++i){
      int count=0;bool left=false,right=false;
      for(int k=-2;k<=2;++k){
        if(free_cells[size_t(wrap(i*5+k,360))]>=max_cm){++count;
          if(k==-2)left=true;if(k==2)right=true;
        }
      }
      if(count>0)++partial_free_;
      if(obstacle[size_t(i)]!=UNKNOWN){distance[size_t(i)]=obstacle[size_t(i)];++occupied_;}
      else if(strict_free_ && count>=free_subbins_ && left&&right){
        distance[size_t(i)]=max_cm+1;++free_;
      }
      // Non-strict mode does NOT invent clearance from missing evidence.
      if(distance[size_t(i)]!=UNKNOWN)++known_;
    }
    px4_msgs::msg::ObstacleDistance output;
    const int64_t ray_age_us=std::max<int64_t>(0,int64_t(age(ray_receipt_)*1e6));
    if(px4_time_=="vehicle_status"){
      const auto status_age_us=std::max<int64_t>(0,int64_t(age(vehicle_receipt_)*1e6));
      const uint64_t px4_now=vehicle_stamp_+uint64_t(status_age_us);
      output.timestamp=px4_now>uint64_t(ray_age_us)?px4_now-uint64_t(ray_age_us):uint64_t(1);
    }else{
      output.timestamp=uint64_t(std::max<int64_t>(1,
        int64_t(system_clock_.now().nanoseconds()/1000)-
        std::max<int64_t>(0,now().nanoseconds()-last_ray_ns_)/1000));
    }
    output.frame=output.MAV_FRAME_BODY_FRD;output.sensor_type=output.MAV_DISTANCE_SENSOR_LASER;
    output.increment=5.f;output.angle_offset=0.f;output.min_distance=20;
    output.max_distance=max_cm;output.distances=distance;
    unknown_switch_=distance_step_=0;
    if(previous_valid_)for(int i=0;i<72;++i){
      const auto a=previous_[size_t(i)],b=distance[size_t(i)];
      if((a==UNKNOWN)!=(b==UNKNOWN))++unknown_switch_;
      if(a!=UNKNOWN&&b!=UNKNOWN&&std::abs(int(a)-int(b))>50)++distance_step_;
    }
    previous_=distance;previous_valid_=true;
    all_20cm_=std::all_of(distance.begin(),distance.end(),[](uint16_t x){return x==20;});
    if(all_20cm_ && !previous_all_20cm_)
      RCLCPP_ERROR(get_logger(),
        "MB01A_V9_ALL_20CM map_projected=%zu live_projected=%zu map_query_points=%zu index_age_s=%.2f",
        from_map,from_live,index_query_points_,map?age(map->receipt):-1.);
    previous_all_20cm_=all_20cm_;
    candidate_pub_->publish(output);
    if(live_){
      if(count_publishers("/"+ns_+"/fmu/in/obstacle_distance")>1){
        reason_="PX4_OBSTACLE_PUBLISHER_CONFLICT";last_visual_.clear();return;
      }
      px4_pub_->publish(output);
    }
    ++published_;last_visual_.swap(rendered);projected_points_=applied;
    reason_=live_?"LIVE_PUBLISHED":"DRY_RUN_CANDIDATE_PUBLISHED";
    if(!map_good)reason_+="_RAY_ONLY";
    output_ms_=std::chrono::duration<double,std::milli>(Steady::now()-begin).count();
    output_peak_ms_=std::max(output_peak_ms_,output_ms_);
    if(output_ms_>50)++over_50_;if(output_ms_>100)++over_100_;
  }
  void visualize(){
    if(visual_pub_->get_subscription_count()==0)return;
    // Visualization is just the last query result, never a maintained ROI/occupancy map.
    Cloud m;m.header.frame_id=frame_;m.header.stamp=now();
    sensor_msgs::PointCloud2Modifier modifier(m);modifier.setPointCloud2FieldsByString(1,"xyz");
    modifier.resize(last_visual_.size());
    sensor_msgs::PointCloud2Iterator<float> x(m,"x"),y(m,"y"),z(m,"z");
    for(const auto &p:last_visual_){*x=float(p.x());*y=float(p.y());*z=float(p.z());++x;++y;++z;}
    visual_pub_->publish(m);
  }
  void status(){
    const auto snap=snapshot();const bool valid=snap&&snap->tree&&!map_overflow_.load()&&age(snap->receipt)<map_timeout_;
    nlohmann::json j={
      {"algorithm","global_kdtree_ray_rotor_v10"},{"map_source","laser_map_kdtree"},
      {"legacy_map_source_alias",map_source_alias_},{"mode",live_?"LIVE_PX4":"DRY_RUN"},
      {"ready",ready()},{"reason",reason_},{"tracking_ok",trackFresh()},
      {"tracking_status_raw",tracking_raw_},{"tracking_status_age_s",age(tracking_receipt_)},
      {"position_mode",position_mode_},{"published_scans",published_},
      {"history_index_valid",valid},{"history_index_versions",index_versions_.load()},
      {"history_index_points",snap?snap->distinct_count:0},
      {"history_raw_points",snap?snap->raw_count:0},
      {"history_swept_masked_points",snap?snap->discard_self:0},
      {"history_rotor_masked_points",snap?snap->discard_rotor:0},
      {"rotor_disk_count",rotors_.size()},{"ray_rotor_guard_hits_last",last_rotor_guard_hits_},
      {"history_index_build_ms",index_build_ms_.load()},
      {"history_index_build_peak_ms",index_build_peak_ms_.load()},
      {"history_index_age_s",snap&&std::isfinite(age(snap->receipt))?nlohmann::json(age(snap->receipt)):nlohmann::json(nullptr)},
      {"history_index_overflow",map_overflow_.load()},{"history_updates_skipped",skipped_map_updates_.load()},
      {"history_invalid_frames",invalid_history_.load()},{"swept_poses",swept_.size()},
      {"swept_pose_limit_reached",sweep_full_},
      {"global_index_voxel_m",index_leaf_},{"global_query_radius_m",query_radius_},
      {"query_points",index_query_points_},{"query_processing_ms",query_ms_},
      {"query_peak_ms",query_peak_ms_},{"query_overflow_count",query_overflows_},
      {"projected_points",projected_points_},{"map_projected_points",last_map_projected_},
      {"live_projected_points",last_live_projected_},{"all_20cm",all_20cm_},
      {"occupied_voxels",0},
      {"history_roi_points",0},{"collision_slab_voxels",projected_points_},
      {"output_range_m",output_range_},{"strict_free_encoding",strict_free_},
      {"ray_only_on_history_stale",ray_fallback_},{"ray_only_active",!valid},
      {"free_sector_min_subbins",free_subbins_},
      {"ray_cloud_age_s",std::isfinite(age(ray_receipt_))?nlohmann::json(age(ray_receipt_)):nlohmann::json(nullptr)},
      {"odom_age_s",std::isfinite(age(odom_receipt_))?nlohmann::json(age(odom_receipt_)):nlohmann::json(nullptr)},
      {"ray_history_frames",ray_frames_.size()},{"sampled_rays_last_frame",sampled_rays_},
      {"ray_hit_count_last_frame",last_ray_hits_},{"ray_nohit_count_last_frame",last_ray_nohits_},
      {"ray_processing_ms",ray_ms_},{"output_processing_ms",output_ms_},
      {"output_processing_peak_ms",output_peak_ms_},{"output_over_50ms",over_50_},
      {"output_over_100ms",over_100_},{"known_sectors",known_},
      {"occupied_sectors",occupied_},{"certified_free_sectors",free_},
      {"unknown_sectors",72-known_},{"partial_free_coverage_sectors",partial_free_},
      {"switched_unknown_sectors",unknown_switch_},{"large_distance_step_sectors",distance_step_},
      {"px4_vehicle_status_timestamp_us",vehicle_stamp_},{"px4_timestamp_mode",px4_time_}
    };
    std_msgs::msg::String out;out.data=j.dump();status_pub_->publish(out);
  }
  // immutable map snapshot; worker-only publishes a new pointer after construction
  mutable std::mutex snapshot_mutex_,job_mutex_;
  std::condition_variable job_cv_;std::thread worker_;
  MapJob queued_{};bool worker_stop_=false;
  std::shared_ptr<const Snapshot> snapshot_;
  std::atomic<uint64_t> generation_{1},index_versions_{0},skipped_map_updates_{0},invalid_history_{0};
  std::atomic<double> index_build_ms_{0},index_build_peak_ms_{0};
  std::atomic<bool> map_overflow_{false};
  Iso body_sensor_=Iso::Identity();Vec self_=Vec(.36,.36,.2);std::vector<double> self_half_;
  std::vector<Rotor> rotors_;size_t last_rotor_guard_hits_=0;
  std::string ns_,frame_,lidar_frame_,ray_frame_,tracking_raw_,reason_="WAIT_INPUT",px4_time_="vehicle_status";
  bool map_source_alias_=false,strict_free_=true,ray_fallback_=true,outside_pos_=true;
  bool live_=false,tracking_ok_=false,position_mode_=false,sweep_enabled_=true,sweep_full_=false;
  double map_timeout_=8.,output_range_=3.,index_leaf_=.2,query_radius_=4.;
  double height_up_=.6,height_down_=.45,inflation_=.4,min_free_=1.5,origin_shift_limit_=.25;
  double ray_window_=.45,ray_range_=8.,ray_max_range_=100.,motion_margin_=.15,sensor_timeout_=.35,pose_tolerance_=.16;
  int index_limit_=500000,query_limit_=100000,sweep_capacity_=25000,max_rays_=6000,free_subbins_=3;
  uint64_t vehicle_stamp_=0;int64_t last_ray_ns_=0;
  std::deque<Pose> poses_;std::vector<BodyFootprint> swept_;
  std::deque<RayFrame> ray_frames_;Cloud::ConstSharedPtr pending_ray_;
  size_t sampled_rays_=0,last_ray_hits_=0,last_ray_nohits_=0,projected_points_=0;
  size_t last_map_projected_=0,last_live_projected_=0;
  bool all_20cm_=false,previous_all_20cm_=false;
  size_t index_query_points_=0,known_=0,occupied_=0,free_=0,partial_free_=0,published_=0;
  size_t unknown_switch_=0,distance_step_=0,query_overflows_=0,over_50_=0,over_100_=0;
  double ray_ms_=0,query_ms_=0,query_peak_ms_=0,output_ms_=0,output_peak_ms_=0;
  std::vector<Vec> last_visual_;
  std::array<uint16_t,72> previous_{};bool previous_valid_=false;
  Steady::time_point tracking_receipt_{},odom_receipt_{},ray_receipt_{},vehicle_receipt_{};
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr history_sub_,ray_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
  rclcpp::Publisher<px4_msgs::msg::ObstacleDistance>::SharedPtr candidate_pub_,px4_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr visual_pub_;
  rclcpp::TimerBase::SharedPtr timer_,status_timer_,visual_timer_;
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<LocalObstacleMapper>());}
  catch(const std::exception &e){RCLCPP_FATAL(rclcpp::get_logger("local_obstacle_mapper"),"Fatal: %s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
