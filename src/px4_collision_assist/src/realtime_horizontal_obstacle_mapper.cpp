// Live, deskewed point returns only. No map/PCD, occupancy archive or Gazebo rays.
#include <px4_collision_assist/realtime_horizontal_geometry.hpp>
#include <px4_collision_assist/manual_obstacle_geometry.hpp>
#include <px4_collision_assist/px4_v117_topics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_msgs/msg/obstacle_distance.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstring>
#include <deque>
#include <memory>
#include <vector>

namespace rt=px4_collision_assist::realtime;
using Cloud=sensor_msgs::msg::PointCloud2;
using Odom=nav_msgs::msg::Odometry;
using Vec=Eigen::Vector3d;
using Iso=Eigen::Isometry3d;
using Steady=std::chrono::steady_clock;
static int64_t stamp(const builtin_interfaces::msg::Time &t) {
  return t.sec<0||t.nanosec>=1000000000u?-1:int64_t(t.sec)*1000000000LL+t.nanosec;
}
static double elapsed(Steady::time_point t) {
  return t==Steady::time_point{}?INFINITY:std::chrono::duration<double>(Steady::now()-t).count();
}
struct Pose {int64_t ns;Vec t;Eigen::Quaterniond q;};
static Iso matrix(const Pose &p) {Iso t=Iso::Identity();t.translation()=p.t;t.linear()=p.q.toRotationMatrix();return t;}
struct Frame {int64_t ns;Vec origin;std::vector<Vec> points;double uncertainty;bool allow_free;};

class RealtimeHorizontalMapper:public rclcpp::Node {
public:
  RealtimeHorizontalMapper():Node("local_obstacle_mapper") {
    const auto mode=declare_parameter<std::string>("map_source","realtime");
    if(mode!="realtime")throw std::invalid_argument("map_source must be realtime; historical maps are not used");
    world_=declare_parameter<std::string>("world_frame","camera_init");
    body_=declare_parameter<std::string>("lidar_body_frame","body");
    cloud_topic_=declare_parameter<std::string>("registered_cloud_topic","/cloud_registered_body");
    odom_topic_=declare_parameter<std::string>("lio_odom_topic","/Odometry");
    gravity_topic_=declare_parameter<std::string>("gravity_topic","/fastlio/gravity");
    tracking_topic_=declare_parameter<std::string>("tracking_topic","/fastlio/tracking_status");
    auto mount=declare_parameter<std::vector<double>>("base_to_sensor",{.08,0.,.12,0.,.122173048,0.});
    if(mount.size()!=6)throw std::invalid_argument("base_to_sensor must be base-to-FAST-LIO-IMU XYZ/RPY");
    std::array<double,6> m;std::copy(mount.begin(),mount.end(),m.begin());
    base_body_=px4_collision_assist::manual_obstacle::mounting(m);
    auto origin=declare_parameter<std::vector<double>>("lidar_origin_in_body",{0.,0.,0.});
    auto self=declare_parameter<std::vector<double>>("self_filter_half_size_m",{.36,.36,.20});
    if(origin.size()!=3||self.size()!=3)throw std::invalid_argument("Origin and self box require XYZ");
    origin_=Vec(origin[0],origin[1],origin[2]);self_=Vec(self[0],self[1],self[2]);
    if(!origin_.allFinite()||!self_.allFinite()||(self_.array()<0).any())throw std::invalid_argument("Invalid sensor/self geometry");
    auto disks=declare_parameter<std::vector<double>>("rotor_disks_xyzrh",std::vector<double>{});
    if(disks.size()%5)throw std::invalid_argument("rotor_disks_xyzrh requires XYZ/radius/half-height groups");
    for(size_t i=0;i<disks.size();i+=5) {
      for(size_t k=0;k<5;++k)if(!std::isfinite(disks[i+k]))throw std::invalid_argument("Invalid rotor geometry");
      if(disks[i+3]<=0||disks[i+4]<=0)throw std::invalid_argument("Invalid rotor dimensions");
      rotors_.push_back({Vec(disks[i],disks[i+1],disks[i+2]),disks[i+3],disks[i+4]});
    }
    cfg_.output_range=declare_parameter<double>("output_range_m",3.);
    cfg_.observation_range=declare_parameter<double>("max_ray_length_m",100.);
    cfg_.height_above=declare_parameter<double>("height_above_m",.6);
    cfg_.height_below=declare_parameter<double>("height_below_m",.45);
    cfg_.inflation=declare_parameter<double>("inflation_radius_m",.4);
    cfg_.free_margin=declare_parameter<double>("ray_motion_margin_m",.15);
    cfg_.free_subbins=declare_parameter<int>("free_sector_min_subbins",3);cfg_.validate();
    timeout_=declare_parameter<double>("sensor_timeout_s",.30);
    window_=declare_parameter<double>("live_window_s",.20);
    scan_duration_=declare_parameter<double>("scan_duration_s",.10);
    pose_gap_=declare_parameter<double>("pose_match_tolerance_s",.12);
    free_motion_=declare_parameter<double>("max_free_scan_motion_m",.10);
    origin_shift_=declare_parameter<double>("max_ray_origin_shift_m",.25);
    max_points_=declare_parameter<int>("max_points_per_frame",40000);
    live_=declare_parameter<bool>("publish_to_px4",false);
    ns_=px4_collision_assist::normalize_px4_namespace(declare_parameter<std::string>("px4_namespace","uav_1"));
    for(double v:{timeout_,window_,scan_duration_,pose_gap_,free_motion_,origin_shift_})
      if(!std::isfinite(v)||v<=0)throw std::invalid_argument("Invalid realtime timing/motion bound");
    if(timeout_>.6||window_>.3||scan_duration_>.2||pose_gap_>.2||free_motion_>.2||
       origin_shift_>.5||max_points_<100||max_points_>200000)
      throw std::invalid_argument("Realtime processing limits exceeded");
    const auto sensor=rclcpp::SensorDataQoS().keep_last(5);
    cloud_sub_=create_subscription<Cloud>(cloud_topic_,sensor,[this](Cloud::ConstSharedPtr c){onCloud(std::move(c));});
    odom_sub_=create_subscription<Odom>(odom_topic_,sensor,[this](Odom::ConstSharedPtr o){onOdom(*o);});
    const auto latched=rclcpp::QoS(1).reliable().transient_local();
    gravity_sub_=create_subscription<geometry_msgs::msg::Vector3Stamped>(gravity_topic_,latched,[this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr g){
      const Vec v(g->vector.x,g->vector.y,g->vector.z);
      if(g->header.frame_id!=world_||stamp(g->header.stamp)<=0||!v.allFinite()||v.norm()<7||v.norm()>12)return;
      gravity_=v;gravity_stamp_=stamp(g->header.stamp);gravity_receipt_=Steady::now();
    });
    tracking_sub_=create_subscription<std_msgs::msg::String>(tracking_topic_,latched,[this](std_msgs::msg::String::ConstSharedPtr s){
      tracking_=s->data.rfind("TRACKING_OK",0)==0;
      if(!tracking_){frames_.clear();pending_.reset();fault_="TRACKING_NOT_OK";}
    });
    vehicle_sub_=create_subscription<px4_msgs::msg::VehicleStatus>(
      px4_collision_assist::versioned_px4_topic<px4_msgs::msg::VehicleStatus>(ns_,"/fmu/out/vehicle_status"),sensor,
      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr s){vehicle_stamp_=s->timestamp;position_mode_=s->nav_state==s->NAVIGATION_STATE_POSCTL;vehicle_receipt_=Steady::now();});
    candidate_=create_publisher<px4_msgs::msg::ObstacleDistance>("~/candidate",sensor);
    status_=create_publisher<std_msgs::msg::String>("~/status",latched);
    visual_=create_publisher<Cloud>("~/occupied_cloud",sensor);
    output_topic_=px4_collision_assist::unversioned_px4_topic(ns_,"/fmu/in/obstacle_distance");
    if(live_)output_=create_publisher<px4_msgs::msg::ObstacleDistance>(output_topic_,rclcpp::QoS(1).best_effort());
    timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{publish();});
    status_timer_=create_wall_timer(std::chrono::milliseconds(250),[this]{report();});
    RCLCPP_INFO(get_logger(),"REALTIME_HORIZONTAL_ONLY: %s + %s + %s; %.2fs live window; %s; no map or simulated rays",
      cloud_topic_.c_str(),odom_topic_.c_str(),gravity_topic_.c_str(),window_,live_?"PX4 POSCTL OUTPUT ENABLED":"CANDIDATE ONLY");
  }
private:
  bool fresh(int64_t ns,double limit)const {
    if(ns<=0)return false;
    const double a=(now().nanoseconds()-ns)*1e-9;
    return a>=-.02&&a<limit;
  }
  bool findPose(int64_t ns,Pose &p)const {
    for(size_t i=0;i<poses_.size();++i) {
      if(poses_[i].ns==ns){p=poses_[i];return true;}
      if(i&&poses_[i-1].ns<ns&&ns<poses_[i].ns) {
        const auto &a=poses_[i-1],&b=poses_[i];if((b.ns-a.ns)*1e-9>pose_gap_)return false;
        const double u=double(ns-a.ns)/double(b.ns-a.ns);p={ns,a.t+(b.t-a.t)*u,a.q.slerp(u,b.q)};return true;
      }
    }return false; // Never extrapolate poses or refresh an old cloud's stamp.
  }
  void reset(const std::string &why) {frames_.clear();poses_.clear();pending_.reset();last_cloud_=0;cloud_receipt_={};fault_=why;}
  void onOdom(const Odom &m) {
    if(m.header.frame_id!=world_||m.child_frame_id!=body_)return;
    const auto t=stamp(m.header.stamp);const auto &p=m.pose.pose.position;const auto &r=m.pose.pose.orientation;
    Eigen::Quaterniond q(r.w,r.x,r.y,r.z);const Vec v(p.x,p.y,p.z);
    if(t<=0||!v.allFinite()||!q.coeffs().allFinite()||q.norm()<.5||q.norm()>1.5||!fresh(t,timeout_))return;
    q.normalize();
    if(!poses_.empty()) {
      const auto &old=poses_.back();
      if(t==old.ns)return;
      const double dt=(t-old.ns)*1e-9;
      if(dt<0||dt>1.||(v-old.t).norm()>.25+8*dt||q.angularDistance(old.q)>.15+8*dt)reset("ODOMETRY_DISCONTINUITY");
    }
    poses_.push_back({t,v,q});while(poses_.size()>200)poses_.pop_front();odom_receipt_=Steady::now();processPending();
  }
  void reject(const std::string &why) {++rejected_;fault_=why;frames_.clear();pending_.reset();}
  void onCloud(Cloud::ConstSharedPtr c) {
    ++received_;const auto t=stamp(c->header.stamp);
    if(c->header.frame_id!=body_){reject("EXPECTED_DESKEWED_BODY_FRAME");return;}
    if(!fresh(t,timeout_)){reject("CLOUD_SOURCE_STALE");return;}
    if(last_cloud_&&t<=last_cloud_){if(t<last_cloud_)reset("CLOUD_TIME_REGRESSION");return;}
    if(pending_&&stamp(pending_->header.stamp)>=t)return;
    pending_=std::move(c);processPending();
  }
  bool selfPoint(const Vec &p)const {
    if((p.cwiseAbs().array()<=self_.array()).all())return true;
    for(const auto &r:rotors_)if((p-r.c).head<2>().squaredNorm()<=r.r*r.r&&std::abs(p.z()-r.c.z())<=r.h)return true;
    return false;
  }
  void processPending() {
    if(!pending_||!tracking_)return;
    const auto c=pending_;const auto t=stamp(c->header.stamp);Pose pose;
    if(!fresh(t,timeout_)){reject("CLOUD_SOURCE_STALE");return;}
    if(!findPose(t,pose))return;
    const uint64_t count=uint64_t(c->width)*c->height;
    if(c->is_bigendian||!c->height||c->point_step<12||uint64_t(c->row_step)<uint64_t(c->width)*c->point_step||
       uint64_t(c->row_step)*c->height>c->data.size()||count>uint64_t(max_points_)){reject("INVALID_OR_OVERSIZED_CLOUD");return;}
    std::array<int,3> off{};
    for(size_t k=0;k<3;++k) {
      const std::string name=k==0?"x":k==1?"y":"z";
      const auto f=std::find_if(c->fields.begin(),c->fields.end(),[&](const auto &f){return f.name==name;});
      if(f==c->fields.end()||f->datatype!=sensor_msgs::msg::PointField::FLOAT32||f->count!=1||uint64_t(f->offset)+4>c->point_step){reject("INVALID_XYZ_FIELDS");return;}
      off[k]=int(f->offset);
    }
    Frame frame;frame.ns=t;const Iso world=matrix(pose);frame.origin=world*origin_;
    Pose begin;frame.allow_free=findPose(t-int64_t(scan_duration_*1e9),begin);
    frame.uncertainty=frame.allow_free?(matrix(begin)*origin_-frame.origin).norm():free_motion_;
    frame.allow_free=frame.allow_free&&frame.uncertainty<=free_motion_;
    frame.points.reserve(size_t(count));
    for(size_t row=0;row<c->height;++row)for(size_t col=0;col<c->width;++col) {
      const auto at=row*c->row_step+col*c->point_step;float values[3];
      for(size_t k=0;k<3;++k)std::memcpy(&values[k],c->data.data()+at+size_t(off[k]),4);
      const Vec p(values[0],values[1],values[2]);
      if(!p.allFinite()||(p-origin_).norm()>cfg_.observation_range||selfPoint(base_body_*p))continue;
      frame.points.push_back(world*p);
    }
    pending_.reset();last_cloud_=t;cloud_receipt_=Steady::now();last_points_=frame.points.size();
    if(frame.points.empty()){frames_.clear();fault_="NO_VALID_LIVE_RETURNS";return;}
    frames_.push_back(std::move(frame));while(frames_.size()>8)frames_.pop_front();fault_.clear();++admitted_;
  }
  std::string unavailable()const {
    if(!tracking_)return "TRACKING_NOT_OK";
    if(poses_.empty()||!fresh(poses_.back().ns,timeout_)||elapsed(odom_receipt_)>=timeout_)return "ODOM_STALE";
    if(!fresh(gravity_stamp_,timeout_)||elapsed(gravity_receipt_)>=timeout_)return "GRAVITY_STALE_OR_MISSING";
    if(!fault_.empty())return fault_;
    if(!fresh(last_cloud_,timeout_)||elapsed(cloud_receipt_)>=timeout_)return "CLOUD_STALE";
    if(frames_.empty())return "NO_LIVE_RETURNS";
    if(count_publishers(cloud_topic_)!=1||count_publishers(odom_topic_)!=1||count_publishers(gravity_topic_)!=1)return "INPUT_PUBLISHER_CONFLICT";
    return "";
  }
  void publish() {
    const auto begin=Steady::now();processPending();
    const auto current_ns=now().nanoseconds();
    if(last_clock_&&current_ns<last_clock_)reset("CLOCK_RESET");
    last_clock_=current_ns;
    while(!frames_.empty()&&(current_ns-frames_.front().ns)*1e-9>window_)frames_.pop_front();
    reason_=unavailable();rt::Distances distance;distance.fill(rt::unknown);std::vector<Vec> visual;
    int64_t evidence=last_cloud_;
    if(reason_.empty()) {
      try {
        const Iso body=matrix(poses_.back())*base_body_.inverse();
        const auto to_frd=rt::levelFrd(body.linear(),gravity_);
        rt::Projection projection(cfg_);const Vec current_origin=matrix(poses_.back())*origin_;
        evidence=frames_.front().ns-int64_t(scan_duration_*1e9);
        for(const auto &frame:frames_) {
          const Vec origin=to_frd*(frame.origin-body.translation());
          const bool free=frame.allow_free&&(frame.origin-current_origin).norm()<=origin_shift_;
          for(const auto &p:frame.points) {
            const Vec q=to_frd*(p-body.translation());projection.add(origin,q,free,frame.uncertainty);
            if(q.z()>=-cfg_.height_above&&q.z()<=cfg_.height_below&&q.head<2>().norm()<=cfg_.output_range)visual.push_back(p);
          }
        }
        distance=projection.finish();reason_="READY_REALTIME_HORIZONTAL";
      }catch(const std::exception &e){reason_="INVALID_HORIZONTAL_ATTITUDE";}
    }
    occupied_=clear_=unknown_=0;
    const auto max_cm=uint16_t(std::floor(cfg_.output_range*100.));
    for(auto d:distance){if(d==rt::unknown)++unknown_;else if(d==max_cm+1)++clear_;else ++occupied_;}
    px4_msgs::msg::ObstacleDistance message;message.frame=message.MAV_FRAME_BODY_FRD;
    message.sensor_type=message.MAV_DISTANCE_SENSOR_LASER;message.increment=5.f;message.angle_offset=0.f;
    message.min_distance=20;message.max_distance=max_cm;message.distances=distance;
    message.timestamp=uint64_t(std::max<int64_t>(1,evidence/1000));candidate_->publish(message);++published_;
    live_reason_="DISABLED";
    if(live_) {
      live_reason_=reason_!="READY_REALTIME_HORIZONTAL"?reason_:elapsed(vehicle_receipt_)>=.5||!vehicle_stamp_?"PX4_STATUS_STALE":!position_mode_?"NOT_POSITION_MODE":count_publishers(output_topic_)!=1?"PX4_PUBLISHER_CONFLICT":"PUBLISHED";
      if(live_reason_=="PUBLISHED") {
        const uint64_t px4_now=vehicle_stamp_+uint64_t(elapsed(vehicle_receipt_)*1e6);
        const uint64_t data_age=uint64_t(std::max<int64_t>(0,(current_ns-evidence)/1000));
        if(px4_now>data_age){message.timestamp=px4_now-data_age;output_->publish(message);++live_published_;}
        else live_reason_="INVALID_PX4_TIME";
      }
    }
    if(++visual_tick_%4==0)publishVisual(visual);
    processing_ms_=std::chrono::duration<double,std::milli>(Steady::now()-begin).count();
  }
  void publishVisual(const std::vector<Vec> &points) {
    Cloud m;m.header.frame_id=world_;m.header.stamp=rclcpp::Time(std::max<int64_t>(0,last_cloud_));
    m.height=1;m.width=uint32_t(points.size());m.point_step=12;m.row_step=m.width*12;m.is_dense=true;m.data.resize(m.row_step);
    for(size_t k=0;k<3;++k){sensor_msgs::msg::PointField f;f.name=k==0?"x":k==1?"y":"z";f.offset=k*4;f.datatype=f.FLOAT32;f.count=1;m.fields.push_back(f);}
    for(size_t i=0;i<points.size();++i)for(size_t k=0;k<3;++k){float v=float(points[i][int(k)]);std::memcpy(m.data.data()+i*12+k*4,&v,4);}
    visual_->publish(m);
  }
  void report() {
    const auto now_ns=now().nanoseconds();const double age=last_cloud_?(now_ns-last_cloud_)*1e-9:-1.;
    nlohmann::json j={{"mode","realtime_horizontal"},{"ready",reason_=="READY_REALTIME_HORIZONTAL"},
      {"reason",reason_},{"live_reason",live_reason_},{"publish_to_px4",live_},{"cloud_topic",cloud_topic_},
      {"gravity_topic",gravity_topic_},{"uses_history_map",false},{"uses_simulated_rays",false},
      {"source_age_s",age},{"window_s",window_},{"live_frames",frames_.size()},{"last_points",last_points_},
      {"received_clouds",received_},{"admitted_clouds",admitted_},{"rejected_clouds",rejected_},
      {"occupied_sectors",occupied_},{"free_sectors",clear_},{"unknown_sectors",unknown_},
      {"published_candidates",published_},{"published_to_px4",live_published_},{"processing_ms",processing_ms_}};
    std_msgs::msg::String m;m.data=j.dump();status_->publish(m);
  }
  struct Rotor {Vec c;double r,h;};
  rt::Config cfg_;Iso base_body_;Vec origin_,self_,gravity_=Vec::Zero();std::vector<Rotor> rotors_;
  std::deque<Pose> poses_;std::deque<Frame> frames_;Cloud::ConstSharedPtr pending_;
  std::string world_,body_,ns_,cloud_topic_,odom_topic_,gravity_topic_,tracking_topic_,output_topic_;
  std::string fault_="WAIT_LIVE_CLOUD",reason_="WAIT_INPUT",live_reason_="DISABLED";
  bool live_=false,tracking_=false,position_mode_=false;
  double timeout_,window_,scan_duration_,pose_gap_,free_motion_,origin_shift_,processing_ms_=0;
  int max_points_,visual_tick_=0;int64_t last_cloud_=0,gravity_stamp_=0,last_clock_=0;
  uint64_t vehicle_stamp_=0,received_=0,admitted_=0,rejected_=0,published_=0,live_published_=0;
  size_t occupied_=0,clear_=0,unknown_=72,last_points_=0;
  Steady::time_point cloud_receipt_{},odom_receipt_{},gravity_receipt_{},vehicle_receipt_{};
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr gravity_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
  rclcpp::Publisher<px4_msgs::msg::ObstacleDistance>::SharedPtr candidate_,output_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;rclcpp::Publisher<Cloud>::SharedPtr visual_;
  rclcpp::TimerBase::SharedPtr timer_,status_timer_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<RealtimeHorizontalMapper>());}
  catch(const std::exception &e){RCLCPP_FATAL(rclcpp::get_logger("realtime_horizontal_mapper"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
