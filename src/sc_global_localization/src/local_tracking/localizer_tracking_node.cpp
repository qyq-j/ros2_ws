#include <chrono>
#include <cmath>
#include <future>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/empty.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <tf2_ros/transform_broadcaster.h>
#include "localizers/icp_localizer.h"
using Scan=sensor_msgs::msg::PointCloud2;
using Odom=nav_msgs::msg::Odometry;
using Pose=geometry_msgs::msg::PoseStamped;
using Policy=message_filters::sync_policies::ApproximateTime<Scan,Odom>;
using Steady=std::chrono::steady_clock;
class Tracking : public rclcpp::Node {
 std::shared_ptr<ICPLocalizer> icp;
 pcl::KdTreeFLANN<PointType> tree;
 message_filters::Subscriber<Scan> clouds;message_filters::Subscriber<Odom> odoms;
 std::shared_ptr<message_filters::Synchronizer<Policy>> sync;
 rclcpp::Subscription<Pose>::SharedPtr seeds;
 rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr resets;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health;
 rclcpp::Publisher<Pose>::SharedPtr poses,offsets,matched_poses;
 std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
 struct Alignment {
  Eigen::Matrix4d offset=Eigen::Matrix4d::Identity();
  Eigen::Matrix4d local_pose=Eigen::Matrix4d::Identity();
  Eigen::Matrix4d matched_sensor_pose=Eigen::Matrix4d::Identity();
  builtin_interfaces::msg::Time sample_stamp;
  double overlap=0.,translation=-1.,angle=-1.,rough=-1.,refine=-1.;
  std::string rejection;
 };
 std::future<Alignment> pending;
 rclcpp::TimerBase::SharedPtr timer,heartbeat;
 uint64_t generation=0,pending_generation=0;
 Steady::time_point last_alignment{},pending_received{};
 double rough_score=-1.,refine_score=-1.;
 Scan::ConstSharedPtr scan;Odom::ConstSharedPtr odom;
 Eigen::Matrix4d offset=Eigen::Matrix4d::Identity();
 bool initialized=false,publish_tf=true,awaiting_seed=true;
 bool bounded_reacquisition=false,recovery_verified=false;
 int recovery_confirmations=0,recovery_needed=3;
 int64_t recovery_stamp=-1;
 Eigen::Matrix4d recovery_candidate=Eigen::Matrix4d::Identity();
 double recovery_max_translation=.25,recovery_max_angle=.035,recovery_max_gap=2.;
 int failures=0,limit=3;uint64_t alignment_id=0,seed_id=0;
 int64_t last_aligned=-1,last_stamp=-1;Steady::time_point received=Steady::now();
 std::string last_logged_state;
 Steady::time_point last_status_log{};
 std::string reason="waiting_for_seed";double correction_translation=-1.,correction_angle=-1.;
 std::string map_frame,state="WAITING_FOR_SEED",odom_frame;double input_timeout=2.,overlap_gate=.65,overlap_distance=.3,max_correction=1.,max_angle=.25,last_overlap=0.;
 static Eigen::Matrix4d matrix(const geometry_msgs::msg::Pose&p){
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
  if(!q.coeffs().allFinite()||q.norm()<.5)throw std::runtime_error("Invalid quaternion");
  Eigen::Matrix4d T=Eigen::Matrix4d::Identity();T.block<3,3>(0,0)=q.normalized().toRotationMatrix();T.block<3,1>(0,3)=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);
  if(!T.allFinite())throw std::runtime_error("Nonfinite position");return T;
 }
 Pose posemsg(const Eigen::Matrix4d&T,const builtin_interfaces::msg::Time&stamp){Pose m;m.header.frame_id=map_frame;m.header.stamp=stamp;auto t=T.block<3,1>(0,3);Eigen::Quaterniond q(T.block<3,3>(0,0));m.pose.position.x=t.x();m.pose.position.y=t.y();m.pose.position.z=t.z();m.pose.orientation.w=q.w();m.pose.orientation.x=q.x();m.pose.orientation.y=q.y();m.pose.orientation.z=q.z();return m;}
 void report(){
  std_msgs::msg::String m;std::ostringstream s;
  double age=odom?std::chrono::duration<double>(Steady::now()-received).count():-1.;
  s<<"{\"state\":\""<<state<<"\",\"initialized\":"<<(initialized?"true":"false")<<",\"alignment_id\":"<<alignment_id<<",\"seed_id\":"<<seed_id<<",\"failures\":"<<failures<<",\"input_age_seconds\":"<<age<<",\"overlap\":"<<last_overlap<<"}";
  auto payload=s.str();payload.pop_back();
  std::ostringstream details;details<<",\"reason\":\""<<reason<<"\",\"rough_score_m2\":"<<(std::isfinite(rough_score)?rough_score:-1.)
    <<",\"refine_score_m2\":"<<(std::isfinite(refine_score)?refine_score:-1.)
    <<",\"correction_translation_m\":"<<correction_translation<<",\"correction_angle_rad\":"<<correction_angle
    <<",\"awaiting_seed\":"<<(awaiting_seed?"true":"false")
    <<",\"recovery_confirmations\":"<<recovery_confirmations
    <<",\"recovery_verified\":"<<(recovery_verified?"true":"false")<<"}";
  m.data=payload+details.str();health->publish(m);
  const auto now = Steady::now();
  const bool state_changed = state != last_logged_state;
  const bool tracking_summary = state == "TRACKING" && now - last_status_log >= std::chrono::seconds(5);
  if (state_changed || tracking_summary) {
   RCLCPP_INFO(get_logger(), "Local tracking status: %s", m.data.c_str());
   last_logged_state = state;
   last_status_log = now;
  }
 }
 void publish(){if(!initialized||!odom||awaiting_seed||state!="TRACKING"||!input_fresh())return;
  auto m=posemsg(offset*matrix(odom->pose.pose),odom->header.stamp);poses->publish(m);
  auto o=posemsg(offset,odom->header.stamp);offsets->publish(o);
  if(publish_tf){geometry_msgs::msg::TransformStamped t;t.header=o.header;t.child_frame_id=odom->header.frame_id;t.transform.translation.x=o.pose.position.x;t.transform.translation.y=o.pose.position.y;t.transform.translation.z=o.pose.position.z;t.transform.rotation=o.pose.orientation;tf->sendTransform(t);}
 }
public:
 Tracking():Node("localizer_tracking"){
  map_frame=declare_parameter("map_frame",std::string("map"));publish_tf=declare_parameter("publish_tf",true);
  input_timeout=declare_parameter("input_timeout",2.0);limit=declare_parameter("failure_limit",3);overlap_gate=declare_parameter("min_overlap",.65);overlap_distance=declare_parameter("overlap_distance",.3);
  max_correction=declare_parameter("max_correction_translation",1.);max_angle=declare_parameter("max_correction_angle",.25);
  bounded_reacquisition=declare_parameter("enable_bounded_reacquisition",false);
  recovery_needed=declare_parameter("recovery_confirmations_required",3);
  recovery_max_translation=declare_parameter("recovery_max_translation",.25);
  recovery_max_angle=declare_parameter("recovery_max_angle",.035);
  recovery_max_gap=declare_parameter("recovery_max_gap_s",2.);
  if(bounded_reacquisition&&(recovery_needed<3||
     !std::isfinite(recovery_max_translation)||recovery_max_translation<=0||recovery_max_translation>max_correction||
     !std::isfinite(recovery_max_angle)||recovery_max_angle<=0||recovery_max_angle>max_angle||
     !std::isfinite(recovery_max_gap)||recovery_max_gap<=0))
   throw std::runtime_error("Invalid bounded reacquisition parameters");
  double hz=declare_parameter("update_hz",2.0);
  if(hz<=0||input_timeout<=0||limit<1||overlap_distance<=0||overlap_gate<0||overlap_gate>1)throw std::runtime_error("Invalid tracking parameters");
  ICPConfig cfg;cfg.rough_scan_resolution=declare_parameter("rough_scan_resolution",.5);cfg.rough_map_resolution=declare_parameter("rough_map_resolution",.5);cfg.rough_max_iteration=declare_parameter("rough_max_iteration",10);cfg.rough_score_thresh=declare_parameter("rough_score_thresh",.2);
  cfg.refine_scan_resolution=declare_parameter("refine_scan_resolution",.2);cfg.refine_map_resolution=declare_parameter("refine_map_resolution",.2);cfg.refine_max_iteration=declare_parameter("refine_max_iteration",20);cfg.refine_score_thresh=declare_parameter("refine_score_thresh",.1);
  icp=std::make_shared<ICPLocalizer>(cfg);
  if(!icp->loadMap(declare_parameter("map_pcd",std::string("")))||icp->refineMap()->empty())throw std::runtime_error("Cannot load nonempty reference map");tree.setInputCloud(icp->refineMap());
  auto qos=rclcpp::QoS(1).transient_local();health=create_publisher<std_msgs::msg::String>("/localization/status",qos);poses=create_publisher<Pose>("/localization/current_pose",10);offsets=create_publisher<Pose>("/localization/map_to_odom",10);matched_poses=create_publisher<Pose>("/localization/matched_sensor_pose",10);tf=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  seeds=create_subscription<Pose>("/localization/initial_offset",10,[this](Pose::ConstSharedPtr m){
   if(m->header.frame_id!=map_frame){RCLCPP_ERROR(get_logger(),"Seed frame differs from map_frame");return;}
   try{offset=matrix(m->pose);}catch(const std::exception&e){RCLCPP_ERROR(get_logger(),"%s",e.what());return;}
   initialized=true;awaiting_seed=false;clear_recovery();++seed_id;++generation;last_alignment={};rough_score=refine_score=-1.;failures=0;state="INITIALIZING";reason="seed_received";last_overlap=0.;correction_translation=-1.;correction_angle=-1.;last_aligned=-1;report();
  });
  resets=create_subscription<std_msgs::msg::Empty>("/localization/reset",10,[this](std_msgs::msg::Empty::ConstSharedPtr){initialized=false;awaiting_seed=true;clear_recovery();last_alignment={};++generation;state="WAITING_FOR_SEED";reason="manual_reset";failures=0;report();});
  auto q=rclcpp::QoS(2).reliable().get_rmw_qos_profile();clouds.subscribe(this,declare_parameter("cloud_topic",std::string("/btc/body_cloud")),q);odoms.subscribe(this,declare_parameter("odom_topic",std::string("/btc/odom")),q);
  sync=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(5),clouds,odoms);
  sync->registerCallback(std::bind(&Tracking::on_pair,this,std::placeholders::_1,std::placeholders::_2));
  timer=create_wall_timer(std::chrono::duration<double>(1./hz),[this]{start_alignment();});
  heartbeat=create_wall_timer(std::chrono::milliseconds(200),[this]{update_status();});report();
 }
 ~Tracking() override {if(pending.valid())pending.wait();}
 void on_pair(Scan::ConstSharedPtr c,Odom::ConstSharedPtr o){
   auto dt=(rclcpp::Time(c->header.stamp)-rclcpp::Time(o->header.stamp)).seconds();if(std::abs(dt)>.002)return;
   int64_t stamp=rclcpp::Time(o->header.stamp).nanoseconds();
   if((last_stamp>=0&&stamp<last_stamp)||(!odom_frame.empty()&&odom_frame!=o->header.frame_id)){initialized=false;awaiting_seed=true;clear_recovery();last_alignment={};++generation;state="WAITING_FOR_SEED";reason="odometry_reset";last_aligned=-1;report();}
   mark_stale_input();
   bool advanced=stamp!=last_stamp;last_stamp=stamp;odom_frame=o->header.frame_id;scan=c;odom=o;if(advanced)received=Steady::now();
   try{publish();}catch(const std::exception&e){RCLCPP_WARN(get_logger(),"%s",e.what());}
 }
 bool input_fresh() const {
  return scan && odom && std::chrono::duration<double>(Steady::now()-received).count()<=input_timeout;
 }
 void clear_recovery(){
  recovery_confirmations=0;
  recovery_stamp=-1;
  recovery_verified=false;
 }
 void mark_stale_input(){
  if(initialized&&odom&&!input_fresh()&&state!="STALE"){
   state="STALE";reason="input_timeout";awaiting_seed=true;clear_recovery();last_alignment={};++generation;
  }
 }
 bool can_reacquire() const {
  return bounded_reacquisition&&awaiting_seed&&state=="LOST"&&last_alignment!=Steady::time_point{};
 }
 void start_alignment(){
  if(!initialized||(awaiting_seed&&!can_reacquire())||!input_fresh()||pending.valid())return;
  const auto stamp=rclcpp::Time(odom->header.stamp).nanoseconds();
  if(stamp==last_aligned)return;
  last_aligned=stamp;
  pending_generation=generation;
  pending_received=received;
  pending=std::async(std::launch::async,[this,cloud=scan,pose=odom,initial=offset]{
   return align(cloud,pose,initial);
  });
 }
 Alignment align(const Scan::ConstSharedPtr &scan_msg,const Odom::ConstSharedPtr &odom_msg,
                 const Eigen::Matrix4d &initial){
  Alignment out;
  CloudType::Ptr cloud(new CloudType);pcl::fromROSMsg(*scan_msg,*cloud);
  if(cloud->size()<30){out.rejection="too_few_points";return out;}
  const auto local=matrix(odom_msg->pose.pose);
  out.local_pose=local;
  const Eigen::Matrix4d predicted=initial*local;M4F guess=predicted.cast<float>();icp->setInput(cloud);
  const bool accepted=icp->align(guess);
  const auto &diag=icp->diagnostics();out.rough=diag.rough_score;out.refine=diag.refine_score;
  if(!accepted){out.rejection=diag.reason;return out;}
  const auto result=guess.cast<double>().eval();
  if(!result.allFinite()){
   out.rejection="nonfinite_alignment";return out;
  }
  const auto delta=(predicted.inverse()*result).eval();
  size_t valid=0,close=0;std::vector<int>idx(1);std::vector<float>d(1);size_t stride=std::max(size_t(1),cloud->size()/15000);
  for(size_t i=0;i<cloud->size();i+=stride){auto&p=cloud->points[i];if(!pcl::isFinite(p))continue;++valid;Eigen::Vector4d v=result*Eigen::Vector4d(p.x,p.y,p.z,1);PointType q;q.x=v.x();q.y=v.y();q.z=v.z();if(tree.nearestKSearch(q,1,idx,d)>0&&d[0]<overlap_distance*overlap_distance)++close;}
  out.overlap=valid?double(close)/valid:0.;
  out.translation=delta.block<3,1>(0,3).norm();
  out.angle=Eigen::AngleAxisd(delta.block<3,3>(0,0)).angle();
  if(!std::isfinite(out.translation)||!std::isfinite(out.angle))
   out.rejection="nonfinite_alignment";
  else if(out.overlap<overlap_gate)out.rejection="overlap_rejected";
  else if(out.translation>max_correction)out.rejection="translation_correction_rejected";
  else if(out.angle>max_angle)out.rejection="rotation_correction_rejected";
  else {
   out.offset=result*local.inverse();
   out.matched_sensor_pose=result;
   out.sample_stamp=odom_msg->header.stamp;
  }
  return out;
 }
 bool confirm_recovery(const Alignment &out){
  const auto stamp=rclcpp::Time(out.sample_stamp).nanoseconds();
  if(recovery_confirmations>0){
   const double gap=double(stamp-recovery_stamp)*1e-9;
   const Eigen::Matrix4d previous=recovery_candidate*out.local_pose;
   const auto spread=(previous.inverse()*out.matched_sensor_pose).eval();
   if(gap<=0||gap>recovery_max_gap||spread.block<3,1>(0,3).norm()>recovery_max_translation||
      Eigen::AngleAxisd(spread.block<3,3>(0,0)).angle()>recovery_max_angle){
    recovery_confirmations=0;
   }
  }
  recovery_stamp=stamp;
  recovery_candidate=out.offset;
  if(++recovery_confirmations<recovery_needed){
   reason="confirming_bounded_reacquisition";
   return false;
  }
  clear_recovery();
  awaiting_seed=false;
  recovery_verified=true;
  return true;
 }
 void update_status(){
  const bool fresh=input_fresh();
  mark_stale_input();
  if(pending.valid()&&pending.wait_for(std::chrono::seconds(0))==std::future_status::ready){
   Alignment out;
   try{out=pending.get();}catch(const std::exception &e){
    RCLCPP_WARN(get_logger(),"Local alignment failed: %s",e.what());out.rejection="alignment_exception";
   }
   const bool reacquiring=can_reacquire();
   if(initialized&&(!awaiting_seed||reacquiring)&&fresh&&pending_generation==generation){
    ++alignment_id;last_overlap=out.overlap;rough_score=out.rough;refine_score=out.refine;
    correction_translation=out.translation;correction_angle=out.angle;
    if(std::chrono::duration<double>(Steady::now()-pending_received).count()>input_timeout)
     out.rejection="alignment_sample_timeout";
    if(reacquiring&&out.rejection.empty()&&
       (out.translation>recovery_max_translation||out.angle>recovery_max_angle)){
     out.rejection="recovery_outside_trusted_reference";
    }
    if(!out.rejection.empty()){
     clear_recovery();
     reason=out.rejection;
     RCLCPP_WARN(get_logger(),"Local alignment rejected: %s rough_mse=%.6f refine_mse=%.6f overlap=%.3f correction_m=%.3f correction_rad=%.3f",
                 reason.c_str(),rough_score,refine_score,last_overlap,correction_translation,correction_angle);
     if(failures<limit)++failures;
     awaiting_seed=reacquiring||failures>=limit;
     state=awaiting_seed?"LOST":"DEGRADED";
    }else if(!reacquiring||confirm_recovery(out)){
     offset=out.offset;last_alignment=Steady::now();failures=0;state="TRACKING";
     reason=reacquiring?"bounded_reacquisition_verified":"accepted";
     publish();
     matched_poses->publish(posemsg(out.matched_sensor_pose,out.sample_stamp));
    }
   }
  }
  if(initialized&&!awaiting_seed&&last_alignment!=Steady::time_point{}&&
     std::chrono::duration<double>(Steady::now()-last_alignment).count()>input_timeout){
   state="LOST";reason="alignment_timeout";awaiting_seed=true;clear_recovery();++generation;
  }
  report();
 }
};
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Tracking>());}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}rclcpp::shutdown();}
