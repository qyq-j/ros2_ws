#include <chrono>
#include <cmath>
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
 rclcpp::Publisher<Pose>::SharedPtr poses,offsets;
 std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
 rclcpp::TimerBase::SharedPtr timer;
 Scan::ConstSharedPtr scan;Odom::ConstSharedPtr odom;
 Eigen::Matrix4d offset=Eigen::Matrix4d::Identity();
 bool initialized=false,publish_tf=true,awaiting_seed=false;int failures=0,limit=3;uint64_t alignment_id=0,seed_id=0;
 int64_t last_aligned=-1,last_stamp=-1;Steady::time_point received=Steady::now();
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
  m.data=s.str();health->publish(m);
 }
 void publish(){if(!initialized||!odom)return;
  auto m=posemsg(offset*matrix(odom->pose.pose),odom->header.stamp);poses->publish(m);
  auto o=posemsg(offset,odom->header.stamp);offsets->publish(o);
  if(publish_tf){geometry_msgs::msg::TransformStamped t;t.header=o.header;t.child_frame_id=odom->header.frame_id;t.transform.translation.x=o.pose.position.x;t.transform.translation.y=o.pose.position.y;t.transform.translation.z=o.pose.position.z;t.transform.rotation=o.pose.orientation;tf->sendTransform(t);}
 }
public:
 Tracking():Node("localizer_tracking"){
  map_frame=declare_parameter("map_frame",std::string("map"));publish_tf=declare_parameter("publish_tf",true);
  input_timeout=declare_parameter("input_timeout",2.0);limit=declare_parameter("failure_limit",3);overlap_gate=declare_parameter("min_overlap",.65);overlap_distance=declare_parameter("overlap_distance",.3);
  max_correction=declare_parameter("max_correction_translation",1.);max_angle=declare_parameter("max_correction_angle",.25);
  double hz=declare_parameter("update_hz",2.0);
  if(hz<=0||input_timeout<=0||limit<1||overlap_distance<=0||overlap_gate<0||overlap_gate>1)throw std::runtime_error("Invalid tracking parameters");
  ICPConfig cfg;cfg.rough_scan_resolution=declare_parameter("rough_scan_resolution",.5);cfg.rough_map_resolution=declare_parameter("rough_map_resolution",.5);cfg.rough_max_iteration=declare_parameter("rough_max_iteration",10);cfg.rough_score_thresh=declare_parameter("rough_score_thresh",.2);
  cfg.refine_scan_resolution=declare_parameter("refine_scan_resolution",.2);cfg.refine_map_resolution=declare_parameter("refine_map_resolution",.2);cfg.refine_max_iteration=declare_parameter("refine_max_iteration",20);cfg.refine_score_thresh=declare_parameter("refine_score_thresh",.1);
  icp=std::make_shared<ICPLocalizer>(cfg);
  if(!icp->loadMap(declare_parameter("map_pcd",std::string("")))||icp->refineMap()->empty())throw std::runtime_error("Cannot load nonempty reference map");tree.setInputCloud(icp->refineMap());
  auto qos=rclcpp::QoS(1).transient_local();health=create_publisher<std_msgs::msg::String>("/localization/status",qos);poses=create_publisher<Pose>("/localization/current_pose",10);offsets=create_publisher<Pose>("/localization/map_to_odom",10);tf=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  seeds=create_subscription<Pose>("/localization/initial_offset",10,[this](Pose::ConstSharedPtr m){
   if(m->header.frame_id!=map_frame){RCLCPP_ERROR(get_logger(),"Seed frame differs from map_frame");return;}
   try{offset=matrix(m->pose);}catch(const std::exception&e){RCLCPP_ERROR(get_logger(),"%s",e.what());return;}
   initialized=true;awaiting_seed=false;++seed_id;failures=0;state="INITIALIZING";last_aligned=-1;report();
  });
  resets=create_subscription<std_msgs::msg::Empty>("/localization/reset",10,[this](std_msgs::msg::Empty::ConstSharedPtr){initialized=false;state="WAITING_FOR_SEED";failures=0;report();});
  auto q=rclcpp::QoS(2).reliable().get_rmw_qos_profile();clouds.subscribe(this,declare_parameter("cloud_topic",std::string("/btc/body_cloud")),q);odoms.subscribe(this,declare_parameter("odom_topic",std::string("/btc/odom")),q);
  sync=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(5),clouds,odoms);
  sync->registerCallback(std::bind(&Tracking::on_pair,this,std::placeholders::_1,std::placeholders::_2));
  timer=create_wall_timer(std::chrono::duration<double>(1./hz),[this]{tick();});report();
 }
 void on_pair(Scan::ConstSharedPtr c,Odom::ConstSharedPtr o){
   auto dt=(rclcpp::Time(c->header.stamp)-rclcpp::Time(o->header.stamp)).seconds();if(std::abs(dt)>.002)return;
   int64_t stamp=rclcpp::Time(o->header.stamp).nanoseconds();
   if((last_stamp>=0&&stamp<last_stamp)||(!odom_frame.empty()&&odom_frame!=o->header.frame_id)){initialized=false;state="WAITING_FOR_SEED";last_aligned=-1;report();}
   bool advanced=stamp!=last_stamp;last_stamp=stamp;odom_frame=o->header.frame_id;scan=c;odom=o;if(advanced)received=Steady::now();
   try{publish();}catch(const std::exception&e){RCLCPP_WARN(get_logger(),"%s",e.what());}
 }
 void tick(){
  if(!scan||!odom||std::chrono::duration<double>(Steady::now()-received).count()>input_timeout){state=initialized?"STALE":"WAITING_FOR_SEED";if(initialized)awaiting_seed=true;report();return;}
  if(!initialized){state="WAITING_FOR_SEED";report();return;}
  if(awaiting_seed){report();return;}
  auto stamp=rclcpp::Time(odom->header.stamp).nanoseconds();if(stamp==last_aligned){report();return;}last_aligned=stamp;++alignment_id;
  CloudType::Ptr cloud(new CloudType);pcl::fromROSMsg(*scan,*cloud);if(cloud->size()<30){fail();return;}
  auto local=matrix(odom->pose.pose);Eigen::Matrix4d predicted=offset*local;M4F guess=predicted.cast<float>();icp->setInput(cloud);
  if(!icp->align(guess)){fail();return;}
  auto result=guess.cast<double>().eval();auto delta=(predicted.inverse()*result).eval();
  size_t valid=0,close=0;std::vector<int>idx(1);std::vector<float>d(1);size_t stride=std::max(size_t(1),cloud->size()/15000);
  for(size_t i=0;i<cloud->size();i+=stride){auto&p=cloud->points[i];if(!pcl::isFinite(p))continue;++valid;Eigen::Vector4d v=result*Eigen::Vector4d(p.x,p.y,p.z,1);PointType q;q.x=v.x();q.y=v.y();q.z=v.z();if(tree.nearestKSearch(q,1,idx,d)>0&&d[0]<overlap_distance*overlap_distance)++close;}
  last_overlap=valid?double(close)/valid:0.;
  if(last_overlap<overlap_gate||delta.block<3,1>(0,3).norm()>max_correction||Eigen::AngleAxisd(delta.block<3,3>(0,0)).angle()>max_angle){fail();return;}
  offset=result*local.inverse();failures=0;state="TRACKING";publish();report();
 }
 void fail(){++failures;state=failures>=limit?"LOST":"DEGRADED";if(failures>=limit)awaiting_seed=true;report();}
};
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Tracking>());}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}rclcpp::shutdown();}
