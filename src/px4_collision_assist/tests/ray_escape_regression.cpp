#define MANUAL_COLLISION_ASSIST_TEST
#define GAZEBO_OBSTACLE_RAYS_TEST
#include "../src/manual_collision_assist.cpp"
#include "../src/gazebo_obstacle_rays.cpp"
#include <px4_collision_assist/gazebo_obstacle_rays.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cassert>
#include <thread>
#include <iostream>

// Optional real transport acceptance: launch a private CPU-ray gzserver,
// then invoke this binary with --gazebo-transport. No PX4/arming is involved.
void transportRegression(bool external=false) {
  std::shared_ptr<GazeboObstacleRays> rays;
  std::shared_ptr<ManualCollisionAssist> assist;
  rclcpp::NodeOptions options;options.parameter_overrides({{"px4_namespace","transport_test"},
    {"cloud_topic","/manual_collision_assist/ray_cloud"},{"odometry_topic","/ray_transport/odom"},
    {"use_ray_evidence",true},{"use_sim_time",true},{"position_mode_only",false}});
  if(!external) {
    assert(gazebo::transport::init("",0,5));gazebo::transport::run();
    rays=std::make_shared<GazeboObstacleRays>();assist=std::make_shared<ManualCollisionAssist>(options);
  }
  auto peer=std::make_shared<rclcpp::Node>("gazebo_transport_test_peer");
  auto clock=peer->create_publisher<rosgraph_msgs::msg::Clock>("/clock",10);
  auto odom=peer->create_publisher<nav_msgs::msg::Odometry>("/ray_transport/odom",10);
  size_t raw_count=0,count=0;px4_msgs::msg::ObstacleDistance last;
  nlohmann::json status;
  auto raw=peer->create_subscription<sensor_msgs::msg::PointCloud2>("/manual_collision_assist/ray_cloud",rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr message){
      ++raw_count;rosgraph_msgs::msg::Clock tick;tick.clock=message->header.stamp;clock->publish(tick);
      nav_msgs::msg::Odometry pose;pose.header.stamp=message->header.stamp;pose.header.frame_id="odom";
      pose.child_frame_id="base_link";pose.pose.pose.orientation.w=1.;odom->publish(pose);
    });
  auto output=peer->create_subscription<px4_msgs::msg::ObstacleDistance>("/transport_test/fmu/in/obstacle_distance",rclcpp::SensorDataQoS(),
    [&](px4_msgs::msg::ObstacleDistance::ConstSharedPtr message){last=*message;++count;});
  auto state=peer->create_subscription<std_msgs::msg::String>("/manual_collision_assist/status",rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::String::ConstSharedPtr message){status=nlohmann::json::parse(message->data);});
  rclcpp::executors::SingleThreadedExecutor executor;
  if(rays) executor.add_node(rays);
  if(assist) executor.add_node(assist);
  executor.add_node(peer);
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(25);
  while(count<12 && std::chrono::steady_clock::now()<deadline) {executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}
  std::cout<<"TRANSPORT raw="<<raw_count<<" output="<<count<<" status="<<status.dump()<<std::endl;
  assert(count>=12 && last.distances[0]<121 && last.distances[36]>2900 && last.distances[36]!=mo::unknown);
  assert(last.distances[18]>500 && last.distances[54]>500 && status["known_sectors"]==72);
  executor.remove_node(peer);
  if(assist) executor.remove_node(assist);
  if(rays) executor.remove_node(rays);
  rays.reset();if(!external) gazebo::transport::fini();
  std::cout<<"PASS real Gazebo transport -> explicit rays -> production native ObstacleDistance: front obstacle, 72 observed sectors and clear escape directions\n";
}

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  if(argc>1 && std::string(argv[1])=="--gazebo-transport") {transportRegression();rclcpp::shutdown();return 0;}
  if(argc>1 && std::string(argv[1])=="--gazebo-peer") {transportRegression(true);rclcpp::shutdown();return 0;}
  const auto mount=mo::mounting({.08,0.,.08,0.,.122173048,0.});
  auto makeScan=[&](bool wall) {
    gazebo::msgs::LaserScanStamped message;message.mutable_time()->set_sec(1);message.mutable_time()->set_nsec(0);
    auto *s=message.mutable_scan();s->set_count(360);s->set_vertical_count(64);
    s->set_range_min(.2);s->set_range_max(30.);
    s->set_angle_min(-mo::pi);s->set_angle_max(mo::pi);s->set_angle_step(2*mo::pi/359);
    s->set_vertical_angle_min(-.122173048);s->set_vertical_angle_max(.907571211);
    s->set_vertical_angle_step((s->vertical_angle_max()-s->vertical_angle_min())/63);
    for(int v=0;v<64;++v) for(int h=0;h<360;++h) {
      const double az=s->angle_min()+h*s->angle_step(),el=s->vertical_angle_min()+v*s->vertical_angle_step();
      const Eigen::Vector3d direction=mount.linear()*Eigen::Vector3d(std::cos(el)*std::cos(az),std::cos(el)*std::sin(az),std::sin(el));
      const double distance=(1.2-mount.translation().x())/direction.x();
      s->add_ranges(wall && distance>0 && distance<30 ? distance : INFINITY);
    }
    return message;
  };
  auto wall=makeScan(true),open=makeScan(false);
  // Lost/malformed scan metadata must never be relabelled as an open scene.
  bool rejected=false;auto bad=open;bad.mutable_scan()->mutable_ranges()->RemoveLast();
  try{mo::rayCloud(bad,"mid360s");}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  bad=open;bad.mutable_scan()->set_angle_step(2*mo::pi/180);rejected=false;
  try{mo::rayCloud(bad,"mid360s");}catch(const std::invalid_argument&){rejected=true;}assert(rejected);

  auto project=[&](const gazebo::msgs::LaserScanStamped &scan,const Eigen::Quaterniond &attitude) {
    const auto cloud=mo::rayCloud(scan,"mid360s");mo::Projection projection{mo::Config()};
    assert(cloud.point_step==16); // Keep XYZ aligned on every point, including ARM targets.
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
    sensor_msgs::PointCloud2ConstIterator<uint8_t> kind(cloud,"ray_return");
    for(size_t i=0;i<cloud.width;++i,++x,++y,++z,++kind)
      if(*kind==1 || *kind==2) projection.addRay({*x,*y,*z},*kind==1,mount,mo::levelFrdFromFlu(attitude));
    projection.finishRays();return projection;
  };
  auto p=project(wall,Eigen::Quaterniond::Identity());
  assert(p.known()==72 && p.rayObserved()==72);
  assert(p.distances[0]<121 && p.distances[36]>2900 && p.distances[18]>500 && p.distances[54]>500);
  p=project(open,Eigen::Quaterniond::Identity());assert(p.known()==72 && p.distances[0]>2900);
  bad=open;
  for(int v=0;v<64;++v) for(int h : {0,1,2,357,358,359}) bad.mutable_scan()->set_ranges(v*360+h,NAN);
  p=project(bad,Eigen::Quaterniond::Identity());assert(p.distances[36]==mo::unknown); // Missing back rays remain unknown.
  p=project(open,Eigen::Quaterniond(Eigen::AngleAxisd(mo::pi/2,Eigen::Vector3d::UnitX())));
  assert(p.known()<72); // A rolled sensor's physical blind interval is not fabricated as clear.

  auto peer=std::make_shared<rclcpp::Node>("ray_escape_test_peer");
  rclcpp::NodeOptions options;options.parameter_overrides({{"px4_namespace","ray_test"},{"cloud_topic","/ray_test/cloud"},
    {"odometry_topic","/ray_test/odom"},{"use_ray_evidence",true},{"position_mode_only",false},
    {"diagnostic_clearance_m",1.5},{"diagnostic_release_hysteresis_m",.2}});
  auto node=std::make_shared<ManualCollisionAssist>(options);
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);executor.add_node(node);
  auto spin=[&](double seconds){const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(seconds);
    while(std::chrono::steady_clock::now()<end){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}};
  auto clouds=peer->create_publisher<sensor_msgs::msg::PointCloud2>("/ray_test/cloud",rclcpp::QoS(1).reliable());
  auto odoms=peer->create_publisher<nav_msgs::msg::Odometry>("/ray_test/odom",rclcpp::QoS(10).reliable());
  std::vector<px4_msgs::msg::ObstacleDistance> outputs;
  auto subscriber=peer->create_subscription<px4_msgs::msg::ObstacleDistance>("/ray_test/fmu/in/obstacle_distance",rclcpp::SensorDataQoS(),
    [&](px4_msgs::msg::ObstacleDistance::ConstSharedPtr message){outputs.push_back(*message);});
  nlohmann::json status;
  auto status_sub=peer->create_subscription<std_msgs::msg::String>("/manual_collision_assist/status",rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::String::ConstSharedPtr message){status=nlohmann::json::parse(message->data);});
  auto rc=peer->create_publisher<px4_msgs::msg::ManualControlSetpoint>("/ray_test/fmu/out/manual_control_setpoint",rclcpp::QoS(1).reliable());
  auto send=[&](bool wall_present,double forward,bool missing_schema=false) {
    const auto stamp=peer->now();auto scan=wall_present ? wall : open;
    scan.mutable_time()->set_sec(stamp.nanoseconds()/1000000000LL);scan.mutable_time()->set_nsec(stamp.nanoseconds()%1000000000LL);
    auto cloud=mo::rayCloud(scan,"mid360s");
    if(missing_schema) cloud.fields.erase(std::remove_if(cloud.fields.begin(),cloud.fields.end(),
      [](const auto &field){return field.name=="ray_return";}),cloud.fields.end());
    nav_msgs::msg::Odometry odom;odom.header.frame_id="odom";odom.child_frame_id="base_link";odom.pose.pose.orientation.w=1;
    odom.header.stamp=stamp-rclcpp::Duration::from_seconds(.01);odoms->publish(odom);
    odom.header.stamp=stamp+rclcpp::Duration::from_seconds(.01);odoms->publish(odom);clouds->publish(cloud);
    px4_msgs::msg::ManualControlSetpoint manual;manual.valid=true;manual.pitch=forward;rc->publish(manual);spin(.08);
  };
  spin(.5);
  for(int i=0;i<30 && (outputs.empty() || status.value("direction_assessment",std::string())!="OBSTACLE_IN_REQUESTED_DIRECTION");++i)send(true,1);
  assert(!outputs.empty() && outputs.back().distances[0]<121 && outputs.back().distances[36]>2900);
  assert(status["direction_assessment"]=="OBSTACLE_IN_REQUESTED_DIRECTION");
  for(int i=0;i<30 && status.value("direction_assessment",std::string())!="CLEAR_WITHIN_OBSERVED_RANGE";++i)send(true,-1);
  assert(status["direction_assessment"]=="CLEAR_WITHIN_OBSERVED_RANGE" && status["direction_coverage_ratio"]==1.);
  assert(status["explicit_ray_evidence"]==true && status["ray_observed_sectors"]==72);
  send(false,1);assert(outputs.back().distances[0]>2900); // Removing an obstacle clears the old close reading immediately.
  const auto count=outputs.size();send(false,1,true);assert(outputs.size()==count); // No fallback to made-up clear rays.
  spin(.55);assert(outputs.size()==count && status["observations_fresh"]==false);
  std::cout<<"PASS actual Gazebo scan converter + production ROS bridge: front braking, rear/side escape, obstacle removal, missing rays, tilt and stale-data guards\n";
  executor.remove_node(node);executor.remove_node(peer);rclcpp::shutdown();
}
