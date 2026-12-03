#define MANUAL_COLLISION_ASSIST_TEST
#include "../src/manual_collision_assist.cpp"
#include <cassert>
#include <thread>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"px4_namespace","manual_test"},{"cloud_topic","/manual_test/raw_cloud"},
                              {"odometry_topic","/manual_test/odom"},
                              {"diagnostic_clearance_m",1.5},{"diagnostic_release_hysteresis_m",.2}});
  auto node=std::make_shared<ManualCollisionAssist>(options);
  auto peer=std::make_shared<rclcpp::Node>("manual_collision_test_peer");
  rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);executor.add_node(peer);
  auto spin=[&](double duration) {const auto end=std::chrono::steady_clock::now()+std::chrono::duration<double>(duration);
    while(std::chrono::steady_clock::now()<end){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(2));}};
  auto cloud_pub=peer->create_publisher<sensor_msgs::msg::PointCloud2>("/manual_test/raw_cloud",rclcpp::QoS(1).reliable());
  auto odom_pub=peer->create_publisher<nav_msgs::msg::Odometry>("/manual_test/odom",rclcpp::QoS(10).reliable());
  auto clock_pub=peer->create_publisher<rosgraph_msgs::msg::Clock>("/clock",10);
  std::optional<int64_t> simulation_ns;
  auto manual_pub=peer->create_publisher<px4_msgs::msg::ManualControlSetpoint>("/manual_test/fmu/out/manual_control_setpoint",rclcpp::QoS(1).reliable());
  auto constraints_pub=peer->create_publisher<px4_msgs::msg::CollisionConstraints>("/manual_test/fmu/out/collision_constraints",rclcpp::QoS(1).reliable());
  auto vehicle_pub=peer->create_publisher<px4_msgs::msg::VehicleStatus>("/manual_test/fmu/out/vehicle_status_v1",rclcpp::QoS(1).reliable());
  uint8_t simulated_nav_state=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
  std::vector<px4_msgs::msg::ObstacleDistance> output;
  auto output_sub=peer->create_subscription<px4_msgs::msg::ObstacleDistance>("/manual_test/fmu/in/obstacle_distance",rclcpp::SensorDataQoS(),
    [&](px4_msgs::msg::ObstacleDistance::ConstSharedPtr msg){output.push_back(*msg);});
  nlohmann::json status;
  visualization_msgs::msg::MarkerArray markers;
  auto status_sub=peer->create_subscription<std_msgs::msg::String>("/manual_collision_assist/status",rclcpp::QoS(1).reliable().transient_local(),
    [&](std_msgs::msg::String::ConstSharedPtr msg){status=nlohmann::json::parse(msg->data);});
  auto marker_sub=peer->create_subscription<visualization_msgs::msg::MarkerArray>("/manual_collision_assist/markers",rclcpp::QoS(1).reliable().transient_local(),
    [&](visualization_msgs::msg::MarkerArray::ConstSharedPtr msg){markers=*msg;});
  auto assessment=[&](const std::string &value){return status.is_object() && status.value("direction_assessment",std::string())==value;};
  // vehicle_status and point clouds travel on independent DDS topics. Never
  // assume publication order between them or synchronization with the 200ms
  // status timer. Wait for the node to acknowledge the requested nav_state
  // before asserting that a fresh scan is forwarded or suppressed.
  auto await_mode=[&](uint8_t nav_state,bool enabled) {
    bool observed=false;
    for(int attempt=0;attempt<40;++attempt) {
      px4_msgs::msg::VehicleStatus vehicle;vehicle.nav_state=nav_state;
      vehicle_pub->publish(vehicle);
      spin(.05);
      if(status.is_object() &&
         status.value("vehicle_status_fresh",false) &&
         status.value("nav_state",-1)==int(nav_state) &&
         status.value("position_mode",false)==enabled &&
         status.value("assist_output_enabled",!enabled)==enabled) {
        observed=true;break;
      }
    }
    assert(observed && "PX4 nav_state not reflected in manual assist diagnostic");
  };
  spin(.5);
  const auto mount=mo::mounting({.08,0.,.08,0.,.122173048,0.});
  auto send=[&](int invalid=0,double forward=1.,double rightward=0.,double speed=0.,bool invalid_feedback=false) {
    const auto stamp=simulation_ns?rclcpp::Time((*simulation_ns+=100000000LL),RCL_ROS_TIME):peer->now();
    if(simulation_ns){rosgraph_msgs::msg::Clock tick;tick.clock=stamp;clock_pub->publish(tick);}
    nav_msgs::msg::Odometry odom;odom.header.frame_id="odom";odom.child_frame_id="base_link";odom.pose.pose.orientation.w=1.;
    odom.twist.twist.linear.x=speed;
    odom.header.stamp=stamp-rclcpp::Duration::from_seconds(.01);odom_pub->publish(odom);
    odom.header.stamp=stamp+rclcpp::Duration::from_seconds(.01);odom_pub->publish(odom);
    sensor_msgs::msg::PointCloud2 cloud;cloud.header.frame_id="mid360s";cloud.header.stamp=stamp;
    std::vector<Eigen::Vector3d> points{{1.2,0.,0.},{-5.,0.,0.},{2.,0.,1.}};
    for(int degrees=78;degrees<=102;++degrees) {
      const double a=degrees*mo::pi/180;points.emplace_back(4*std::cos(a),4*std::sin(a),0.);
    }
    sensor_msgs::PointCloud2Modifier modifier(cloud);modifier.setPointCloud2FieldsByString(1,"xyz");modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
    const auto level=mo::levelFrdFromFlu(Eigen::Quaterniond::Identity());
    for(const auto &p:points) {
      const auto sensor=mount.inverse()*(level.transpose()*p);*x=sensor.x();*y=sensor.y();*z=sensor.z();++x;++y;++z;
    }
    if(invalid==1)cloud.header.frame_id="odom";
    if(invalid==2)cloud.fields[0].offset=cloud.point_step+4;
    if(invalid==3){cloud.header.stamp=stamp-rclcpp::Duration::from_seconds(1.);}
    if(invalid==4){modifier.resize(0);}
    px4_msgs::msg::VehicleStatus vehicle;
    vehicle.nav_state=simulated_nav_state; vehicle_pub->publish(vehicle);
    cloud_pub->publish(cloud);
    px4_msgs::msg::ManualControlSetpoint manual;manual.valid=true;manual.pitch=forward;manual.roll=rightward;manual_pub->publish(manual);
    px4_msgs::msg::CollisionConstraints constraints;constraints.original_setpoint={4.f,0.f};
    constraints.adapted_setpoint=invalid_feedback ? std::array<float,2>{NAN,NAN} : std::array<float,2>{0.f,0.f};
    constraints_pub->publish(constraints);
    spin(.08);
  };
  // During OFFBOARD and with stale/absent mode reports the publisher must be
  // completely silent even with fresh LiDAR and odometry.
  simulated_nav_state=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  await_mode(simulated_nav_state,false);
  for (int i=0;i<4;++i) send();
  assert(output.empty());
  simulated_nav_state=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
  await_mode(simulated_nav_state,true);
  // DDS discovery and the 200 ms status timer are asynchronous. Keep a real
  // input stream alive while waiting for its observed result, rather than
  // assuming that a fixed sleep lands after a particular timer callback.
  for(int attempt=0;attempt<30 && output.empty();++attempt)send();
  assert(!output.empty());
  const auto &data=output.back();
  assert(status.value("assist_policy",std::string()) == "POSITION_ONLY");
  assert(status.value("assist_output_enabled",false));
  assert(data.frame==data.MAV_FRAME_BODY_FRD && data.increment==5 && data.angle_offset==0);
  assert(data.min_distance==20 && data.max_distance==3000 && data.distances[0]>=119 && data.distances[0]<=120);
  assert(data.distances[18]>=399 && data.distances[18]<=400 && data.distances[9]==UINT16_MAX);
  assert(std::abs(int64_t(data.timestamp)-peer->now().nanoseconds()/1000)<300000); // DDS Agent epoch, not boot or scan-clock.
  for(int attempt=0;attempt<30 && !assessment("OBSTACLE_IN_REQUESTED_DIRECTION");++attempt)send();
  assert(status["direction_assessment"]=="OBSTACLE_IN_REQUESTED_DIRECTION");
  assert(status["native_feedback_fresh"]==true && status["native_setpoint_modified"]==true);
  assert(status["native_feedback_valid"]==true && status["native_feedback_state"]=="CONSTRAINING");
  assert(status["vertical_avoidance"]==false);
  auto anticipation=node->set_parameters_atomically({rclcpp::Parameter("diagnostic_clearance_m",.6),rclcpp::Parameter("diagnostic_preview_s",.6)});
  assert(anticipation.successful);
  for(int attempt=0;attempt<30&&status.value("early_warning_state",std::string())!="EARLY_WARNING";++attempt)send();
  assert(status["early_warning"]==true&&status["early_warning_state"]=="EARLY_WARNING");
  assert(status["direction_assessment"]=="UNKNOWN_DIRECTION"); // Sparse XYZ remains unknown outside the measured ray.
  assert(status["early_warning_distance_m"].get<double>()>2.8);
  assert(status["bridge_wait_ms"].get<double>()>=0&&status["bridge_processing_ms"].get<double>()>=0);
  assert(status["acquisition_to_publish_s"].get<double>()>=0);
  assert(output.back().distances[0]>=119&&output.back().distances[0]<=120);
  anticipation=node->set_parameters_atomically({rclcpp::Parameter("diagnostic_clearance_m",1.5),rclcpp::Parameter("diagnostic_preview_s",0.)});
  assert(anticipation.successful);
  for(int attempt=0;attempt<30 && !assessment("CLEAR_WITHIN_OBSERVED_RANGE");++attempt)send(0,0.,1.);
  assert(status["direction_assessment"]=="CLEAR_WITHIN_OBSERVED_RANGE");
  assert(status["direction_coverage_ratio"]==1.);
  // Real incident: 72 observed clear directions but native adapted command
  // was NaN. Never label nonfinite native feedback as healthy/active.
  for(int attempt=0;attempt<30 && status.value("native_feedback_state",std::string())!="INVALID_NONFINITE_SETPOINT";++attempt)
    send(0,0.,1.,0.,true);
  assert(status["direction_assessment"]=="CLEAR_WITHIN_OBSERVED_RANGE");
  assert(status["native_feedback_fresh"]==true && status["native_feedback_valid"]==false);
  assert(status["native_invalid_feedback_messages"].get<size_t>()>0);
  assert(status["native_adapted_setpoint"][0].is_null());
  bool visible_fault=false;
  for(const auto &marker:markers.markers)
    visible_fault |= marker.text.find("INVALID_NONFINITE_SETPOINT")!=std::string::npos && marker.color.r==1.f && marker.color.g==0.f;
  assert(visible_fault);
  for(int attempt=0;attempt<30 && !status.value("native_feedback_valid",false);++attempt)send(0,0.,1.);
  assert(status["native_feedback_valid"]==true && status["native_feedback_state"]=="CONSTRAINING");
  assert(!markers.markers.empty());
  for(const auto &marker:markers.markers) assert(marker.header.frame_id=="base_link");
  assert(status["px4_parameters_verified"]==false);
  // Rejected batches must neither update the ROS parameter server nor cached thresholds.
  auto result=node->set_parameters_atomically({rclcpp::Parameter("diagnostic_clearance_m",5.),rclcpp::Parameter("diagnostic_deceleration_mps2",-1.)});
  assert(!result.successful && node->get_parameter("diagnostic_clearance_m").as_double()==1.5);
  const auto original_distances=output.back().distances;
  result=node->set_parameters_atomically({rclcpp::Parameter("diagnostic_clearance_m",5.)});assert(result.successful);
  for(int attempt=0;attempt<30 && !assessment("OBSTACLE_IN_REQUESTED_DIRECTION");++attempt)send(0,0.,1.);
  assert(assessment("OBSTACLE_IN_REQUESTED_DIRECTION"));
  assert(output.back().distances==original_distances); // Diagnostic hot updates do not rewrite measurements or PX4 parameters.
  result=node->set_parameters_atomically({rclcpp::Parameter("range_max_m",25.)});assert(!result.successful);
  result=node->set_parameters_atomically({rclcpp::Parameter("diagnostic_clearance_m",.3)});assert(result.successful);
  for(int attempt=0;attempt<30 && (!status.value("clearance_below_body_radius",false) || status.value("motion_assessment",std::string())!="OBSTACLE_IN_REQUESTED_DIRECTION");++attempt)send(0,0.,0.,2.);
  assert(status["clearance_below_body_radius"]==true && status["effective_diagnostic_clearance_m"]==.4);
  assert(status["direction_assessment"]=="NO_HORIZONTAL_REQUEST");
  assert(status["motion_assessment"]=="OBSTACLE_IN_REQUESTED_DIRECTION"); // Drift is checked with centred sticks.
  result=node->set_parameters_atomically({rclcpp::Parameter("diagnostic_clearance_m",1.5)});assert(result.successful);
  for(int attempt=0;attempt<30 && !assessment("CLEAR_WITHIN_OBSERVED_RANGE");++attempt)send(0,0.,1.);
  assert(assessment("CLEAR_WITHIN_OBSERVED_RANGE"));
  // POSCTL -> OFFBOARD stops the obstacle input, including queued packets;
  // OFFBOARD -> POSCTL resumes only after a new, fresh scan.
  simulated_nav_state=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
  await_mode(simulated_nav_state,false);
  const auto offboard_count=output.size();
  const auto offboard_projections=status.at("projection_scans").get<uint64_t>();
  const auto offboard_dropped=status.at("standby_dropped_scans").get<uint64_t>();
  for (int i=0;i<6;++i) send();
  assert(output.size()==offboard_count);
  assert(!status.value("assist_output_enabled",true));
  assert(status.at("assist_runtime_state")=="STANDBY");
  assert(status.at("projection_scans").get<uint64_t>()==offboard_projections);
  assert(status.at("standby_dropped_scans").get<uint64_t>()>offboard_dropped);
  simulated_nav_state=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
  await_mode(simulated_nav_state,true);
  assert(status.at("assist_runtime_state")=="WAIT_FRESH_SCAN");
  spin(.10);assert(output.size()==offboard_count);
  for (int i=0;i<20 && output.size()==offboard_count;++i) send();
  assert(output.size()>offboard_count);
  assert(status.value("assist_output_enabled",false));
  for(int i=0;i<10 && status.at("assist_runtime_state")!="ACTIVE";++i)send();
  assert(status.at("assist_runtime_state")=="ACTIVE");
  assert(status.at("projection_scans").get<uint64_t>()>offboard_projections);
  // A missing PX4 vehicle_status must expire the Position permission even
  // when the last report said POSCTL. The bridge must never replay old scans.
  const auto before_status_timeout=output.size();
  spin(1.15);
  assert(output.size()==before_status_timeout);
  assert(!status.value("assist_output_enabled",true));
  assert(status.value("assist_disabled_reason",std::string())=="NOT_POSITION_OR_STALE_VEHICLE_STATUS");
  await_mode(simulated_nav_state,true);
  spin(.10);
  const auto count=output.size();spin(.55);assert(output.size()==count); // Never refresh stale observations with a timer heartbeat.
  assert(status["observations_fresh"]==false && status["native_feedback_fresh"]==false);
  assert(status["native_feedback_valid"]==false && status["native_feedback_state"]=="FEEDBACK_ABSENT");
  for(int invalid=1;invalid<=4;++invalid){send(invalid);assert(output.size()==count);}
  send();assert(output.size()==count+1); // Invalid inputs do not permanently break the next valid scan.
  auto conflicting=peer->create_publisher<px4_msgs::msg::ObstacleDistance>("/manual_test/fmu/in/obstacle_distance",rclcpp::QoS(1).reliable());
  spin(.15);send();assert(output.size()==count+1);
  // Gazebo reset must recover with fresh data in its new clock epoch.
  conflicting.reset();executor.remove_node(node);node.reset();
  options.append_parameter_override("use_sim_time",true);
  node=std::make_shared<ManualCollisionAssist>(options);executor.add_node(node);
  simulation_ns=100000000000LL;const auto before_clock=output.size();
  for(int i=0;i<15&&output.size()==before_clock;++i)send();
  assert(output.size()>before_clock);
  simulation_ns=2000000000LL;const auto before_reset=output.size();
  for(int i=0;i<15&&output.size()==before_reset;++i)send();
  assert(output.size()>before_reset);
  std::cout<<"PASS production horizontal bridge: encoding, coverage, reverse escape, hot parameters, stale data, conflicts and clock reset\n";
  executor.remove_node(node);executor.remove_node(peer);rclcpp::shutdown();
}
