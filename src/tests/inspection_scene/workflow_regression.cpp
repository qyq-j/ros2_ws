// Actual scene node, ROS services, PCD snapshot, point selection and relocalization.
#define INSPECTION_SCENE_REGRESSION
#include "../../px4_slam_cpp/src/mission/inspection_scene_node.cpp"
#include <pcl/io/pcd_io.h>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <cassert>
#include <thread>
#include <unistd.h>

namespace inspection_scene {
class SceneRegression {
public:
static void replay(const std::filesystem::path &scene,const std::filesystem::path &captures) {
    const auto root=std::filesystem::temp_directory_path()/("scene_sequence_"+std::to_string(getpid()));
    std::filesystem::create_directories(root/"versions");Json metadata;
    std::ifstream(scene/"scene.json")>>metadata;
    for(const auto &name:{std::filesystem::path("scene.json"),std::filesystem::path("mission.json"),std::filesystem::path(metadata.at("map_file").get<std::string>())})
        std::filesystem::copy_file(scene/name,root/name);
    rclcpp::NodeOptions options;options.parameter_overrides({{"scene_directory",root.string()},{"mode","inspection"},{"px4_namespace","sequence_fixture"}});
    auto node=std::make_shared<SceneNode>(options);node->timer_->cancel();
    node->have_status_=node->have_position_=node->localized_=node->armed_=true;
    node->have_execution_state_=node->execution_started_=true;node->execution_enabled_=false;
    node->verified_=std::chrono::steady_clock::now()-10s;
    for(int i=0;i<11&&node->mission_revision_==0;++i) {
        const auto path=captures/std::to_string(i);Json capture;std::ifstream(path/"capture.json")>>capture;
        if(i==0)for(int r=0;r<4;++r)for(int c=0;c<4;++c)node->scene_from_ego_.matrix()(r,c)=capture["scene_from_ego"][r][c];
        auto odom=std::make_shared<nav_msgs::msg::Odometry>();
        const Eigen::Vector3d center(capture["center"][0],capture["center"][1],capture["center"][2]);
        odom->pose.pose.position.x=center.x();odom->pose.pose.position.y=center.y();odom->pose.pose.position.z=center.z();node->odom_=odom;
        auto matched=recoverCloud(Store::readCloud(path/"source_ego.pcd"),node->scene_.map,node->scene_from_ego_,center);
        const auto now=std::chrono::steady_clock::now();node->odom_receipt_=node->position_receipt_=node->status_receipt_=now;
        node->job_epoch_=node->epoch_;node->job_center_=center;node->job_source_receipt_=now-3s;
        if(node->recovery_confirmations_)node->recovery_receipt_=now-6s;
        std::promise<Match> result;node->match_job_=result.get_future();result.set_value(matched);node->result();
        std::cout<<"SEQUENCE i="<<i<<" match="<<matched.reason<<" counter="<<node->recovery_confirmations_<<" revision="<<node->mission_revision_<<std::endl;
    }
    assert(node->mission_revision_==1&&!node->fatal_&&!node->mission_published_);
    node.reset();std::filesystem::remove_all(root);
    std::cout<<"PASS actual stopped-scan sequence reaches a new task revision despite three-second fit latency; source freshness and geometric gates remain active\n";
}
static void run() {
    const auto root=std::filesystem::temp_directory_path()/("scene_workflow_"+std::to_string(getpid()));
    std::filesystem::create_directories(root);const auto input=root/"backend.pcd";
    auto map=Cloud::Ptr(new Cloud);
    for(float a=-8;a<=8;a+=.25)for(float b=-8;b<=8;b+=.25)map->emplace_back(a,b,0);
    for(float a=-8;a<=8;a+=.25)for(float z=0;z<=7;z+=.25){map->emplace_back(8,a,z);map->emplace_back(a,8,z);}
    assert(pcl::io::savePCDFileBinary(input.string(),*map)==0);
    auto peer=std::make_shared<rclcpp::Node>("scene_fixture");
    auto clock=peer->create_publisher<rosgraph_msgs::msg::Clock>("/clock",rclcpp::QoS(10).best_effort());
    double simulation_time=500.;
    std::vector<double> scene_tf_stamps;
    auto tf_sub=peer->create_subscription<tf2_msgs::msg::TFMessage>("/tf",100,
        [&](tf2_msgs::msg::TFMessage::ConstSharedPtr m){for(const auto &t:m->transforms)if(t.child_frame_id=="inspection_map")
            scene_tf_stamps.push_back(t.header.stamp.sec+t.header.stamp.nanosec*1e-9);});
    auto backend=peer->create_service<std_srvs::srv::Trigger>("/fastlio/save_global_map",
        [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> r){r->success=true;});
    rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(peer);
    const auto spin=[&](){simulation_time+=.01;rosgraph_msgs::msg::Clock message;
        message.clock=rclcpp::Time(static_cast<int64_t>(simulation_time*1e9));clock->publish(message);
        executor.spin_some();std::this_thread::sleep_for(10ms);};
    const auto call=[&](const std::string &name) {
        auto client=peer->create_client<std_srvs::srv::Trigger>("/inspection_scene/"+name);
        const auto deadline=std::chrono::steady_clock::now()+5s;
        while(!client->service_is_ready()&&std::chrono::steady_clock::now()<deadline)spin();
        assert(client->service_is_ready());auto future=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        while(future.wait_for(0s)!=std::future_status::ready&&std::chrono::steady_clock::now()<deadline)spin();
        assert(future.wait_for(0s)==std::future_status::ready);return *future.get();
    };
    const auto options=[&](const char *mode) {
        rclcpp::NodeOptions result;result.parameter_overrides({{"scene_directory",(root/"site").string()},
            {"mode",mode},{"require_global_routes",std::string(mode)=="inspection"},{"backend_map_file",input.string()},{"waypoint_height",3.0},{"px4_namespace","scene_test"}});return result;
    };
    auto mapping=std::make_shared<SceneNode>(options("mapping"));executor.add_node(mapping);
    mapping->backend_good_=true;mapping->reference_={{"valid",true},{"lat",47.},{"lon",8.},{"alt",500.}};
    assert(!mapping->ready());assert(call("save_map").success);
    const auto saved_deadline=std::chrono::steady_clock::now()+5s;
    while((!mapping->have_scene_||mapping->saving_)&&std::chrono::steady_clock::now()<saved_deadline)spin();
    assert(mapping->have_scene_&&!mapping->saving_);
    auto point=std::make_shared<geometry_msgs::msg::PointStamped>();point->header.frame_id="ego_map";
    mapping->click(point);assert(mapping->scene_.waypoints.empty());
    point->header.frame_id="inspection_map";mapping->click(point);assert(mapping->scene_.waypoints.size()==1);
    assert(mapping->scene_.waypoints.front().z()==3);
    assert(mapping->selecting_&&!call("save_map").success);
    assert(call("undo_waypoint").success&&mapping->scene_.waypoints.empty()&&!mapping->selecting_);
    mapping->click(point);point->point.x=3;point->point.y=2;mapping->click(point);
    assert(call("save_mission").success&&mapping->frozen_);
    Json stored_mission;std::ifstream(root/"site/mission.json")>>stored_mission;
    const auto map_id=mapping->scene_.metadata.at("map_id");
    executor.remove_node(mapping);mapping.reset();
    std::cout<<"PASS real save-map service, asynchronous full PCD snapshot, frame-checked point selection, undo and map-bound mission save\n";

    auto edit_options=options("edit");edit_options.append_parameter_override("global_clearance",1.);
    auto editing=std::make_shared<SceneNode>(edit_options);executor.add_node(editing);
    const auto saved_points=editing->scene_.waypoints.size();
    auto close_to_wall=std::make_shared<geometry_msgs::msg::PointStamped>();
    close_to_wall->header.frame_id="inspection_map";close_to_wall->point.x=7.1;
    editing->click(close_to_wall);assert(editing->scene_.waypoints.size()==saved_points);
    close_to_wall->point.x=6.8;editing->click(close_to_wall);
    assert(editing->scene_.waypoints.size()==saved_points+1);
    std::cout<<"PASS editor uses configured route clearance; a 0.9m waypoint cannot enter a 1.0m mission\n";
    for(int i=0;i<10;++i)spin();
    const auto editor_tf_begin=scene_tf_stamps.size();
    for(int i=0;i<10;++i){editing->transform();editing->tick();spin();}
    assert(scene_tf_stamps.size()==editor_tf_begin);
    assert(!editing->ready_pub_&&!editing->history_status_pub_&&!editing->order_pub_);
    assert(!editing->odom_sub_&&!editing->position_sub_&&!editing->vehicle_sub_&&!editing->live_sub_);
    bool duplicate_rejected=false;
    try {
        rclcpp::NodeOptions duplicate;
        duplicate.parameter_overrides({{"scene_directory",(root/"other_site").string()},{"mode","inspection"}});
        auto other=std::make_shared<SceneNode>(duplicate);
    }catch(const std::runtime_error &e){duplicate_rejected=std::string(e.what()).find("Another inspection_scene session")!=std::string::npos;}
    assert(duplicate_rejected);
    executor.remove_node(editing);editing.reset();
    std::cout<<"PASS wall-time editor publishes no navigation TF, readiness or flight subscriptions; different-scene concurrent session refused\n";

    // The SC launch must not proceed on a transient or fault-latched LIO EV status.
    const std::string valid_lio=
        "state=PUBLISHING_LIO_LOW_RATE tracking=1 fault_latched=0 safety_fault_latched=0 "
        "stable_samples=5 published=500 lio_hz=9.8 last_sample_age_s=0.08";
    assert(SceneNode::validLioEvStatus(valid_lio));
    assert(!SceneNode::validLioEvStatus(
        "state=PUBLISHING_LIO tracking=1 fault_latched=1 safety_fault_latched=0 "
        "stable_samples=5 last_sample_age_s=0.01"));
    assert(!SceneNode::validLioEvStatus(
        "state=PUBLISHING_LIO tracking=1 fault_latched=0 safety_fault_latched=1 "
        "stable_samples=5 last_sample_age_s=0.01"));
    assert(!SceneNode::validLioEvStatus(
        "state=WAIT_STABLE_LIO tracking=1 fault_latched=0 safety_fault_latched=0 "
        "stable_samples=5 last_sample_age_s=0.01"));
    assert(!SceneNode::validLioEvStatus(
        "state=PUBLISHING_LIO tracking=1 fault_latched=0 safety_fault_latched=0 "
        "stable_samples=2 last_sample_age_s=0.01"));
    assert(!SceneNode::validLioEvStatus(
        "state=PUBLISHING_LIO tracking=1 fault_latched=0 safety_fault_latched=0 "
        "stable_samples=5 last_sample_age_s=0.9"));
    std::cout<<"PASS LIO EV admission requires an exact fault-free stable fresh bridge status\\n";

    auto sim_options=options("inspection");sim_options.append_parameter_override("use_sim_time",true);
    auto inspection=std::make_shared<SceneNode>(sim_options);executor.add_node(inspection);
    const auto inspection_tf_begin=scene_tf_stamps.size();
    assert(!inspection->ready()&&inspection->scene_.metadata.at("map_id")==map_id);
    inspection->require_lio_ev_health_=true;
    inspection->lio_ev_healthy_=true;
    inspection->lio_ev_receipt_=std::chrono::steady_clock::now();
    inspection->lio_stable_since_=std::chrono::steady_clock::now();
    assert(!inspection->lioReady());
    inspection->lio_stable_since_=std::chrono::steady_clock::now()-6s;
    assert(inspection->lioReady());
    inspection->lio_ev_healthy_=false;
    assert(!inspection->lioReady());
    inspection->require_lio_ev_health_=false;
    std::cout<<"PASS SC eligibility waits for continuous LIO stabilization before running map matching\\n";
    Json received_order;size_t prior_messages=0;
    auto order_sub=peer->create_subscription<std_msgs::msg::String>("/mission/waypoints_order",rclcpp::QoS(1).reliable().transient_local(),
        [&](std_msgs::msg::String::ConstSharedPtr m){received_order=Json::parse(m->data);});
    auto prior_sub=peer->create_subscription<sensor_msgs::msg::PointCloud2>("/inspection_scene/prior_local",rclcpp::QoS(1).reliable().transient_local(),
        [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){assert(m->header.frame_id=="ego_map");assert(m->width*m->height>300);++prior_messages;});
    Pose truth=Pose::Identity();truth.linear()=Eigen::AngleAxisd(.08,Eigen::Vector3d::UnitZ()).toRotationMatrix();truth.translation()=Eigen::Vector3d(2,-1,.3);
    auto live=Cloud::Ptr(new Cloud);pcl::transformPointCloud(*map,*live,truth.inverse().matrix().cast<float>());
    Pose ego_from_odom=Pose::Identity();ego_from_odom.linear()=Eigen::AngleAxisd(1.5707963267948966,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Cloud legacy;pcl::transformPointCloud(*live,legacy,ego_from_odom.inverse().matrix().cast<float>());
    sensor_msgs::msg::PointCloud2 data;pcl::toROSMsg(legacy,data);data.header.frame_id="odom";
    geometry_msgs::msg::TransformStamped tf;tf.header.frame_id="ego_map";tf.child_frame_id="odom";tf.header.stamp=inspection->now();
    tf.transform.rotation.w=std::cos(.7853981633974483);tf.transform.rotation.z=std::sin(.7853981633974483);
    assert(inspection->tf_.setTransform(tf,"scene_fixture",true));
    auto position=std::make_shared<px4_msgs::msg::VehicleLocalPosition>();position->xy_valid=position->z_valid=true;
    position->xy_global=position->z_global=true;position->ref_timestamp=1;
    constexpr double rad=3.141592653589793/180.,earth=6378137.;
    position->ref_lat=47.-1./(rad*earth);position->ref_lon=8.+2./(rad*earth*std::cos(47.*rad));position->ref_alt=500.3;
    auto odom=std::make_shared<nav_msgs::msg::Odometry>();odom->header.frame_id="ego_map";odom->pose.pose.position.z=1;odom->pose.pose.orientation.w=1;
    const auto deadline=std::chrono::steady_clock::now()+15s;
    while(!inspection->ready()&&std::chrono::steady_clock::now()<deadline) {
        inspection->position(position);inspection->odom_=odom;inspection->odom_receipt_=std::chrono::steady_clock::now();
        inspection->have_status_=true;inspection->status_receipt_=std::chrono::steady_clock::now();inspection->armed_=false;
        data.header.stamp=inspection->now();inspection->cloud(std::make_shared<sensor_msgs::msg::PointCloud2>(data));
        if(inspection->confirmations_<3)assert(!inspection->ready());
        inspection->tick();spin();
    }
    std::cout<<"WORKFLOW reason="<<inspection->reason_<<" confirmations="<<inspection->confirmations_<<" quality="<<inspection->quality_.reason<<std::endl;
    assert(inspection->ready()&&inspection->confirmations_>=3);
    assert(inspection->routes_.size()==3);
    std::cout<<"ROUTE_START "<<inspection->routes_.front().front().transpose()<<" expected 0 0 3.5"<<std::endl;
    assert((inspection->routes_.front().front()-Eigen::Vector3d(0,0,3.5)).norm()<1e-4);
    const auto active=std::make_shared<geometry_msgs::msg::PoseStamped>();active->header.frame_id="ego_map";
    const auto endpoint=inspection->routes_.front().back();active->pose.position.x=endpoint.x();active->pose.position.y=endpoint.y();active->pose.position.z=endpoint.z();
    size_t route_messages=0;
    auto route_sub=peer->create_subscription<nav_msgs::msg::Path>("/inspection_scene/active_route",rclcpp::QoS(1).reliable().transient_local(),
        [&](nav_msgs::msg::Path::ConstSharedPtr m){assert(m->header.frame_id=="ego_map"&&m->poses.size()>=2);++route_messages;});
    inspection->active_goal_=active;inspection->activeRoute();for(int i=0;i<20;++i)spin();assert(route_messages>0);
    std::cout<<"PASS all inspection and elevated-return routes planned before readiness; active leg delivered to EGO\n";
    for(int i=0;i<30;++i)spin();
    assert(scene_tf_stamps.size()>inspection_tf_begin);
    for(size_t i=inspection_tf_begin;i<scene_tf_stamps.size();++i)assert(scene_tf_stamps[i]>0&&scene_tf_stamps[i]<1000);
    const auto live_transform=inspection->tf_.lookupTransform("ego_map","inspection_map",tf2::TimePointZero);
    assert(live_transform.header.stamp.sec>0&&live_transform.header.stamp.sec<1000);
    std::cout<<"PASS wall-time edit to sim-time inspection retains usable TF with only simulation-stamped live transforms\n";
    assert(prior_messages>0&&received_order.is_array()&&received_order.size()==3);
    assert(received_order.back().at("home")==true&&received_order.back().at("ned_d")==-1);
    assert(inspection->mission_visit_.indices==std::vector<size_t>({0,1}));
    assert(received_order[0].at("waypoint_id")==1&&received_order[1].at("waypoint_id")==2);
    assert((inspection->scene_from_ego_.translation()-truth.translation()).norm()<.06);
    const Eigen::Vector3d expected=inspection->scene_from_ego_.inverse()*inspection->scene_.waypoints.front();
    assert(std::abs(received_order[0]["ned_n"].get<double>()-expected.y())<1e-6);
    assert(std::abs(received_order[0]["ned_e"].get<double>()-expected.x())<1e-6);
    assert(std::abs(received_order[0]["ned_d"].get<double>()+expected.z())<1e-6);
    std::cout<<"PASS three independent scan confirmations before mission readiness; immutable map->current ENU->NED task conversion and local prior publication\n";

    // Reproduce the captured takeoff failure: a 14.39-degree EKF heading
    // correction before EGO is enabled must revalidate, not permanently latch.
    const auto original_home=inspection->mission_home_;
    inspection->have_execution_state_=true;inspection->execution_started_=false;inspection->armed_=true;
    odom->pose.pose.position.z=2.;position->z=-2.;
    position->heading_reset_counter++;position->delta_heading=.251166135f;
    inspection->status_receipt_=std::chrono::steady_clock::now();
    inspection->position(position);
    assert(inspection->recovering_reference_&&!inspection->fatal_&&!inspection->localized_&&!inspection->ready());
    assert(!inspection->mission_published_&&inspection->routes_.empty()&&inspection->live_.empty());
    Pose recovered_truth=truth;
    recovered_truth.linear()=Eigen::AngleAxisd(.08+.251166135,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pcl::transformPointCloud(*map,*live,recovered_truth.inverse().matrix().cast<float>());
    pcl::transformPointCloud(*live,legacy,ego_from_odom.inverse().matrix().cast<float>());
    pcl::toROSMsg(legacy,data);data.header.frame_id="odom";
    const auto recover_deadline=std::chrono::steady_clock::now()+15s;
    while(!inspection->ready()&&std::chrono::steady_clock::now()<recover_deadline) {
        inspection->position(position);inspection->odom_=odom;inspection->odom_receipt_=std::chrono::steady_clock::now();
        inspection->have_status_=true;inspection->status_receipt_=std::chrono::steady_clock::now();
        data.header.stamp=inspection->now();inspection->cloud(std::make_shared<sensor_msgs::msg::PointCloud2>(data));
        inspection->tick();spin();
    }
    std::cout<<"RECOVERY reason="<<inspection->reason_<<" match="<<inspection->quality_.reason<<" confirmations="<<inspection->confirmations_<<std::endl;
    assert(inspection->ready()&&!inspection->recovering_reference_&&inspection->confirmations_>=3);
    assert((inspection->mission_home_-original_home).norm()<1e-9&&inspection->routes_.size()==3);
    assert((inspection->routes_.front().front()-Eigen::Vector3d(0,0,3.5)).norm()<1e-4);
    for(int i=0;i<5;++i)spin();
    assert(received_order.back().at("ned_d")==-1.); // The hover is not a new ground/home.
    assert(std::abs(std::atan2(inspection->scene_from_ego_.linear()(1,0),inspection->scene_from_ego_.linear()(0,0))-(.08+.251166135))<.03);
    std::cout<<"PASS actual 14.39deg takeoff heading reset: gate closes, three fresh matches and all routes rebuilt, original ground/home retained\n";

    inspection->verified_=std::chrono::steady_clock::now()-6s;assert(!inspection->ready());
    inspection->verification_confirmations_=2;inspection->verification_epoch_=inspection->epoch_;
    inspection->verification_candidate_=std::chrono::steady_clock::now()-6s;
    const auto verified_frame=inspection->scene_from_ego_;
    for(int i=1;i<=3;++i) {
        Match checked;checked.accepted=true;checked.reason="MATCH_OK";checked.metric="fixed_surface";
        checked.scene_from_ego=verified_frame;
        inspection->odom_receipt_=inspection->status_receipt_=inspection->position_receipt_=std::chrono::steady_clock::now();
        inspection->job_epoch_=inspection->epoch_;inspection->job_source_receipt_=std::chrono::steady_clock::now();
        if(i==2) {
            // The preceding source is six seconds old when the next fit
            // completes, but the NEW source is only three seconds old and
            // the independent source-to-source gap is three seconds.
            inspection->verification_candidate_=std::chrono::steady_clock::now()-6s;
            inspection->job_source_receipt_=std::chrono::steady_clock::now()-3s;
        }
        std::promise<Match> confirmation;inspection->match_job_=confirmation.get_future();confirmation.set_value(checked);
        inspection->result();assert(inspection->ready()==(i==3));
        assert((inspection->scene_from_ego_.matrix()-verified_frame.matrix()).norm()<1e-12);
    }
    std::cout<<"PASS slow valid verification counts source-to-source intervals; a real six-second input gap resets confirmation, frozen TF retained\n";
    inspection->verified_=std::chrono::steady_clock::now()-6s;
    inspection->execution_enabled_=false;inspection->execution_started_=true;
    const auto map_home=inspection->scene_from_ego_*inspection->mission_home_;
    const auto old_scene_points=inspection->scene_.waypoints;
    Pose corrected=inspection->scene_from_ego_;corrected.translation().x()+=.4;
    inspection->recovery_confirmations_=2;inspection->recovery_epoch_=inspection->epoch_;
    inspection->recovery_candidate_=corrected;inspection->recovery_receipt_=std::chrono::steady_clock::now()-6s;
    for(int i=1;i<=3;++i) {
        Match recovered;recovered.accepted=true;recovered.reason="MATCH_OK";
        recovered.metric="recovered_surface";recovered.scene_from_ego=corrected;
        inspection->odom_receipt_=inspection->status_receipt_=inspection->position_receipt_=std::chrono::steady_clock::now();
        inspection->job_epoch_=inspection->epoch_;inspection->job_source_receipt_=std::chrono::steady_clock::now();
        if(i==2) {
            inspection->recovery_receipt_=std::chrono::steady_clock::now()-6s;
            inspection->job_source_receipt_=std::chrono::steady_clock::now()-3s;
        }
        std::promise<Match> confirmation;inspection->match_job_=confirmation.get_future();confirmation.set_value(recovered);
        inspection->result();assert(!inspection->ready()); // New coordinates need a newly published task.
        if(i<3)assert((inspection->scene_from_ego_.matrix()-verified_frame.matrix()).norm()<1e-12);
    }
    assert(inspection->mission_revision_==1&&!inspection->mission_published_);
    assert((inspection->scene_from_ego_*inspection->mission_home_-map_home).norm()<1e-9);
    assert(inspection->scene_.waypoints==old_scene_points);
    inspection->mission();assert(inspection->ready());spin();
    assert(received_order.back().at("reference_revision")==1);
    std::cout<<"PASS stopped three-scan relocalization republishes one rigid task revision, preserves map waypoints/home and requires a new mission before reopening\n";
    inspection->localized_=true;inspection->verified_=std::chrono::steady_clock::now();
    const auto frozen=inspection->scene_from_ego_;Match drift;drift.accepted=true;drift.scene_from_ego=frozen;drift.scene_from_ego.translation().x()+=2;
    inspection->odom_receipt_=std::chrono::steady_clock::now();inspection->status_receipt_=std::chrono::steady_clock::now();inspection->position_receipt_=std::chrono::steady_clock::now();
    inspection->job_epoch_=inspection->epoch_;inspection->job_source_receipt_=std::chrono::steady_clock::now();
    // Promise gives an immediately-ready async result, without another ICP run.
    std::promise<Match> promise;inspection->match_job_=promise.get_future();promise.set_value(drift);inspection->result();
    assert(inspection->fatal_&&!inspection->ready());
    assert((inspection->scene_from_ego_.matrix()-frozen.matrix()).norm()<1e-12);
    inspection->armed_=true;assert(!call("reset_localization").success);
    inspection->armed_=false;inspection->status_receipt_=std::chrono::steady_clock::now();assert(call("reset_localization").success);
    assert(!inspection->localized_&&!inspection->mission_published_&&!inspection->ready());
    assert(inspection->last_cloud_stamp_==0&&inspection->job_cloud_stamp_==0&&inspection->live_.empty());
    inspection->localized_=true;inspection->armed_=true;inspection->execution_started_=true;
    position->xy_reset_counter++;inspection->position(position);
    assert(inspection->fatal_&&!inspection->ready());
    std::cout<<"PASS stale verification, map-frame drift and PX4-origin reset close the gate; in-flight reset refused and frozen task transform never jumps\n";
    inspection->armed_=false;inspection->status_receipt_=std::chrono::steady_clock::now();
    assert(call("reset_localization").success);
    inspection->localized_=true;position->heading_reset_counter++;inspection->position(position);
    assert(!inspection->fatal_&&!inspection->localized_&&inspection->recovering_reference_&&!inspection->ready());
    std::cout<<"PASS disarmed reference changes invalidate the old epoch and restart localization without bypassing mission gates\n";
    auto writer_a=peer->create_publisher<px4_msgs::msg::VehicleLocalPosition>("/scene_test/fmu/out/vehicle_local_position_v1",rclcpp::SensorDataQoS());
    auto writer_b=peer->create_publisher<px4_msgs::msg::VehicleLocalPosition>("/scene_test/fmu/out/vehicle_local_position_v1",rclcpp::SensorDataQoS());
    for(int i=0;i<20&&!inspection->px4_source_conflict_;++i){inspection->tick();spin();}
    assert(inspection->px4_source_conflict_&&inspection->source_fault_latched_&&inspection->fatal_&&!inspection->ready());
    assert(!call("reset_localization").success);
    const auto epoch=inspection->epoch_;position->xy_reset_counter++;
    inspection->position(position);assert(inspection->epoch_==epoch); // Mixed resets cannot restart the settle timer forever.
    writer_b.reset();writer_a.reset();
    for(int i=0;i<20&&inspection->px4_source_conflict_;++i){inspection->tick();spin();}
    assert(!inspection->px4_source_conflict_&&inspection->source_fault_latched_&&!inspection->ready());
    inspection->status_receipt_=std::chrono::steady_clock::now();assert(call("reset_localization").success);
    assert(!inspection->source_fault_latched_&&!inspection->ready());
    std::cout<<"PASS duplicate DDS PX4 sources explicitly block localization; alternating reset counters cannot silently choose a vehicle, recovery requires a clean source and disarmed reset\n";
    // Drive the actual asynchronous route planner and mission publisher with a
    // crossing input order. The saved scene remains unchanged on disk.
    inspection->timer_->cancel();inspection->scene_from_ego_=Pose::Identity();
    inspection->scene_.waypoints={{6,6,3},{0,6,3},{6,0,3}};
    const auto original_tasks=inspection->scene_.waypoints;
    inspection->mission_home_=Eigen::Vector3d::Zero();inspection->have_home_=true;
    odom->pose.pose.position=geometry_msgs::msg::Point();inspection->odom_=odom;
    inspection->localized_=true;inspection->armed_=false;
    const auto ordering_deadline=std::chrono::steady_clock::now()+5s;
    while(!inspection->mission_published_&&std::chrono::steady_clock::now()<ordering_deadline) {
        inspection->odom_receipt_=inspection->position_receipt_=inspection->status_receipt_=inspection->verified_=std::chrono::steady_clock::now();
        inspection->mission();spin();
    }
    assert(inspection->mission_published_&&inspection->ready());
    for(int i=0;i<10;++i)spin();
    assert(received_order.size()==4&&received_order.back().at("home")==true);
    assert(inspection->mission_visit_.indices!=std::vector<size_t>({0,1,2}));
    assert(inspection->mission_visit_.length_m<inspection->mission_visit_.recorded_length_m-1);
    Json still_stored;std::ifstream(root/"site/mission.json")>>still_stored;
    assert(inspection->scene_.waypoints==original_tasks&&still_stored==stored_mission);
    for(size_t i=0;i<original_tasks.size();++i) {
        const auto index=inspection->mission_visit_.indices[i];const auto &p=original_tasks[index];
        assert(received_order[i].at("waypoint_id")==index+1);
        assert(std::abs(received_order[i].at("ned_n").get<double>()-p.y())<1e-9);
        assert(std::abs(received_order[i].at("ned_e").get<double>()-p.x())<1e-9);
        assert(std::abs(received_order[i].at("ned_d").get<double>()+p.z())<1e-9);
        assert((inspection->routes_[i].back()-p).norm()<1e-9);
    }
    std::cout<<"PASS actual scene planner/publisher uses the optimized permutation and matching route legs, preserves original IDs and saved mission, and returns home\n";
    executor.remove_node(inspection);inspection.reset();executor.remove_node(peer);peer.reset();
    std::filesystem::remove_all(root);
}
};
}
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    if(argc==4&&std::string(argv[1])=="--recovery-sequence") {
        inspection_scene::SceneRegression::replay(argv[2],argv[3]);
    } else {
        inspection_scene::SceneRegression::run();
    }
    rclcpp::shutdown();
}
