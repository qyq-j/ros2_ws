// Real supervisor and PX4 tracker, in an isolated ROS domain with no flight controller.
#define INSPECTION_SCENE_REGRESSION
#include "../../px4_slam_cpp/src/mission/mission_waypoint_supervisor.cpp"
#include "../../px4_slam_ego_bridge/src/ego_offboard_tracker.cpp"
#include <cassert>
#include <thread>

class SceneGateRegression {
public:
static void run() {
    rclcpp::NodeOptions options;options.parameter_overrides({{"require_scene_ready",true},{"px4_namespace","scene_test"}});
    auto tracker=std::make_shared<EgoOffboardTracker>(options);tracker->timer_->cancel();
    tracker->have_status_=true;tracker->position_valid_=tracker->pos_ready_=true;
    tracker->last_position_receipt_ns_=tracker->last_status_receipt_ns_=tracker->receiptNow();
    tracker->status_timeout_sec_=tracker->position_timeout_sec_=10;
    tracker->nav_state_=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_MANUAL;
    tracker->arming_state_=px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
    auto observer=std::make_shared<rclcpp::Node>("scene_gate_observer");
    size_t commands=0,setpoints=0;px4_msgs::msg::TrajectorySetpoint last_setpoint;
    auto commands_sub=observer->create_subscription<px4_msgs::msg::VehicleCommand>("/scene_test/fmu/in/vehicle_command",rclcpp::SensorDataQoS(),
        [&](px4_msgs::msg::VehicleCommand::ConstSharedPtr){++commands;});
    auto setpoint_sub=observer->create_subscription<px4_msgs::msg::TrajectorySetpoint>("/scene_test/fmu/in/trajectory_setpoint",rclcpp::SensorDataQoS(),
        [&](px4_msgs::msg::TrajectorySetpoint::ConstSharedPtr m){++setpoints;last_setpoint=*m;});
    const auto spin=[&](){for(int i=0;i<5;++i){rclcpp::spin_some(observer);std::this_thread::sleep_for(20ms);}};
    spin();
    for(int i=0;i<5;++i)tracker->loop();
    spin();
    assert(commands==0&&setpoints==0&&tracker->state_==EgoOffboardTracker::State::PREPARE);
    tracker->scene_ready_=true;tracker->scene_open_ns_=tracker->last_scene_receipt_ns_=tracker->receiptNow();
    tracker->loop();spin();assert(commands==0&&setpoints==0); // No matching active task yet.
    auto goal=std::make_shared<geometry_msgs::msg::PoseStamped>();goal->header.frame_id="ego_map";goal->pose.position.z=5;
    tracker->activeWaypointCb(goal);tracker->loop();spin();assert(setpoints>0&&commands==0);
    tracker->last_scene_receipt_ns_=tracker->receiptNow()-2000000000LL;
    const auto previous=setpoints;tracker->loop();spin();assert(setpoints==previous&&commands==0);
    tracker->offboard_acquired_=tracker->flight_started_=true;tracker->state_=EgoOffboardTracker::State::MISSION;
    tracker->nav_state_=px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    tracker->arming_state_=px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    tracker->ego_cmd_.trajectory_id=9;tracker->have_ego_cmd_=true;tracker->scene_ready_=false;
    tracker->loop();assert(tracker->state_==EgoOffboardTracker::State::WAIT_EGO&&tracker->need_new_trajectory_);
    assert(tracker->blocked_trajectory_id_==9&&!tracker->ego_enabled_published_);
    std::cout<<"PASS tracker never requests Offboard/arm before localization plus a fresh active task; stale gate blocks ground control, airborne loss holds and retires the old spline\n";

    auto position=std::make_shared<px4_msgs::msg::VehicleLocalPosition>();
    position->xy_valid=position->z_valid=position->v_xy_valid=position->v_z_valid=true;
    position->x=10;position->y=20;position->z=-1;tracker->localCb(position);
    tracker->state_=EgoOffboardTracker::State::TAKEOFF;tracker->takeoff_target_initialized_=true;
    tracker->takeoff_n_=10;tracker->takeoff_e_=20;tracker->takeoff_target_d_=-2.5;
    tracker->waiting_hold_initialized_=true;tracker->waiting_hold_n_=0;tracker->waiting_hold_e_=0;tracker->waiting_hold_d_=0;
    position->xy_reset_counter=position->z_reset_counter=position->heading_reset_counter=1;
    position->delta_xy={.3f,-.2f};position->delta_z=.1f;
    position->x+=.3f;position->y-=.2f;position->z+=.1f;tracker->localCb(position);
    assert(tracker->scene_reset_pending_&&!tracker->scene_ready_&&!tracker->waiting_hold_initialized_);
    assert(std::abs(tracker->takeoff_n_-10.3)<1e-5&&std::abs(tracker->takeoff_e_-19.8)<1e-5);
    assert(std::abs(tracker->takeoff_target_d_+2.4)<1e-5);
    tracker->loop();spin();
    assert(std::abs(last_setpoint.position[0]-10.3)<1e-5&&std::abs(last_setpoint.position[1]-19.8)<1e-5);
    assert(std::abs(last_setpoint.position[2]+.9)<1e-5); // Hold current, never the old waypoint/home.
    auto gate=observer->create_publisher<std_msgs::msg::Bool>("/inspection_scene/ready",rclcpp::QoS(1).reliable().transient_local());
    const auto publish_gate=[&](bool value){std_msgs::msg::Bool m;m.data=value;gate->publish(m);
      for(int i=0;i<5;++i){rclcpp::spin_some(tracker);std::this_thread::sleep_for(20ms);}};
    publish_gate(true);assert(tracker->scene_reset_pending_&&!tracker->scene_ready_);
    publish_gate(false);assert(tracker->scene_reset_closed_);
    publish_gate(true);assert(!tracker->scene_reset_pending_&&tracker->scene_ready_);
    assert(tracker->state_==EgoOffboardTracker::State::TAKEOFF);
    std::cout<<"PASS reference reset immediately holds the measured position, preserves the corrected takeoff height and rejects delayed old-ready messages\n";
    auto writer_a=observer->create_publisher<px4_msgs::msg::VehicleLocalPosition>("/scene_test/fmu/out/vehicle_local_position_v1",rclcpp::SensorDataQoS());
    auto writer_b=observer->create_publisher<px4_msgs::msg::VehicleLocalPosition>("/scene_test/fmu/out/vehicle_local_position_v1",rclcpp::SensorDataQoS());
    for(int i=0;i<20&&tracker->state_!=EgoOffboardTracker::State::STOPPED;++i){tracker->loop();spin();}
    assert(tracker->state_==EgoOffboardTracker::State::STOPPED&&!tracker->ego_enabled_published_&&commands==0);
    writer_b.reset();writer_a.reset();
    std::cout<<"PASS multiple PX4 DDS publishers cannot acquire/reacquire Offboard through a stale scene-ready message\n";

    auto supervisor=std::make_shared<MissionWaypointSupervisor>(options);supervisor->timer_->cancel();
    auto order=std::make_shared<std_msgs::msg::String>();
    order->data=R"([{"ned_n":5,"ned_e":6,"ned_d":-5},{"ned_n":10,"ned_e":20,"ned_d":-2,"home":true}])";
    supervisor->orderCallback(order);
    assert(supervisor->inspection_waypoints_.size()==1);
    assert(supervisor->return_home_target_.n==10&&supervisor->return_home_target_.e==20&&supervisor->return_home_target_.d==-4.5);
    supervisor->state_=MissionWaypointSupervisor::State::INSPECTION_HOVER;
    supervisor->hover_start_time_=supervisor->now()-rclcpp::Duration::from_seconds(100);
    supervisor->loop();
    assert(supervisor->current_waypoint_index_==0&&supervisor->state_==MissionWaypointSupervisor::State::TRANSIT);
    supervisor->scene_ready_=true;supervisor->scene_receipt_=std::chrono::steady_clock::now()-2s;
    supervisor->loop();assert(supervisor->current_waypoint_index_==0);
    std::cout<<"PASS explicit non-origin takeoff/home preserved; closed or stale localization gate cannot advance/complete inspection waypoints\n";
    json scene_order=json::array({{{"ned_n",5.},{"ned_e",6.},{"ned_d",-5.}},
        {{"ned_n",7.},{"ned_e",8.},{"ned_d",-5.}},
        {{"ned_n",10.},{"ned_e",20.},{"ned_d",-2.},{"home",true},{"scene_mission_id","fixture"},{"reference_revision",0}}});
    order->data=scene_order.dump();supervisor->orderCallback(order);supervisor->current_waypoint_index_=1;
    const auto old_order=scene_order;
    for(auto &p:scene_order){p["ned_n"]=p["ned_n"].get<double>()+.7;p["ned_e"]=p["ned_e"].get<double>()-.3;}
    scene_order.back()["reference_revision"]=1;order->data=scene_order.dump();supervisor->orderCallback(order);
    assert(supervisor->current_waypoint_index_==1&&supervisor->scene_reference_revision_==1);
    assert(std::abs(supervisor->inspection_waypoints_[1].n-7.7)<1e-5);
    assert(std::abs(supervisor->return_home_target_.n-10.7)<1e-5);
    order->data=old_order.dump();supervisor->orderCallback(order);
    assert(supervisor->current_waypoint_index_==1&&supervisor->scene_reference_revision_==1);
    scene_order.back()["reference_revision"]=2;scene_order[0]["ned_n"]=100.;
    order->data=scene_order.dump();supervisor->orderCallback(order);
    assert(supervisor->scene_reference_revision_==1&&supervisor->current_waypoint_index_==1);
    std::cout<<"PASS rigid scene-coordinate revisions retain completed waypoint index and return home; stale or changed-geometry revisions are rejected\n";
}
};
int main(int argc,char **argv){rclcpp::init(argc,argv);SceneGateRegression::run();rclcpp::shutdown();}
