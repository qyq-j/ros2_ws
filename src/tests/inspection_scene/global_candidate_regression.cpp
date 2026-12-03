// Actual scene receiver: global candidates can seed ICP, never bypass readiness.
#define INSPECTION_SCENE_REGRESSION
#include "../../px4_slam_cpp/src/mission/inspection_scene_node.cpp"
#include <pcl/io/pcd_io.h>
#include <cassert>
#include <thread>

namespace inspection_scene {
class SceneRegression {
public:
static void run(const std::string &backend="btc_seeded") {
    const auto root=std::filesystem::temp_directory_path()/("btc_scene_candidate_"+std::to_string(getpid()));
    std::filesystem::create_directories(root);
    auto cloud=Cloud::Ptr(new Cloud);
    for(float x=-8;x<=8;x+=.25)for(float y=-8;y<=8;y+=.25)cloud->emplace_back(x,y,0);
    for(float y=-8;y<=8;y+=.25)for(float z=0;z<=6;z+=.25){cloud->emplace_back(8,y,z);cloud->emplace_back(y,8,z);}
    for(float x=-4;x<=-2;x+=.25)for(float z=0;z<=4;z+=.25)cloud->emplace_back(x,-3,z);
    pcl::io::savePCDFileBinary((root/"input.pcd").string(),*cloud);
    {Store store(root/"site");auto scene=store.snapshot(root/"input.pcd",Json{{"valid",false}});store.saveMission(scene,{{0,0,3}});}
    rclcpp::NodeOptions options;options.parameter_overrides({{"scene_directory",(root/"site").string()},
        {"mode","inspection"},{"localization_backend",backend},{"require_global_routes",true}});
    auto node=std::make_shared<SceneNode>(options);node->timer_->cancel();
    node->have_position_=node->have_status_=true;node->armed_=false;
    auto odom=std::make_shared<nav_msgs::msg::Odometry>();odom->pose.pose.orientation.w=1;
    odom->pose.pose.position.x=1.2;odom->pose.pose.position.y=.4;odom->pose.pose.position.z=.5;node->odom_=odom;
    node->reference_changed_=SceneNode::Clock::now()-3s;
    const auto fresh=[&](){node->odom_receipt_=node->status_receipt_=node->position_receipt_=SceneNode::Clock::now();};
    Pose truth=Pose::Identity();truth.translation()<<2,-1,.2;
    truth.linear()=Eigen::AngleAxisd(.12,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    auto candidate=[&](){
        Json data={{"schema",1},{"backend",backend},{"session",node->localization_session_},{"epoch",node->epoch_},
            {"map_id",node->scene_.metadata.at("map_id")},{"map_digest",node->scene_.metadata.at("map_digest")},
            {"map_frame","inspection_map"},{"local_frame","ego_map"},{"source_stamp_ns",node->now().nanoseconds()-10000000},
            {"confirmations",3},{"overlap",.9},{"mse",.01},{"ambiguous",false},{"scene_from_ego",Json::array()}};
        for(int r=0;r<4;++r){Json row=Json::array();for(int c=0;c<4;++c)row.push_back(truth.matrix()(r,c));data["scene_from_ego"].push_back(row);}
        return data;
    };
    const auto receive=[&](const Json &data){fresh();auto msg=std::make_shared<std_msgs::msg::String>();msg->data=data.dump();node->globalCandidate(msg);};
    const auto rejected=[&](Json data){receive(data);assert(!node->have_guess_&&!node->localized_&&!node->ready());};
    auto data=candidate();data["map_id"]="wrong";rejected(data);
    data=candidate();data["backend"]=backend=="sc_seeded"?"btc_seeded":"sc_seeded";rejected(data);
    data=candidate();data["session"]="previous process";rejected(data);
    data=candidate();data["epoch"]=node->epoch_+1;rejected(data);
    data=candidate();data["source_stamp_ns"]=node->now().nanoseconds()-61000000000LL;rejected(data);
    data=candidate();data["source_stamp_ns"]=node->now().nanoseconds()+200000000LL;rejected(data);
    data=candidate();data["ambiguous"]=true;rejected(data);
    data=candidate();data["confirmations"]=2;rejected(data);
    data=candidate();data["overlap"]=.5;rejected(data);
    data=candidate();data["scene_from_ego"][0][0]=2.;rejected(data);
    data=candidate();data["local_frame"]="camera_init";rejected(data);
    node->armed_=true;rejected(candidate());node->armed_=false;
    receive(candidate());assert(node->have_guess_&&!node->localized_&&!node->ready());
    assert((node->guess_.matrix()-truth.matrix()).norm()<1e-8);
    // A new source epoch accepts a lower source timestamp after clock/reference reset.
    node->have_guess_=false;++node->epoch_;data=candidate();data["source_stamp_ns"]=node->now().nanoseconds()-1000000000LL;
    receive(data);assert(node->have_guess_);
    auto source=Cloud::Ptr(new Cloud);pcl::transformPointCloud(*cloud,*source,truth.inverse().matrix().cast<float>());
    const auto match=registerCloud(source,node->scene_.map,node->guess_,Eigen::Vector3d::Zero());assert(match.accepted);
    for(int i=0;i<3;++i){
        fresh();node->job_epoch_=node->epoch_;node->job_source_receipt_=SceneNode::Clock::now();
        std::promise<Match> result;node->match_job_=result.get_future();result.set_value(match);node->result();
        assert(node->localized_==(i==2));
    }
    assert(!node->ready()); // A verified map alone does not supply mission/routes.
    const auto routes_deadline=SceneNode::Clock::now()+5s;
    while(!node->mission_published_&&SceneNode::Clock::now()<routes_deadline){fresh();node->mission();std::this_thread::sleep_for(5ms);}
    assert(node->ready()&&node->routes_.size()==2);

    // Reproduce the real btc_seeded takeoff deadlock: a bounded EKF heading
    // reset clears localization while armed, when global retrieval is forbidden.
    // This fixture has no geographic reference; recovery must use the already
    // verified map relation as a seed and still pass fresh ICP and route checks.
    const Pose old_scene_from_ego=node->scene_from_ego_;
    const Eigen::Vector3d old_home=node->mission_home_;
    const Eigen::Vector3d old_position=old_home+Eigen::Vector3d(.4,-.2,1.);
    auto position=std::make_shared<px4_msgs::msg::VehicleLocalPosition>();
    position->xy_valid=position->z_valid=true;position->ref_timestamp=1;
    position->x=old_position.y();position->y=old_position.x();position->z=-old_position.z();
    fresh();node->position(position);
    assert(!node->reference_.at("valid").get<bool>());
    node->have_execution_state_=true;node->execution_started_=false;node->armed_=true;
    const Eigen::Vector3d shift(.2,-.1,.05),new_position=old_position+shift;
    position->x=new_position.y();position->y=new_position.x();position->z=-new_position.z();
    position->xy_reset_counter++;position->z_reset_counter++;position->heading_reset_counter++;
    position->delta_xy[0]=shift.y();position->delta_xy[1]=shift.x();position->delta_z=-shift.z();
    position->delta_heading=.227067335f; // Captured ~13.01-degree takeoff reset.
    Pose new_from_old=Pose::Identity();
    new_from_old.linear()=Eigen::AngleAxisd(-position->delta_heading,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    new_from_old.translation()=new_position-new_from_old.linear()*old_position;
    const Pose expected_after_reset=old_scene_from_ego*new_from_old.inverse();
    const auto old_epoch=node->epoch_;
    fresh();node->position(position);
    assert(node->recovering_reference_&&!node->fatal_&&!node->localized_&&!node->ready());
    assert(node->have_guess_); // Failed before the reset-recovery fix.
    assert((node->guess_.matrix()-expected_after_reset.matrix()).norm()<1e-6);
    assert((node->guess_*node->mission_home_-old_scene_from_ego*old_home).norm()<1e-6);
    assert(node->epoch_==old_epoch+1&&!node->mission_published_&&node->routes_.empty()&&node->live_.empty());
    assert(!node->btc_seed_active_); // Old BTC timeout must not discard this reset seed.
    const Pose reset_seed=node->guess_;receive(candidate());
    assert((node->guess_.matrix()-reset_seed.matrix()).norm()==0); // Armed global candidate still ignored.
    std::promise<Match> stale;node->match_job_=stale.get_future();stale.set_value(match);
    node->job_epoch_=old_epoch;node->job_source_receipt_=SceneNode::Clock::now();node->result();
    assert(!node->localized_&&node->confirmations_==0); // Pre-reset asynchronous result cannot count.
    odom->pose.pose.position.x=new_position.x();odom->pose.pose.position.y=new_position.y();odom->pose.pose.position.z=new_position.z();
    const Eigen::Quaterniond attitude(new_from_old.linear());
    odom->pose.pose.orientation.w=attitude.w();odom->pose.pose.orientation.x=attitude.x();
    odom->pose.pose.orientation.y=attitude.y();odom->pose.pose.orientation.z=attitude.z();
    auto reset_source=Cloud::Ptr(new Cloud);
    pcl::transformPointCloud(*cloud,*reset_source,expected_after_reset.inverse().matrix().cast<float>());
    sensor_msgs::msg::PointCloud2 scan;pcl::toROSMsg(*reset_source,scan);scan.header.frame_id="ego_map";
    node->reference_changed_=SceneNode::Clock::now()-3s;
    const auto recovery_deadline=SceneNode::Clock::now()+12s;
    while(!node->ready()&&SceneNode::Clock::now()<recovery_deadline){
        fresh();scan.header.stamp=node->now();node->cloud(std::make_shared<sensor_msgs::msg::PointCloud2>(scan));
        node->tick();if(node->confirmations_<3)assert(!node->ready());std::this_thread::sleep_for(10ms);
    }
    assert(node->ready()&&!node->recovering_reference_&&node->confirmations_>=3&&node->routes_.size()==2);
    assert((node->scene_from_ego_*node->mission_home_-old_scene_from_ego*old_home).norm()<.02);
    std::cout<<"PASS btc_seeded 13.01deg takeoff reset without GPS: epoch closes gate, transported verified seed, three fresh actual ICP confirmations, map-fixed home and all routes rebuilt\n";

    // Stale alignment and resets during mission execution cannot get this seed.
    node->armed_=false;node->verified_=SceneNode::Clock::now()-6s;
    position->heading_reset_counter++;position->delta_heading=.05f;fresh();node->position(position);
    assert(!node->have_guess_&&!node->localized_&&!node->ready()&&!node->btc_seed_active_);
    node->localized_=true;node->verified_=SceneNode::Clock::now();
    position->heading_reset_counter++;position->delta_heading=.7f;fresh();node->position(position);
    assert(!node->have_guess_&&!node->localized_&&!node->ready()); // Unbounded correction.
    node->localized_=true;node->verified_=SceneNode::Clock::now();
    position->ref_timestamp++;fresh();node->position(position);
    assert(!node->have_guess_&&!node->localized_&&!node->ready()); // New geographic origin.
    node->armed_=true;node->localized_=true;node->execution_started_=true;node->verified_=SceneNode::Clock::now();
    position->heading_reset_counter++;fresh();node->position(position);
    assert(node->fatal_&&!node->have_guess_&&!node->ready());
    std::cout<<"PASS stale prior, unbounded/origin reset and in-mission reset cannot enable armed global retrieval or bypass recovery gates\n";
    node.reset();std::filesystem::remove_all(root);
    std::cout<<"PASS BTC map/session/epoch/time/frame/ambiguity/armed gates; accepted seed requires three actual ICP confirmations and cannot bypass readiness\n";
}
};
}
int main(int argc,char **argv){rclcpp::init(argc,argv);inspection_scene::SceneRegression::run(argc>1&&std::string(argv[1])=="--sc"?"sc_seeded":"btc_seeded");rclcpp::shutdown();}
