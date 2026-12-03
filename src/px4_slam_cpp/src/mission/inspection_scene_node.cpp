#include <px4_slam_cpp/inspection_scene.hpp>
#include <px4_slam_cpp/scene_route.hpp>
#include <px4_slam_cpp/inspection_session.hpp>
#include <px4_slam_cpp/px4_v117_topics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <unistd.h>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/transforms.h>
#include <future>
#include <deque>
#include <sstream>
#include <unordered_map>

using namespace std::chrono_literals;
namespace inspection_scene {
class SceneNode:public rclcpp::Node {
#ifdef INSPECTION_SCENE_REGRESSION
    friend class SceneRegression;
#endif
    using Clock=std::chrono::steady_clock;
    using Trigger=std_srvs::srv::Trigger;
    using Odom=nav_msgs::msg::Odometry;
    using Route=std::vector<Eigen::Vector3d>;
    using Routes=std::vector<Route>;
    bool require_routes_=false,route_failed_=false;
    std::string route_error_;
    double route_resolution_=.5,route_clearance_=.8,route_height_margin_=5.;
    size_t mission_order_max_points_=default_mission_order_max_points;
    double mission_order_timeout_s_=2.;
    MissionVisitOrder mission_visit_;
    uint64_t route_epoch_=0;
    Eigen::Vector3d route_home_=Eigen::Vector3d::Zero();
    Eigen::Vector3d mission_home_=Eigen::Vector3d::Zero();
    bool have_home_=false,have_execution_state_=false,execution_started_=false,recovering_reference_=false;
    bool execution_enabled_=false;
    uint64_t mission_revision_=0;
    int recovery_confirmations_=0;
    uint64_t recovery_epoch_=0;
    Clock::time_point recovery_receipt_{};
    Pose recovery_candidate_=Pose::Identity();
    Eigen::Vector3d job_center_=Eigen::Vector3d::Zero();
    Clock::time_point reference_changed_{};
    uint64_t reference_timestamp_=0;
    bool px4_source_conflict_=false,source_fault_latched_=false;
    std::vector<std::string> px4_source_topics_;
    Routes routes_;
    std::future<MissionRoutes> route_job_;
    geometry_msgs::msg::PoseStamped::ConstSharedPtr active_goal_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr active_goal_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_route_pub_,active_route_pub_;
    size_t active_leg_=0;
    Store store_;
    std::unique_ptr<SessionLock> session_;
    tf2_ros::Buffer tf_;
    tf2_ros::TransformListener listener_;
    tf2_ros::TransformBroadcaster broadcaster_;
    tf2_ros::StaticTransformBroadcaster static_broadcaster_;
    std::string mode_,backend_file_,reason_="STARTING";
    std::string reported_reason_;
    bool reported_ready_=false;
    Scene scene_;
    bool have_scene_=false,frozen_=false,selecting_=false,localized_=false,fatal_=false,mission_published_=false;
    bool armed_=false,have_status_=false,have_position_=false,have_guess_=false,backend_good_=false,saving_=false;
    bool require_lio_ev_health_=false, lio_ev_healthy_=false;
    double lio_stabilization_s_=5.;
    Clock::time_point lio_stable_since_{};
    Json reference_={{"valid",false}};
    Pose scene_from_ego_=Pose::Identity(),guess_=Pose::Identity(),candidate_=Pose::Identity();
    Odom::ConstSharedPtr odom_;
    Clock::time_point odom_receipt_{},status_receipt_{},position_receipt_{},live_receipt_{},verified_{},last_job_{},last_prior_{},last_snapshot_{},save_started_{},lio_ev_receipt_{};
    int64_t save_request_id_=-1;
    uint8_t xy_reset_=0,z_reset_=0,heading_reset_=0;
    int confirmations_=0;
    int verification_confirmations_=0;
    uint64_t verification_epoch_=0;
    Clock::time_point verification_candidate_{};
    uint64_t epoch_=0,job_epoch_=0;
    int64_t last_cloud_stamp_=0,job_cloud_stamp_=0;
    Clock::time_point job_source_receipt_{};
    double match_source_age_s_=0,recovery_source_gap_s_=0,verification_source_gap_s_=0;
    double snapshot_interval_=30,localization_timeout_=5;
    std::string localization_backend_="local_icp";
    std::string localization_session_=std::to_string(::getpid())+"_"+std::to_string(Clock::now().time_since_epoch().count());
    double btc_candidate_max_age_=60.;
    int64_t last_global_candidate_stamp_=0;
    uint64_t global_candidate_epoch_=UINT64_MAX;
    bool btc_seed_active_=false;
    Clock::time_point btc_seed_receipt_{};
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr localization_context_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr global_candidate_sub_;
    Match quality_;
    std::deque<Cloud::ConstPtr> live_;
    std::future<Match> match_job_;
    std::future<Scene> save_job_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_,prior_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr selected_pub_,mission_path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_,history_status_pub_,order_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
    rclcpp::Client<Trigger>::SharedPtr save_client_;
    std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr mapping_sub_,live_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr backend_status_sub_,lio_ev_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr execution_sub_;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr click_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    static double age(Clock::time_point point){return point.time_since_epoch().count()?std::chrono::duration<double>(Clock::now()-point).count():1e9;}
    static Pose pose(const geometry_msgs::msg::Pose &p) {
        Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
        if(!q.coeffs().allFinite()||std::abs(q.norm()-1)>.01)throw std::runtime_error("Invalid orientation");
        Pose result=Pose::Identity();result.linear()=q.normalized().toRotationMatrix();
        result.translation()=Eigen::Vector3d(p.position.x,p.position.y,p.position.z);
        if(!result.matrix().allFinite())throw std::runtime_error("Invalid pose");
        return result;
    }
    // Parse exact bridge keys. Searching for "fault_latched=0" as a substring
    // also matches "safety_fault_latched=0" when the main fault is actually 1.
    static bool validLioEvStatus(const std::string &raw) {
        std::istringstream tokens(raw);
        std::unordered_map<std::string,std::string> fields;
        for(std::string token;tokens>>token;) {
            const auto pos=token.find('=');
            if(pos!=std::string::npos)fields[token.substr(0,pos)]=token.substr(pos+1);
        }
        const auto state=fields.find("state");
        if(state==fields.end()||(state->second!="PUBLISHING_LIO"&&
           state->second!="PUBLISHING_LIO_LOW_RATE"))return false;
        if(fields["tracking"]!="1"||fields["fault_latched"]!="0"||
           fields["safety_fault_latched"]!="0")return false;
        try {
            const int stable=std::stoi(fields.at("stable_samples"));
            const double sample_age=std::stod(fields.at("last_sample_age_s"));
            return stable>=5&&std::isfinite(sample_age)&&sample_age>=0&&sample_age<=.35;
        }catch(const std::exception&){return false;}
    }
    bool lioReady()const {
        return !require_lio_ev_health_||(lio_ev_healthy_&&age(lio_ev_receipt_)<1&&
            lio_stable_since_.time_since_epoch().count()&&
            age(lio_stable_since_)>=lio_stabilization_s_);
    }
    bool telemetryFresh()const {
        return odom_&&age(odom_receipt_)<.5&&have_status_&&age(status_receipt_)<2&&
            have_position_&&age(position_receipt_)<1&&lioReady();
    }
    bool ready()const{return mode_=="inspection"&&localized_&&!fatal_&&!source_fault_latched_&&telemetryFresh()&&age(verified_)<localization_timeout_&&
        have_scene_&&!scene_.waypoints.empty()&&mission_published_&&(!require_routes_||!routes_.empty());}
    bool globalSeedBackend()const{return localization_backend_=="btc_seeded"||localization_backend_=="sc_seeded";}
    std::string seedLabel()const{return localization_backend_=="sc_seeded"?"SC":"BTC";}
    void localizationContext() {
        if(!localization_context_pub_||!have_scene_)return;
        Json context={{"schema",1},{"session",localization_session_},{"epoch",epoch_},
            {"map_id",scene_.metadata.at("map_id")},{"map_digest",scene_.metadata.at("map_digest")},
            {"map_frame","inspection_map"},{"local_frame","ego_map"},{"backend",localization_backend_},
            {"reference_revision",mission_revision_},
            {"eligible",globalSeedBackend()&&!localized_&&!have_guess_&&!armed_&&
                !fatal_&&!source_fault_latched_&&telemetryFresh()&&age(reference_changed_)>=2}};
        // A successful STOPPED relocalization already has three independent,
        // source-timed scene ICP confirmations. Carry that vetted map relation
        // to the local ICP tracker on the new reference epoch. This NEVER
        // changes PX4/EGO odometry, TF ownership or the mission readiness gate.
        if(mode_=="inspection"&&globalSeedBackend()&&mission_revision_>0&&
           ready()&&age(verified_)<localization_timeout_) {
            Json matrix=Json::array();
            for(int r=0;r<4;++r) {
                Json row=Json::array();
                for(int col=0;col<4;++col)row.push_back(scene_from_ego_.matrix()(r,col));
                matrix.push_back(row);
            }
            context["verified_local_seed"]=matrix;
        }
        std_msgs::msg::String msg;msg.data=context.dump();localization_context_pub_->publish(msg);
    }
    void globalCandidate(const std_msgs::msg::String::ConstSharedPtr msg) {
        if(mode_!="inspection"||!globalSeedBackend()||!have_scene_||localized_||have_guess_||armed_||
           fatal_||source_fault_latched_||!telemetryFresh()||age(reference_changed_)<2)return;
        try {
            const auto data=Json::parse(msg->data);
            if(data.value("backend",std::string("btc_seeded"))!=localization_backend_||
               data.at("schema")!=1||data.at("session")!=localization_session_||data.at("epoch")!=epoch_||
               data.at("map_id")!=scene_.metadata.at("map_id")||data.at("map_digest")!=scene_.metadata.at("map_digest")||
               data.at("map_frame")!="inspection_map"||data.at("local_frame")!="ego_map"||data.at("confirmations").get<int>()<3||
               data.value("ambiguous",true))throw std::runtime_error("BTC candidate map/session/quality mismatch");
            const auto stamp=data.at("source_stamp_ns").get<int64_t>();
            const double elapsed=(now().nanoseconds()-stamp)*1e-9;
            const double overlap=data.at("overlap").get<double>(),mse=data.at("mse").get<double>();
            if((global_candidate_epoch_==epoch_&&stamp<=last_global_candidate_stamp_)||stamp<=0||elapsed<-.1||elapsed>btc_candidate_max_age_||
               !std::isfinite(overlap)||overlap<.65||overlap>1||!std::isfinite(mse)||mse<0||mse>.10)
                throw std::runtime_error("BTC candidate stale or quality rejected");
            if(data.value("coverage_mode",std::string("FULL_SCAN"))=="OBSERVED_RAYS") {
                if(!scene_.coverage)throw std::runtime_error("SC_COVERAGE_CACHE_NOT_LOADED");
                const double coverage=data.value("coverage_fraction",0.);
                const double raw=data.value("raw_overlap",0.);
                if(!std::isfinite(coverage)||coverage<.35||coverage>1||
                   !std::isfinite(raw)||raw<.20||raw>1)
                    throw std::runtime_error("SC_COVERAGE_SUPPORT_REJECTED");
            }
            const auto &matrix=data.at("scene_from_ego");Pose candidate=Pose::Identity();
            if(matrix.size()!=4)throw std::runtime_error("Invalid BTC transform dimensions");
            for(int r=0;r<4;++r){if(matrix.at(r).size()!=4)throw std::runtime_error("Invalid BTC transform row");
                for(int c=0;c<4;++c)candidate.matrix()(r,c)=matrix.at(r).at(c).get<double>();}
            const auto rotation=candidate.linear();
            if(!candidate.matrix().allFinite()||(candidate.matrix().row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-6||
               (rotation.transpose()*rotation-Eigen::Matrix3d::Identity()).norm()>1e-4||std::abs(rotation.determinant()-1)>1e-4||
               (rotation*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()>.05236)
                throw std::runtime_error("BTC transform violates gravity-aligned navigation frames");
            candidate.linear()=Eigen::AngleAxisd(std::atan2(rotation(1,0),rotation(0,0)),Eigen::Vector3d::UnitZ()).toRotationMatrix();
            guess_=candidate;have_guess_=true;confirmations_=0;last_global_candidate_stamp_=stamp;global_candidate_epoch_=epoch_;
            btc_seed_active_=true;btc_seed_receipt_=Clock::now();
            reason_=seedLabel()+"_SEED_RECEIVED: verifying with scene ICP";
            RCLCPP_INFO(get_logger(),"%s seed accepted for local verification; scene remains closed until confirmed",seedLabel().c_str());
        }catch(const std::exception &error){
            RCLCPP_WARN(get_logger(),"Reject global candidate: %s",error.what());
        }
    }
    void closeGate() {
        if(mode_!="inspection")return;
        std_msgs::msg::Bool ready;ready.data=false;ready_pub_->publish(ready);
        std_msgs::msg::String status;status.data="CALIBRATING_REFERENCE";history_status_pub_->publish(status);
    }
    void publishMap(const Cloud::ConstPtr &cloud) {
        sensor_msgs::msg::PointCloud2 output;pcl::toROSMsg(*cloud,output);
        output.header.frame_id="inspection_map";output.header.stamp=now();map_pub_->publish(output);
    }
    void selected() {
        nav_msgs::msg::Path path;path.header.frame_id="inspection_map";path.header.stamp=now();
        visualization_msgs::msg::MarkerArray markers;
        visualization_msgs::msg::Marker clear;clear.header=path.header;clear.action=clear.DELETEALL;markers.markers.push_back(clear);
        int id=0;
        for(const auto &p:scene_.waypoints) {
            geometry_msgs::msg::PoseStamped waypoint;waypoint.header=path.header;waypoint.pose.orientation.w=1;
            waypoint.pose.position.x=p.x();waypoint.pose.position.y=p.y();waypoint.pose.position.z=p.z();path.poses.push_back(waypoint);
            visualization_msgs::msg::Marker m;m.header=path.header;m.ns="inspection_waypoints";m.id=id++;m.type=m.SPHERE;m.action=m.ADD;
            m.pose=waypoint.pose;m.scale.x=m.scale.y=m.scale.z=.4;m.color.r=.1;m.color.g=1;m.color.b=.2;m.color.a=1;markers.markers.push_back(m);
            m.id=id++;m.type=m.TEXT_VIEW_FACING;m.pose.position.z+=.7;m.scale.z=.5;m.color.r=m.color.g=1;m.color.b=0;
            m.text=std::to_string(path.poses.size())+" z="+std::to_string(p.z()).substr(0,5);markers.markers.push_back(m);
        }
        selected_pub_->publish(path);markers_pub_->publish(markers);
    }
    void click(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        if(mode_=="inspection"||frozen_||saving_||!have_scene_) {reason_="Save a map snapshot before selecting points; inspection is read-only";return;}
        if(msg->header.frame_id!="inspection_map"){reason_="RViz Fixed Frame must be inspection_map";return;}
        Eigen::Vector3d p(msg->point.x,msg->point.y,msg->point.z);
        const double height=get_parameter("waypoint_height").as_double();
        p.z()=get_parameter("height_relative_to_click").as_bool()?p.z()+height:height;
        const double clearance=std::max(.8,route_clearance_);
        if(scene_.waypoints.size()>=1000||!Store::freeWaypoint(scene_.map,p,clearance)) {
            reason_="Waypoint rejected: invalid/outside map or clearance below "+std::to_string(clearance)+" m";return;
        }
        if(!selecting_){selecting_=true;publishMap(scene_.map);}
        scene_.waypoints.push_back(p);reason_="WAYPOINT_ADDED";selected();
    }
    void snapshot() {
        if(mode_!="mapping"||frozen_||saving_||fatal_)return;
        if(selecting_){reason_="Clear uncommitted points before refreshing the map, or save the current mission";return;}
        last_snapshot_=Clock::now();
        if(!backend_good_||!save_client_->service_is_ready()){reason_="WAIT_TRUSTED_BACKEND_SAVE_SERVICE";return;}
        saving_=true;save_started_=Clock::now();const Json reference=reference_;
        const auto request=save_client_->async_send_request(std::make_shared<Trigger::Request>(),
            [this,reference](rclcpp::Client<Trigger>::SharedFuture reply) {
                try {
                    const auto result=reply.get();
                    if(!result->success)throw std::runtime_error(result->message);
                    save_job_=std::async(std::launch::async,[this,reference](){
                        auto saved=store_.snapshot(backend_file_,reference);
                        const std::filesystem::path backend(backend_file_);std::vector<std::filesystem::path> previous;
                        const auto prefix=backend.filename().string()+".previous_";
                        for(const auto &entry:std::filesystem::directory_iterator(backend.parent_path()))
                            if(entry.is_regular_file()&&entry.path().filename().string().rfind(prefix,0)==0)previous.push_back(entry.path());
                        std::sort(previous.rbegin(),previous.rend());
                        for(size_t i=1;i<previous.size();++i)std::filesystem::remove(previous[i]);
                        return saved;
                    });
                }catch(const std::exception &error){saving_=false;reason_=std::string("SAVE_FAILED: ")+error.what();}
            });
        save_request_id_=request.request_id;
        reason_="MAP_SAVE_IN_PROGRESS";
    }
    void initial(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        if(mode_!="inspection"||source_fault_latched_||armed_||!telemetryFresh()||msg->header.frame_id!="inspection_map")return;
        try {guess_=pose(msg->pose.pose)*pose(odom_->pose.pose).inverse();have_guess_=true;confirmations_=0;
            btc_seed_active_=false;
            localized_=false;mission_published_=false;routes_.clear();route_failed_=false;active_leg_=0;fatal_=false;++epoch_;reason_="INITIAL_POSE_RECEIVED";
            have_home_=false;execution_started_=false;recovering_reference_=false;
            live_.clear();last_cloud_stamp_=job_cloud_stamp_=0;verified_={};closeGate();
        }catch(const std::exception &error){reason_=error.what();}
    }
    void cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if(mode_!="inspection"||msg->header.frame_id.empty())return;
        const int64_t stamp=int64_t(msg->header.stamp.sec)*1000000000LL+msg->header.stamp.nanosec;
        if(stamp<=last_cloud_stamp_||stamp<=0||(now()-rclcpp::Time(msg->header.stamp)).seconds()>.5||
           (rclcpp::Time(msg->header.stamp)-now()).seconds()>.1)return;
        try {
            sensor_msgs::msg::PointCloud2 transformed;
            if(msg->header.frame_id=="ego_map")transformed=*msg;
            else tf2::doTransform(*msg,transformed,tf_.lookupTransform("ego_map",msg->header.frame_id,rclcpp::Time(msg->header.stamp),rclcpp::Duration::from_seconds(0)));
            auto points=Cloud::Ptr(new Cloud);pcl::fromROSMsg(transformed,*points);
            if(points->size()<300||points->size()>300000)return;
            live_.push_back(points);while(live_.size()>3)live_.pop_front();last_cloud_stamp_=stamp;live_receipt_=Clock::now();
        }catch(const std::exception &error){reason_=std::string("WAIT_CLOUD_TF: ")+error.what();}
    }
    void position(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
        if(px4_source_conflict_||source_fault_latched_)return;
        if(!msg->xy_valid||!msg->z_valid)return;
        const bool xy=have_position_&&xy_reset_!=msg->xy_reset_counter;
        const bool z=have_position_&&z_reset_!=msg->z_reset_counter;
        const bool heading=have_position_&&heading_reset_!=msg->heading_reset_counter;
        const bool origin=have_position_&&reference_timestamp_&&msg->ref_timestamp!=reference_timestamp_;
        if(!have_position_)reference_changed_=Clock::now();
        if(xy||z||heading||origin) {
            reference_changed_=Clock::now();
            const Eigen::Vector3d shift(xy?msg->delta_xy[1]:0.,xy?msg->delta_xy[0]:0.,z?-msg->delta_z:0.);
            const bool bounded=shift.allFinite()&&shift.head<2>().norm()<=2.&&std::abs(shift.z())<=1.&&
                (!xy||uint8_t(msg->xy_reset_counter-xy_reset_)==1)&&
                (!z||uint8_t(msg->z_reset_counter-z_reset_)==1)&&
                (!heading||(uint8_t(msg->heading_reset_counter-heading_reset_)==1&&
                  std::isfinite(msg->delta_heading)&&std::abs(msg->delta_heading)<=.5236));
            const Eigen::Vector3d current(msg->y,msg->x,-msg->z),home=mission_home_+shift;
            const bool takeoff=have_home_&&have_execution_state_&&!execution_started_&&!origin&&bounded&&
                (current-home).head<2>().norm()<=1.5&&current.z()-home.z()>=-.5&&current.z()-home.z()<=3.5;
            const bool recover=mode_=="inspection"&&have_status_&&age(status_receipt_)<2&&
                !execution_started_&&(!armed_||takeoff);
            // BTC intentionally cannot introduce an unknown global pose while
            // armed. A bounded pre-mission reset may instead transport the
            // RECENTLY VERIFIED map relation into the new estimator reference.
            // This is only an ICP seed: readiness stays closed until fresh
            // scans confirm it and every global route has been rebuilt.
            const bool known_reset_seed=recover&&globalSeedBackend()&&localized_&&
                have_scene_&&bounded&&!origin&&!fatal_&&!source_fault_latched_&&
                telemetryFresh()&&age(verified_)<localization_timeout_;
            Pose new_from_old=Pose::Identity(),reset_seed=Pose::Identity();
            if(known_reset_seed) {
                // PX4 heading is NED; ego_map yaw is ENU. Apply its opposite
                // yaw about the vehicle position, not the map origin. Position
                // reset deltas are additive at that same estimator sample.
                new_from_old.linear()=Eigen::AngleAxisd(heading?-double(msg->delta_heading):0.,Eigen::Vector3d::UnitZ()).toRotationMatrix();
                new_from_old.translation()=current-new_from_old.linear()*(current-shift);
                reset_seed=scene_from_ego_*new_from_old.inverse();
            }
            RCLCPP_WARN(get_logger(),
                "PX4 reference reset: xy=%u->%u z=%u->%u heading=%u->%u origin=%d delta_ENU=(%.3f %.3f %.3f) yaw=%.2fdeg recovery=%s",
                unsigned(xy_reset_),unsigned(msg->xy_reset_counter),unsigned(z_reset_),unsigned(msg->z_reset_counter),
                unsigned(heading_reset_),unsigned(msg->heading_reset_counter),int(origin),shift.x(),shift.y(),shift.z(),
                heading?msg->delta_heading*180./3.141592653589793:0.,recover?(armed_?"TAKEOFF_RELOCALIZE":"DISARMED_RELOCALIZE"):"MANUAL_RESET_REQUIRED");
            if(recover) {
                if(have_home_&&bounded&&!origin) {
                    if(known_reset_seed)mission_home_=new_from_old*mission_home_;
                    else mission_home_+=shift;
                } else have_home_=false;
                localized_=false;fatal_=false;mission_published_=false;routes_.clear();route_failed_=false;active_leg_=0;
                recovering_reference_=true;live_.clear();last_cloud_stamp_=job_cloud_stamp_=0;verified_={};
                reason_="PX4_REFERENCE_CHANGED: stabilizing before relocalization";
            } else if(localized_||(mode_=="mapping"&&have_scene_)) {
                fatal_=true;reason_="PX4_ORIGIN_RESET: restart or reset while disarmed";
            }
            closeGate();have_guess_=false;btc_seed_active_=false;confirmations_=0;++epoch_;
            if(known_reset_seed) {
                guess_=reset_seed;have_guess_=true;
                reason_="PX4_REFERENCE_CHANGED: verifying transported map seed";
                RCLCPP_INFO(get_logger(),"Known map seed transported across bounded PX4 reset; fresh ICP confirmations and route preparation still required");
            }
        }
        have_position_=true;xy_reset_=msg->xy_reset_counter;z_reset_=msg->z_reset_counter;heading_reset_=msg->heading_reset_counter;
        reference_timestamp_=msg->ref_timestamp;
        position_receipt_=Clock::now();
        reference_={{"valid",msg->xy_global&&msg->z_global&&msg->ref_timestamp>0&&std::isfinite(msg->ref_lat)&&std::isfinite(msg->ref_lon)&&std::isfinite(msg->ref_alt)},
            {"lat",msg->ref_lat},{"lon",msg->ref_lon},{"alt",msg->ref_alt}};
    }
    void result() {
        if(!match_job_.valid()||match_job_.wait_for(0s)!=std::future_status::ready)return;
        try {
            auto match=match_job_.get();if(fatal_||job_epoch_!=epoch_)return;
            match_source_age_s_=age(job_source_receipt_);
            if(!telemetryFresh()||match_source_age_s_<0||match_source_age_s_>localization_timeout_) {
                recovery_confirmations_=verification_confirmations_=0;
                reason_=!telemetryFresh()?"WAIT_FRESH_TELEMETRY_AFTER_MATCH":"MATCH_RESULT_STALE";
                RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
                    "Discard match: %s source_age=%.3fs (max %.3fs)",reason_.c_str(),match_source_age_s_,localization_timeout_);
                return;
            }
            quality_=match;reason_=match.reason;
            if(!match.accepted){
                if(!localized_)confirmations_=0;
                verification_confirmations_=0;
                recovery_confirmations_=0;
                RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
                    "Relocalization rejected: %s metric=%s rms=%.3fm (max 0.250) euclidean=%.3fm visible_overlap=%.3f (min 0.650) raw_overlap=%.3f observed_fraction=%.3f geometry=%.5f (min 0.00100) surface_support=%.4f samples=%zu near=%zu source_normals=%zu target_normals=%zu aligned_normals=%zu matched=%zu correction=%.3fm/%.2fdeg",
                    match.reason.c_str(),match.metric.c_str(),match.rms,match.euclidean_rms,match.overlap,match.raw_overlap,match.coverage_fraction,match.geometry,
                    match.surface_support,match.surface_sample_points,match.near_map_points,
                    match.valid_source_normals,match.valid_target_normals,match.aligned_surface_normals,match.matched_surface_points,
                    match.correction_m,match.correction_rad*180./3.141592653589793);
                if(match.metric=="recovered_surface") {
                    const double displacement=(match.scene_from_ego*job_center_-scene_from_ego_*job_center_).norm();
                    const double angle=Eigen::AngleAxisd(scene_from_ego_.linear().transpose()*match.scene_from_ego.linear()).angle();
                    RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
                        "Stopped recovery fit: displacement=%.3fm (max 2.000) yaw=%.2fdeg (max 3.000) source_age=%.3fs reason=%s",
                        displacement,angle*180./3.141592653589793,match_source_age_s_,match.reason.c_str());
                }
                return;
            }
            if(localized_) {
                if(match.metric=="recovered_surface") {
                    const auto &velocity=odom_->twist.twist.linear;
                    if(execution_enabled_||age(verified_)<localization_timeout_||
                       std::sqrt(velocity.x*velocity.x+velocity.y*velocity.y+velocity.z*velocity.z)>.2) {
                        recovery_confirmations_=0;return;
                    }
                    const Pose delta=recovery_candidate_.inverse()*match.scene_from_ego;
                    recovery_source_gap_s_=recovery_confirmations_?std::chrono::duration<double>(job_source_receipt_-recovery_receipt_).count():0;
                    // Each source has already passed the age check above.
                    // Continuity compares independent SOURCE times; measuring
                    // now - previous_source incorrectly adds both fit latencies.
                    if(recovery_epoch_!=epoch_||recovery_source_gap_s_<=0||recovery_source_gap_s_>localization_timeout_||!recovery_confirmations_||
                       (recovery_candidate_*job_center_-match.scene_from_ego*job_center_).norm()>.15||
                       Eigen::AngleAxisd(delta.linear()).angle()>.01)recovery_confirmations_=0;
                    recovery_epoch_=epoch_;recovery_receipt_=job_source_receipt_;
                    recovery_candidate_=match.scene_from_ego;
                    if(++recovery_confirmations_<3){reason_="CONFIRMING_STOPPED_RELOCALIZATION";return;}
                    // A closed execution gate owns the stop. Re-express the SAME
                    // immutable map task and routes in the corrected local frame;
                    // the supervisor preserves its waypoint index via revision ID.
                    const Pose corrected_from_old=match.scene_from_ego.inverse()*scene_from_ego_;
                    for(auto &route:routes_)for(auto &p:route)p=corrected_from_old*p;
                    if(have_home_)mission_home_=corrected_from_old*mission_home_;
                    scene_from_ego_=match.scene_from_ego;active_goal_.reset();
                    ++epoch_;++mission_revision_;mission_published_=false;recovery_confirmations_=0;last_prior_={};
                    Route overview;for(const auto &route:routes_)overview.insert(overview.end(),route.begin(),route.end());
                    if(global_route_pub_&&!overview.empty())global_route_pub_->publish(routeMessage(overview));
                    RCLCPP_INFO(get_logger(),"Stopped relocalization confirmed: task revision=%lu, waypoint order retained",mission_revision_);
                    reason_="STOPPED_RELOCALIZATION_CONFIRMED";
                    verified_=job_source_receipt_;verification_confirmations_=0;return;
                }
                recovery_confirmations_=0;
                const Pose delta=scene_from_ego_.inverse()*match.scene_from_ego;
                if(delta.translation().norm()>.75||Eigen::AngleAxisd(delta.linear()).angle()>.05236) {
                    fatal_=true;reason_="LOCALIZATION_DRIFT: frozen mission frame no longer matches";closeGate();return;
                }
                if(age(verified_)>=localization_timeout_) {
                    verification_source_gap_s_=verification_confirmations_?std::chrono::duration<double>(job_source_receipt_-verification_candidate_).count():0;
                    if(verification_epoch_!=epoch_||verification_source_gap_s_<=0||verification_source_gap_s_>localization_timeout_)verification_confirmations_=0;
                    verification_epoch_=epoch_;verification_candidate_=job_source_receipt_;
                    if(++verification_confirmations_<3){reason_="CONFIRMING_FLIGHT_VERIFICATION";return;}
                }
            } else {
                if((armed_&&!recovering_reference_)||fatal_)return;
                const Pose delta=candidate_.inverse()*match.scene_from_ego;
                if(!confirmations_||delta.translation().norm()>.25||Eigen::AngleAxisd(delta.linear()).angle()>.035)confirmations_=0;
                candidate_=match.scene_from_ego;guess_=candidate_;++confirmations_;
                if(confirmations_<3){reason_="CONFIRMING_LOCALIZATION";return;}
                scene_from_ego_=candidate_;localized_=true;reason_="LOCALIZED";
            }
            verified_=job_source_receipt_;
            verification_confirmations_=0;
        }catch(const std::exception &error){reason_=std::string("MATCH_ERROR: ")+error.what();}
    }
    void transform() {
        // The offline editor has no relationship to the live vehicle frame.
        // Its wall-time TF would poison a sim-time subscriber's dynamic cache.
        if(mode_=="edit"||now().nanoseconds()<=0)return;
        if(mode_=="inspection"&&!localized_)return;
        const Pose local=mode_=="inspection"?scene_from_ego_.inverse():Pose::Identity();
        const Eigen::Quaterniond q(local.linear());geometry_msgs::msg::TransformStamped msg;
        msg.header.frame_id="ego_map";msg.child_frame_id="inspection_map";msg.header.stamp=now();
        msg.transform.translation.x=local.translation().x();msg.transform.translation.y=local.translation().y();msg.transform.translation.z=local.translation().z();
        msg.transform.rotation.w=q.w();msg.transform.rotation.x=q.x();msg.transform.rotation.y=q.y();msg.transform.rotation.z=q.z();broadcaster_.sendTransform(msg);
    }
    void prior() {
        if(!localized_||fatal_||!telemetryFresh()||age(last_prior_)<.5)return;
        last_prior_=Clock::now();const auto p=odom_->pose.pose.position;const Pose local=scene_from_ego_.inverse();
        auto points=Cloud::Ptr(new Cloud);
        for(const auto &q:*scene_.map) {
            const Eigen::Vector3d v=local*q.getVector3fMap().cast<double>();
            if(std::abs(v.x()-p.x)<40&&std::abs(v.y()-p.y)<40&&std::abs(v.z()-p.z)<25)points->emplace_back(v.x(),v.y(),v.z());
        }
        sensor_msgs::msg::PointCloud2 msg;pcl::toROSMsg(*points,msg);msg.header.frame_id="ego_map";msg.header.stamp=now();prior_pub_->publish(msg);
    }
    nav_msgs::msg::Path routeMessage(const Route &route) {
        nav_msgs::msg::Path message;message.header.frame_id="ego_map";message.header.stamp=now();
        for(const auto &p:route) {geometry_msgs::msg::PoseStamped pose;pose.header=message.header;pose.pose.orientation.w=1;
            pose.pose.position.x=p.x();pose.pose.position.y=p.y();pose.pose.position.z=p.z();message.poses.push_back(pose);}
        return message;
    }
    bool prepareRoutes() {
        if(!require_routes_)return true;
        if(route_job_.valid()&&route_job_.wait_for(0s)==std::future_status::ready) {
            try {auto planned=route_job_.get();if(route_epoch_!=epoch_)return false;
                const auto p=odom_->pose.pose.position;
                if((Eigen::Vector3d(p.x,p.y,p.z)-route_home_).norm()>.5)throw std::runtime_error("Takeoff position moved while planning; reset localization");
                mission_visit_=std::move(planned.visit);routes_=std::move(planned.legs);Route overview;
                std::ostringstream visit_order;
                for(size_t index:mission_visit_.indices)visit_order<<" "<<index+1;
                RCLCPP_INFO(get_logger(),"Mission order (%s, optimal=%s, original task IDs):%s; route=%.3fm, recorded order=%.3fm, includes return home",
                    mission_visit_.method.c_str(),mission_visit_.optimal?"true":"false",visit_order.str().c_str(),
                    mission_visit_.length_m,mission_visit_.recorded_length_m);
                for(const auto &leg:routes_)overview.insert(overview.end(),leg.begin(),leg.end());
                global_route_pub_->publish(routeMessage(overview));reason_="GLOBAL_ROUTES_READY";
            }catch(const std::exception &e){route_failed_=true;route_error_=std::string("GLOBAL_ROUTE_FAILED: ")+e.what();reason_=route_error_;}
        }
        if(!routes_.empty())return true;
        if(route_failed_){reason_=route_error_;return false;}
        if(route_job_.valid()){reason_="PLANNING_GLOBAL_ROUTES";return false;}
        if(armed_&&!(recovering_reference_&&have_home_&&!execution_started_))return false;
        const auto p=odom_->pose.pose.position;route_home_=Eigen::Vector3d(p.x,p.y,p.z);
        if(!have_home_){mission_home_=route_home_;have_home_=true;}
        const Pose scene_from_ego=scene_from_ego_;const auto map=scene_.map;
        const auto points=scene_.waypoints;const Eigen::Vector3d home=mission_home_+Eigen::Vector3d(0,0,2.5);
        const Eigen::Vector3d start=scene_from_ego*home;
        const double resolution=route_resolution_,clearance=route_clearance_,height=route_height_margin_;
        route_epoch_=epoch_;reason_="PLANNING_GLOBAL_ROUTES";
        const auto logger=get_logger();
        const size_t max_points=mission_order_max_points_;
        const double order_timeout=mission_order_timeout_s_;
        route_job_=std::async(std::launch::async,[map,points,start,scene_from_ego,resolution,clearance,height,logger,max_points,order_timeout](){
            RoutePlanner planner(map,resolution,clearance,height);
            auto planned=planner.planMission(start,points,max_points,
                [logger](size_t completed,size_t pairs,const RouteSearchStats &statistics){
                    RCLCPP_INFO(logger,"Mission A* pair %zu/%zu ready: expanded=%zu search_s=%.3f",
                        completed,pairs,statistics.expanded,statistics.elapsed_s);
                },order_timeout);
            const Pose local=scene_from_ego.inverse();
            for(auto &route:planned.legs)for(auto &p:route)p=(local*p).eval();
            return planned;
        });
        return false;
    }
    void activeRoute() {
        if(!require_routes_||routes_.empty()||!active_goal_||!ready())return;
        const auto p=active_goal_->pose.position;const Eigen::Vector3d goal(p.x,p.y,p.z);
        if(active_goal_->header.frame_id!="ego_map")return;
        for(size_t i=active_leg_;i<routes_.size();++i)if((routes_[i].back()-goal).norm()<.05) {
            active_leg_=i;active_route_pub_->publish(routeMessage(routes_[i]));return;
        }
    }
    void mission() {
        if(mission_published_||!localized_||fatal_||!telemetryFresh()||age(verified_)>=localization_timeout_)return;
        if(!prepareRoutes())return;
        const Pose local=scene_from_ego_.inverse();Json order=Json::array();nav_msgs::msg::Path path;path.header.frame_id="ego_map";path.header.stamp=now();
        if(!have_home_){const auto p=odom_->pose.pose.position;mission_home_=Eigen::Vector3d(p.x,p.y,p.z);have_home_=true;}
        geometry_msgs::msg::PoseStamped home;home.header=path.header;home.pose=odom_->pose.pose;
        home.pose.position.x=mission_home_.x();home.pose.position.y=mission_home_.y();home.pose.position.z=mission_home_.z();path.poses.push_back(home);
        auto indices=mission_visit_.indices;
        if(!require_routes_){indices.clear();for(size_t i=0;i<scene_.waypoints.size();++i)indices.push_back(i);}
        for(size_t index:indices) {
            const Eigen::Vector3d q=local*scene_.waypoints.at(index);
            order.push_back({{"ned_n",q.y()},{"ned_e",q.x()},{"ned_d",-q.z()},{"waypoint_id",index+1}});
            geometry_msgs::msg::PoseStamped waypoint;waypoint.header=path.header;waypoint.pose.orientation.w=1;
            waypoint.pose.position.x=q.x();waypoint.pose.position.y=q.y();waypoint.pose.position.z=q.z();path.poses.push_back(waypoint);
        }
        // Existing supervisor separates this explicit current takeoff/home point.
        // Arbitrary takeoff positions must not be replaced by the old ENU origin.
        order.push_back({{"ned_n",home.pose.position.y},{"ned_e",home.pose.position.x},{"ned_d",-home.pose.position.z},{"home",true},
            {"scene_mission_id",scene_.metadata.at("map_id")},{"reference_revision",mission_revision_}});
        std_msgs::msg::String msg;msg.data=order.dump();order_pub_->publish(msg);mission_path_pub_->publish(path);mission_published_=true;recovering_reference_=false;
    }
    void tick() {
        if(mode_=="inspection") {
            bool conflict=false;
            for(const auto &topic:px4_source_topics_) {
                const auto writers=get_publishers_info_by_topic(topic).size();
                if(writers>1) {
                    conflict=true;
                    RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,
                        "PX4_SOURCE_CONFLICT: %s has %zu DDS publishers. Isolate ROS_DOMAIN_ID / UXRCE_DDS_DOM_ID and namespace; reset only after removing the extra source.",
                        topic.c_str(),writers);
                }
            }
            if(conflict&&!px4_source_conflict_) {
                source_fault_latched_=true;++epoch_;localized_=false;mission_published_=false;routes_.clear();
                live_.clear();verified_={};confirmations_=0;recovering_reference_=false;closeGate();
            }
            if(conflict) {fatal_=true;reason_="PX4_SOURCE_CONFLICT: multiple PX4 publishers share this namespace";}
            px4_source_conflict_=conflict;
        }
        if(saving_&&!save_job_.valid()&&age(save_started_)>20) {
            save_client_->remove_pending_request(save_request_id_);saving_=false;reason_="BACKEND_SAVE_TIMEOUT";
        }
        if(save_job_.valid()&&save_job_.wait_for(0s)==std::future_status::ready) {
            try {auto saved=save_job_.get();saved.waypoints=scene_.waypoints;scene_=std::move(saved);have_scene_=true;publishMap(scene_.map);selected();reason_="MAP_SAVED";}
            catch(const std::exception &error){reason_=std::string("SAVE_FAILED: ")+error.what();}saving_=false;
        }
        if(mode_=="mapping"&&!frozen_&&!selecting_&&age(last_snapshot_)>snapshot_interval_)snapshot();
        result();transform();
        if(mode_=="inspection"&&!localized_&&have_guess_&&btc_seed_active_&&
           age(btc_seed_receipt_)>15&&!match_job_.valid()) {
            have_guess_=false;confirmations_=0;btc_seed_active_=false;
            reason_=seedLabel()+"_SEED_NOT_CONFIRMED: requesting another global candidate";
        }
        if(mode_=="inspection"&&!fatal_&&age(reference_changed_)>=2&&telemetryFresh()&&age(live_receipt_)<1&&
           age(last_job_)>=1&&!match_job_.valid()&&last_cloud_stamp_!=job_cloud_stamp_) {
            if(!have_guess_) {
                if(globalSeedBackend())reason_=armed_?
                    "WAIT_DISARMED_"+seedLabel()+"_GLOBAL_SEED: no verified reset seed":"WAIT_"+seedLabel()+"_GLOBAL_SEED";
                else try{guess_=geographicGuess(scene_.metadata.at("px4_reference"),reference_);have_guess_=true;}catch(const std::exception &error){reason_=error.what();}
            }
            const auto &v=odom_->twist.twist.linear;
            if(have_guess_&&(localized_||((!armed_||recovering_reference_)&&std::sqrt(v.x*v.x+v.y*v.y+v.z*v.z)<.5))) {
                auto source=Cloud::Ptr(new Cloud);for(const auto &part:live_)*source+=*part;
                const auto map=scene_.map;const auto coverage=(localization_backend_=="sc_seeded")?scene_.coverage:std::shared_ptr<const SceneCoverage>{};const Pose guess=localized_?scene_from_ego_:guess_;
                const auto &p=odom_->pose.pose.position;const Eigen::Vector3d center(p.x,p.y,p.z);
                job_center_=center;
                job_epoch_=epoch_;job_cloud_stamp_=last_cloud_stamp_;job_source_receipt_=live_receipt_;last_job_=Clock::now();
                const bool monitoring=localized_;
                const bool recovering=monitoring&&age(verified_)>=localization_timeout_&&(!armed_||(have_execution_state_&&!execution_enabled_))&&
                    std::sqrt(v.x*v.x+v.y*v.y+v.z*v.z)<.2;
                match_job_=std::async(std::launch::async,[source,map,coverage,guess,center,monitoring,recovering](){
                    return recovering?recoverCloud(source,map,guess,center,coverage.get()):
                           monitoring?verifyCloud(source,map,guess,center,coverage.get()):
                                      registerCloud(source,map,guess,center,coverage.get());});
            }
        }
        if(mode_=="inspection"){prior();mission();activeRoute();}
        localizationContext();
        const bool allowed=ready();
        if(mode_=="inspection"&&allowed!=reported_ready_) {
            RCLCPP_INFO(get_logger(),
                "Scene gate %s: reason=%s verified_age=%.3fs (max %.3f) odom_age=%.3fs status_age=%.3fs position_age=%.3fs",
                allowed?"OPEN":"CLOSED",reason_.c_str(),age(verified_),localization_timeout_,
                age(odom_receipt_),age(status_receipt_),age(position_receipt_));
            reported_ready_=allowed;
        }
        if(mode_=="inspection") {
            std_msgs::msg::Bool gate;gate.data=allowed;ready_pub_->publish(gate);
            std_msgs::msg::String tracking;tracking.data=allowed?"TRACKING_OK":"CALIBRATING_REFERENCE";history_status_pub_->publish(tracking);
        }
        if(mode_=="inspection"&&reason_!=reported_reason_) {
            if(reason_.rfind("GLOBAL_ROUTE_FAILED",0)==0||fatal_)RCLCPP_WARN(get_logger(),"Inspection blocked: %s",reason_.c_str());
            else RCLCPP_INFO(get_logger(),"Inspection state: %s",reason_.c_str());
            reported_reason_=reason_;
        }
        Json visit_order=Json::array();
        if(!routes_.empty())for(size_t index:mission_visit_.indices)visit_order.push_back(index+1);
        Json detail={{"mode",mode_},{"ready",allowed},{"reason",reason_},{"map_saved",have_scene_},{"armed",armed_},{"task_saved",frozen_||scene_.metadata.value("finalized",false)},{"map_id",scene_.metadata.value("map_id",std::string())},
            {"mission_visit_order",visit_order},{"mission_order_method",routes_.empty()?"":mission_visit_.method},
            {"mission_order_optimal",!routes_.empty()&&mission_visit_.optimal},
            {"mission_order_max_points",mission_order_max_points_},
            {"mission_order_timeout_s",mission_order_timeout_s_},
            {"mission_route_length_m",routes_.empty()?0.:mission_visit_.length_m},
            {"recorded_route_length_m",routes_.empty()?0.:mission_visit_.recorded_length_m},
            {"waypoints",scene_.waypoints.size()},{"save_busy",saving_},{"localized",localized_},{"confirmations",confirmations_},
            {"localization_backend",localization_backend_},
            {"recovering_reference",recovering_reference_},{"execution_started",execution_started_},
            {"verification_metric",quality_.metric},{"euclidean_rms",quality_.euclidean_rms},
            {"historical_coverage_available",bool(scene_.coverage)},
            {"coverage_fraction",quality_.coverage_fraction},{"raw_overlap",quality_.raw_overlap},
            {"surface_correction_m",quality_.correction_m},{"surface_correction_deg",quality_.correction_rad*180./3.141592653589793},
            {"surface_support",quality_.surface_support},
            {"surface_sample_points",quality_.surface_sample_points},
            {"near_map_points",quality_.near_map_points},
            {"valid_source_normals",quality_.valid_source_normals},
            {"valid_target_normals",quality_.valid_target_normals},
            {"aligned_surface_normals",quality_.aligned_surface_normals},
            {"matched_surface_points",quality_.matched_surface_points},
            {"directional_overlap",quality_.directional_overlap},
            {"verification_confirmations",verification_confirmations_},
            {"recovery_confirmations",recovery_confirmations_},{"reference_revision",mission_revision_},
            {"match_source_age_s",match_source_age_s_},{"recovery_source_gap_s",recovery_source_gap_s_},
            {"verification_source_gap_s",verification_source_gap_s_},
            {"px4_source_conflict",px4_source_conflict_},{"source_fault_latched",source_fault_latched_},
            {"require_lio_ev_health",require_lio_ev_health_},{"lio_ev_healthy",lio_ev_healthy_&&age(lio_ev_receipt_)<1},
            {"lio_stable_s",lio_stable_since_.time_since_epoch().count()?age(lio_stable_since_):0.},
            {"lio_stabilization_required_s",lio_stabilization_s_},{"lio_initialization_ready",lioReady()},
            {"global_route_ready",!routes_.empty()},{"global_route_legs",routes_.size()},{"verification_age_s",age(verified_)},{"rms",quality_.rms},{"overlap",quality_.overlap},{"geometry",quality_.geometry}};
        std_msgs::msg::String status;status.data=detail.dump();status_pub_->publish(status);
    }
public:
    explicit SceneNode(const rclcpp::NodeOptions &options=rclcpp::NodeOptions()):Node("inspection_scene",options),store_(declare_parameter<std::string>("scene_directory","/tmp/inspection_scene")),
        tf_(get_clock()),listener_(tf_),broadcaster_(*this),static_broadcaster_(*this) {
        require_routes_=declare_parameter<bool>("require_global_routes",false);
        route_resolution_=declare_parameter<double>("global_resolution",.5);
        route_clearance_=declare_parameter<double>("global_clearance",.8);
        route_height_margin_=declare_parameter<double>("global_height_margin",5.0);
        const auto max_points=declare_parameter<int>("mission_order_max_points",default_mission_order_max_points);
        if(max_points<1||max_points>static_cast<int>(maximum_mission_order_points))
            throw std::invalid_argument("mission_order_max_points must be between 1 and 50");
        mission_order_max_points_=static_cast<size_t>(max_points);
        mission_order_timeout_s_=declare_parameter<double>("mission_order_timeout_s",2.);
        if(!std::isfinite(mission_order_timeout_s_)||mission_order_timeout_s_<.01||mission_order_timeout_s_>60)
            throw std::invalid_argument("mission_order_timeout_s must be between 0.01 and 60");
        if(!std::isfinite(route_resolution_)||route_resolution_<.2||route_resolution_>2||
           !std::isfinite(route_clearance_)||route_clearance_<.5||route_clearance_>5||
           !std::isfinite(route_height_margin_)||route_height_margin_<0||route_height_margin_>30)
            throw std::invalid_argument("Invalid global route parameters");
        mode_=declare_parameter<std::string>("mode","edit");backend_file_=declare_parameter<std::string>("backend_map_file","");
        if(mode_!="mapping"&&mode_!="inspection"&&mode_!="edit")throw std::invalid_argument("Invalid scene mode");
        snapshot_interval_=declare_parameter<double>("snapshot_interval_s",30.);
        localization_timeout_=declare_parameter<double>("localization_timeout_s",5.);
        localization_backend_=declare_parameter<std::string>("localization_backend","local_icp");
        require_lio_ev_health_=declare_parameter<bool>("require_lio_ev_health",false);
        lio_stabilization_s_=declare_parameter<double>("lio_stabilization_s",5.0);
        if(!std::isfinite(lio_stabilization_s_)||lio_stabilization_s_<2||lio_stabilization_s_>30)
            throw std::invalid_argument("Invalid LIO stabilization duration");
        btc_candidate_max_age_=declare_parameter<double>("btc_candidate_max_age_s",60.);
        if((localization_backend_!="local_icp"&&!globalSeedBackend())||
           !std::isfinite(btc_candidate_max_age_)||btc_candidate_max_age_<1||btc_candidate_max_age_>120)
            throw std::invalid_argument("Invalid localization backend/candidate age");
        declare_parameter<double>("waypoint_height",5.);declare_parameter<bool>("height_relative_to_click",true);
        if(!std::isfinite(snapshot_interval_)||snapshot_interval_<5||!std::isfinite(localization_timeout_)||localization_timeout_<2||localization_timeout_>30)
            throw std::invalid_argument("Invalid scene timing");
        session_=std::make_unique<SessionLock>(mode_,store_.directory());
        const auto qos=rclcpp::QoS(1).reliable().transient_local();
        map_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/inspection_scene/map",qos);
        selected_pub_=create_publisher<nav_msgs::msg::Path>("/inspection_scene/waypoints",qos);
        markers_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("/inspection_scene/markers",qos);
        status_pub_=create_publisher<std_msgs::msg::String>("/inspection_scene/status",qos);
        if(mode_=="inspection") {
            localization_context_pub_=create_publisher<std_msgs::msg::String>("/inspection_scene/localization_context",qos);
            if(globalSeedBackend())global_candidate_sub_=create_subscription<std_msgs::msg::String>(
                "/inspection_scene/global_candidate",10,std::bind(&SceneNode::globalCandidate,this,std::placeholders::_1));
            execution_sub_=create_subscription<std_msgs::msg::Bool>("/ego/enabled",qos,
                [this](std_msgs::msg::Bool::ConstSharedPtr m){have_execution_state_=true;execution_enabled_=m->data;execution_started_=execution_started_||m->data;});
            prior_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/inspection_scene/prior_local",qos);
            global_route_pub_=create_publisher<nav_msgs::msg::Path>("/global_path",qos);
            active_route_pub_=create_publisher<nav_msgs::msg::Path>("/inspection_scene/active_route",qos);
            active_goal_sub_=create_subscription<geometry_msgs::msg::PoseStamped>("/mission/active_waypoint",qos,
                [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){active_goal_=m;activeRoute();});
            mission_path_pub_=create_publisher<nav_msgs::msg::Path>("/mission/waypoints_path",qos);
            history_status_pub_=create_publisher<std_msgs::msg::String>("/inspection_scene/history_status",qos);
            order_pub_=create_publisher<std_msgs::msg::String>("/mission/waypoints_order",qos);
            ready_pub_=create_publisher<std_msgs::msg::Bool>("/inspection_scene/ready",qos);
        }
        // Announce the saved-map root for RViz before localization, WITHOUT
        // inventing a connection to the current vehicle/odometry tree.
        geometry_msgs::msg::TransformStamped origin;origin.header.frame_id="inspection_map";
        origin.child_frame_id="inspection_map_origin";origin.header.stamp=now();origin.transform.rotation.w=1;
        static_broadcaster_.sendTransform(origin);closeGate();
        save_client_=create_client<Trigger>("/fastlio/save_global_map");
        const auto ns=declare_parameter<std::string>("px4_namespace","");
        px4_source_topics_={
            px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleLocalPosition>(ns,"/fmu/out/vehicle_local_position"),
            px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleStatus>(ns,"/fmu/out/vehicle_status"),
            px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleOdometry>(ns,"/fmu/out/vehicle_odometry")};
        if(mode_!="edit") {
            position_sub_=create_subscription<px4_msgs::msg::VehicleLocalPosition>(px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleLocalPosition>(ns,"/fmu/out/vehicle_local_position"),rclcpp::SensorDataQoS(),std::bind(&SceneNode::position,this,std::placeholders::_1));
            vehicle_sub_=create_subscription<px4_msgs::msg::VehicleStatus>(px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleStatus>(ns,"/fmu/out/vehicle_status"),rclcpp::SensorDataQoS(),[this](px4_msgs::msg::VehicleStatus::ConstSharedPtr m){armed_=m->arming_state==m->ARMING_STATE_ARMED;have_status_=true;status_receipt_=Clock::now();});
            odom_sub_=create_subscription<Odom>("/ego/odom",rclcpp::SensorDataQoS(),[this](Odom::ConstSharedPtr m){try{if(m->header.frame_id!="ego_map")return;pose(m->pose.pose);odom_=m;odom_receipt_=Clock::now();}catch(const std::exception&){}});
        }
        if(mode_=="inspection"&&require_lio_ev_health_) {
            const auto ev_qos=rclcpp::QoS(1).reliable().transient_local();
            lio_ev_status_sub_=create_subscription<std_msgs::msg::String>(
                "/lio/px4_ev_bridge_status",ev_qos,
                [this](std_msgs::msg::String::ConstSharedPtr m){
                    const bool healthy=validLioEvStatus(m->data);
                    // A missing heartbeat breaks the continuous stabilization window,
                    // even if the next status is healthy.
                    const bool gap=age(lio_ev_receipt_)>=1.;
                    if(healthy&&(!lio_ev_healthy_||gap))lio_stable_since_=Clock::now();
                    if(!healthy)lio_stable_since_={};
                    lio_ev_healthy_=healthy;
                    lio_ev_receipt_=Clock::now();
                });
        }
        if(mode_=="inspection")
            live_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("/merged_pointcloud",rclcpp::SensorDataQoS(),std::bind(&SceneNode::cloud,this,std::placeholders::_1));
        click_sub_=create_subscription<geometry_msgs::msg::PointStamped>("/clicked_point",10,std::bind(&SceneNode::click,this,std::placeholders::_1));
        initial_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose",10,std::bind(&SceneNode::initial,this,std::placeholders::_1));
        backend_status_sub_=create_subscription<std_msgs::msg::String>("/fastlio/global_status",qos,[this](std_msgs::msg::String::ConstSharedPtr m){backend_good_=m->data=="TRACKING_OK";});
        mapping_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("/fastlio/global_map",qos,[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){if(mode_=="mapping"&&!frozen_&&!selecting_&&m->header.frame_id=="ego_map"){auto output=*m;output.header.frame_id="inspection_map";map_pub_->publish(output);}});
        if(mode_!="mapping") {scene_=store_.load(mode_=="inspection");have_scene_=true;publishMap(scene_.map);selected();}
        else if(std::filesystem::exists(store_.directory()/"scene.json"))throw std::runtime_error("Existing scene: use edit/inspection or choose a NEW scene_name");
        const auto service=[this](const std::string &name,auto callback){services_.push_back(create_service<Trigger>("/inspection_scene/"+name,[this,callback](const std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response> response){try{callback(*response);}catch(const std::exception &e){response->success=false;response->message=e.what();reason_=response->message;}}));};
        service("save_map",[this](Trigger::Response &r){if(mode_!="mapping"||frozen_){r.success=have_scene_;r.message="Scene map is already fixed";return;}snapshot();r.success=saving_;r.message=saving_?"Save requested; wait for map_saved=true and save_busy=false on /inspection_scene/status":reason_;});
        service("save_mission",[this](Trigger::Response &r){if(mode_=="inspection"||!have_scene_||saving_)throw std::runtime_error("Open mapping/edit and wait for a completed map snapshot");store_.saveMission(scene_,scene_.waypoints);frozen_=true;publishMap(scene_.map);reason_="MISSION_SAVED";r.success=true;r.message="Saved map-bound mission; restart in auto/inspection mode to relocalize before flight";});
        service("undo_waypoint",[this](Trigger::Response &r){if(mode_=="inspection"||frozen_)throw std::runtime_error("Task is read-only; restart in edit mode");if(!scene_.waypoints.empty())scene_.waypoints.pop_back();if(scene_.waypoints.empty())selecting_=false;selected();r.success=true;});
        service("clear_waypoints",[this](Trigger::Response &r){if(mode_=="inspection"||frozen_)throw std::runtime_error("Task is read-only; restart in edit mode");scene_.waypoints.clear();selecting_=false;selected();r.success=true;});
        service("reset_localization",[this](Trigger::Response &r){if(px4_source_conflict_)throw std::runtime_error("PX4_SOURCE_CONFLICT: remove the extra PX4 publisher before resetting");if(mode_!="inspection"||!have_status_||age(status_receipt_)>=2||armed_)throw std::runtime_error("Reset requires fresh DISARMED PX4 status in inspection mode");source_fault_latched_=false;fatal_=false;localized_=false;mission_published_=false;routes_.clear();route_failed_=false;active_leg_=0;have_guess_=false;confirmations_=0;have_home_=false;execution_started_=false;recovering_reference_=false;++epoch_;live_.clear();last_cloud_stamp_=job_cloud_stamp_=0;verified_={};closeGate();r.success=true;reason_="RELOCALIZING";});
        timer_=create_wall_timer(100ms,std::bind(&SceneNode::tick,this));
        RCLCPP_INFO(get_logger(),"Scene %s: mode=%s. Mapping/edit never publishes flight commands.",store_.directory().c_str(),mode_.c_str());
    }
};
}
#ifndef INSPECTION_SCENE_REGRESSION
int main(int argc,char **argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<inspection_scene::SceneNode>());}catch(const std::exception &e){std::cerr<<"inspection_scene: "<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
#endif
