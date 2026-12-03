// The global map backend never publishes a control pose or changes any TF.
// Bounded cloud cache + on-disk keyframes keep historical points out of RAM.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <px4_slam_ego_bridge/verified_loop.hpp>
#include <px4_slam_ego_bridge/native_lio_map_frame.hpp>
#include <filesystem>
#include <fstream>
#include <deque>
#include <map>
#include <chrono>
#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <sstream>

namespace px4_slam_ego_bridge {
class FastlioGlobalMapper:public rclcpp::Node {
#ifdef FASTLIO_GLOBAL_REGRESSION
    friend class GlobalMapperRegression;
#endif
    using Odom=nav_msgs::msg::Odometry;
    KeyframeGraph graph_;std::deque<Odom::ConstSharedPtr> odometry_,reference_;
    std::map<size_t,MappingCloud::Ptr> cache_;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr pending_;
    Pose3 alignment_=Pose3::Identity();Eigen::Vector3d body_translation_;
    bool aligned_=false,fatal_=false,trusted_=false,auto_save_=true,frontend_seen_=false,frontend_healthy_=false;
    bool native_offline_mode_=false;
    bool wait_for_mapping_startup_=false,mapping_startup_ready_=false;
    double mapping_start_stamp_=-1.0;
    Eigen::Matrix3d base_from_imu_=Eigen::Matrix3d::Identity();double good_since_=-1,last_keyframe_=-1,last_loop_=-1;
    int good_frames_=0;bool component_break_pending_=false;double component_break_stamp_=-1;uint64_t local_map_revision_=0;
    rclcpp::Subscription<std_msgs::msg::UInt64MultiArray>::SharedPtr revision_sub_;
    size_t frozen_=0,loops_=0,pending_loop_=SIZE_MAX,pending_loop_frame_=SIZE_MAX;
    Pose3 pending_loop_correction_=Pose3::Identity();
    MappingCloud::Ptr frozen_map_=std::make_shared<MappingCloud>();
    double leaf_=.5,last_published_=-1,keyframe_distance_=1.5,max_cloud_range_=30.;
    size_t overview_limit_=500000;std::filesystem::path directory_;std::string save_path_,last_status_,frame_="ego_map",native_frame_;
    std::chrono::steady_clock::time_point received_,last_process_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_,reference_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr alignment_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mapping_startup_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_,diagnostics_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service_;
    rclcpp::TimerBase::SharedPtr timer_;
    static double stamp(const builtin_interfaces::msg::Time &time){return time.sec+time.nanosec*1e-9;}
    static Pose3 pose(const geometry_msgs::msg::Pose &msg) {
        const auto &q=msg.orientation;Pose3 p=Pose3::Identity();
        Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
        if(!rotation.coeffs().allFinite()||std::fabs(rotation.norm()-1)>.01) {p.matrix().setConstant(NAN);return p;}
        p.linear()=rotation.normalized().toRotationMatrix();
        p.translation()<<msg.position.x,msg.position.y,msg.position.z;return p;
    }
    static void push(std::deque<Odom::ConstSharedPtr> &buffer,const Odom::ConstSharedPtr &msg) {
        if(!buffer.empty()&&stamp(msg->header.stamp)<stamp(buffer.back()->header.stamp))return;
        buffer.push_back(msg);while(buffer.size()>600)buffer.pop_front();
    }
    static Odom::ConstSharedPtr match(const std::deque<Odom::ConstSharedPtr> &buffer,double time,double max_dt=.06) {
        Odom::ConstSharedPtr best;double distance=max_dt;
        for(auto it=buffer.rbegin();it!=buffer.rend();++it) {const double dt=std::fabs(stamp((*it)->header.stamp)-time);
            if(dt<distance){best=*it;distance=dt;}if(stamp((*it)->header.stamp)<time-max_dt)break;}
        return best;
    }
    void status(const std::string &value) {
        if(value!=last_status_)RCLCPP_WARN(get_logger(),"GLOBAL_MAP %s",value.c_str());
        last_status_=value;std_msgs::msg::String msg;msg.data=value;status_pub_->publish(msg);
    }
    void degrade(const std::string &why) {trusted_=false;good_frames_=0;good_since_=-1;status("DEGRADED: "+why);}
    bool verifyRecovery(double time) {
        if(trusted_)return true;
        if(good_since_<0)good_since_=time;
        ++good_frames_;
        if(time-good_since_<.5||good_frames_<6){status("RECOVERY_VERIFY");return false;}
        trusted_=true;status("TRACKING_OK");return true;
    }
    MappingCloud::Ptr cloud(size_t id) {
        const auto found=cache_.find(id);if(found!=cache_.end())return found->second;
        auto result=std::make_shared<MappingCloud>();
        if(pcl::io::loadPCDFile((directory_/(std::to_string(id)+".pcd")).string(),*result)<0)throw std::runtime_error("Keyframe archive missing");
        return result;
    }
    static MappingCloud::Ptr voxel(const MappingCloud::Ptr &input,double leaf) {
        auto result=std::make_shared<MappingCloud>();if(input->empty())return result;
        pcl::VoxelGrid<pcl::PointXYZ> filter;filter.setInputCloud(input);filter.setLeafSize(leaf,leaf,leaf);filter.filter(*result);return result;
    }
    void trimPreview(MappingCloud::Ptr &preview) {
        preview=voxel(preview,leaf_);
        while(preview->size()>overview_limit_) {leaf_*=2;preview=voxel(preview,leaf_);frozen_map_=voxel(frozen_map_,leaf_);}
    }
    void tryLoop(size_t id) {
        if(id<30||graph_.frames[id].stamp-last_loop_<5)return;
        last_loop_=graph_.frames[id].stamp;
        size_t candidate=SIZE_MAX;double distance=3.;
        for(size_t i=0;i+25<id;++i) {
            if(graph_.frames[id].stamp-graph_.frames[i].stamp<25)continue;
            const double d=(graph_.frames[i].pose.translation()-graph_.frames[id].pose.translation()).norm();
            if(d<distance){distance=d;candidate=i;}
        }
        if(candidate==SIZE_MAX){pending_loop_=SIZE_MAX;return;}
        const Pose3 initial=graph_.frames[candidate].pose.inverse()*graph_.frames[id].pose;
        const auto result=verifyLoop(cloud(id),cloud(candidate),initial);
        if(!result.accepted){pending_loop_=SIZE_MAX;return;}
        const Pose3 closed_pose=graph_.frames[candidate].pose*result.relative;
        const auto &current=graph_.frames[id];
        if(current.reference) {
            const Eigen::Vector3d error=closed_pose.translation()-*current.reference;
            const double nis=(error.array().square()/current.variance.array()).sum();
            if(error.norm()>.75||!std::isfinite(nis)||nis>16.266) {pending_loop_=SIZE_MAX;return;}
        }
        const Pose3 correction=closed_pose*current.pose.inverse();
        // Independent observations at distinct keyframes must agree; the same
        // wall seen twice in one scan cannot certify a loop.
        if(pending_loop_!=SIZE_MAX&&id!=pending_loop_frame_&&
           (graph_.frames[candidate].pose.translation()-graph_.frames[pending_loop_].pose.translation()).norm()<3&&
           (pending_loop_correction_.translation()-correction.translation()).norm()<.3&&
           KeyframeGraph::rotationLog(pending_loop_correction_.linear().transpose()*correction.linear()).norm()<.05) {
            GraphEdge edge;edge.first=candidate;edge.second=id;edge.relative=result.relative;edge.loop=true;
            edge.sigma.head<3>().setConstant(.08);edge.sigma.tail<3>().setConstant(.03);
            graph_.edges.push_back(edge);++loops_;pending_loop_=SIZE_MAX;
            RCLCPP_INFO(get_logger(),"Verified loop %zu -> %zu overlap=%.3f geometry=%.4f",candidate,id,result.overlap,result.geometry_ratio);
        } else {pending_loop_=candidate;pending_loop_frame_=id;pending_loop_correction_=correction;}
    }
    void publish(double time) {
        if(last_published_>=0&&time-last_published_<1)return;
        last_published_=time;
        auto complete=std::make_shared<MappingCloud>(*frozen_map_);
        for(const auto &[id,body]:cache_) {MappingCloud transformed;pcl::transformPointCloud(*body,transformed,graph_.frames[id].pose.matrix().cast<float>());*complete+=transformed;}
        trimPreview(complete);sensor_msgs::msg::PointCloud2 msg;pcl::toROSMsg(*complete,msg);
        msg.header.frame_id=frame_;msg.header.stamp=rclcpp::Time(static_cast<int64_t>(time*1e9));map_pub_->publish(msg);
        nav_msgs::msg::Path path;path.header=msg.header;
        const size_t start=graph_.frames.size()>5000?graph_.frames.size()-5000:0;
        for(size_t i=start;i<graph_.frames.size();++i) {geometry_msgs::msg::PoseStamped p;p.header=path.header;
            const auto &f=graph_.frames[i];p.pose.position.x=f.pose.translation().x();p.pose.position.y=f.pose.translation().y();p.pose.position.z=f.pose.translation().z();
            Eigen::Quaterniond q(f.pose.linear());p.pose.orientation.w=q.w();p.pose.orientation.x=q.x();p.pose.orientation.y=q.y();p.pose.orientation.z=q.z();path.poses.push_back(p);}
        path_pub_->publish(path);
        std_msgs::msg::String detail;detail.data="keyframes="+std::to_string(graph_.frames.size())+" cached_clouds="+std::to_string(cache_.size())+
            " overview_points="+std::to_string(complete->size())+" overview_leaf_m="+std::to_string(leaf_)+" verified_loops="+std::to_string(loops_)+" archive="+directory_.string();
        diagnostics_pub_->publish(detail);RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),5000,"%s",detail.data.c_str());
    }
    void localMapRevision(std_msgs::msg::UInt64MultiArray::ConstSharedPtr m) {
        if(!m||m->data.size()!=2||!m->data[0]||m->data[1]<=local_map_revision_)return;
        local_map_revision_=m->data[1];component_break_stamp_=m->data[0]*1e-9;component_break_pending_=true;pending_loop_=SIZE_MAX;
        degrade("LOCAL_SUBMAP_RECOVERY");
    }
    void frontendStatus(std_msgs::msg::String::ConstSharedPtr m) {
        if(!m)return;
        frontend_seen_=true;frontend_healthy_=m->data=="TRACKING_OK";
        if(m->data.rfind("STOPPED",0)==0) {fatal_=true;status(m->data);}
        else if(!frontend_healthy_&&aligned_)degrade("FRONTEND_UNTRUSTED: "+m->data);
    }
    void mappingStartupStatus(std_msgs::msg::String::ConstSharedPtr msg) {
        if(!msg)return;
        std::istringstream input(msg->data);std::string phase,field;int64_t start_ns=0;
        input>>phase;
        while(input>>field)if(field.rfind("start_stamp_ns=",0)==0) {
            try {size_t used=0;const auto number=field.substr(15);start_ns=std::stoll(number,&used);
                if(used!=number.size())start_ns=0;
            }catch(const std::exception &){start_ns=0;}
        }
        const bool ready=phase=="MAPPING_ACTIVE"&&start_ns>0;
        if(!ready||!mapping_startup_ready_)pending_.reset();
        mapping_startup_ready_=ready;
        if(ready)mapping_start_stamp_=start_ns*1e-9;
    }
    void process() {
        if(fatal_)return;
        if(wait_for_mapping_startup_&&!mapping_startup_ready_) {
            pending_.reset();status("WAIT_LIO_STABLE_FOR_MAPPING");return;
        }
        if(!aligned_){status(native_offline_mode_ ? "WAIT_NATIVE_LIO_FRAME" : "CALIBRATING_REFERENCE");return;}
        if(!frontend_seen_||!frontend_healthy_) {pending_.reset();return;}
        if(!pending_) {
            if(received_.time_since_epoch().count()&&std::chrono::duration<double>(std::chrono::steady_clock::now()-received_).count()>2)degrade("BODY_CLOUD_STALE");
            return;
        }
        auto msg=pending_;pending_.reset();
        const double time=stamp(msg->header.stamp);
        if(wait_for_mapping_startup_&&time<mapping_start_stamp_)return;
        if(time<=0||msg->header.frame_id!="body") {degrade("INVALID_BODY_CLOUD_FRAME_OR_TIME");return;}
        if(time<=last_keyframe_)return;
        auto odom=match(odometry_,time,.015);
        auto reference=native_offline_mode_ ? Odom::ConstSharedPtr{} : match(reference_,time);
        if(!odom||(!native_offline_mode_&&!reference)){degrade("WAIT_TIME_MATCHED_ODOMETRY");return;}
        const Pose3 native=alignment_*pose(odom->pose.pose);
        const Pose3 refpose=native_offline_mode_ ? native : pose(reference->pose.pose);
        if(odom->header.frame_id!=native_frame_||
           (!native_offline_mode_ && reference->header.frame_id!=frame_)||
           !native.matrix().allFinite()||!refpose.matrix().allFinite()) {degrade("INVALID_POSE_OR_FRAME");return;}
        const bool new_component=component_break_pending_&&time>=component_break_stamp_;
        Pose3 predicted=graph_.frames.empty()||new_component?native:graph_.frames.back().pose*graph_.frames.back().native.inverse()*native;
        // Materialize both branches into Eigen::Vector3d. Their lazy Eigen
        // expression types differ (translation block vs sum/product), and
        // the conditional operator cannot infer a common expression type.
        const Eigen::Vector3d reference_position = native_offline_mode_
            ? Eigen::Vector3d(native.translation())
            : Eigen::Vector3d(refpose.translation() + refpose.linear() * body_translation_);
        if(new_component)predicted.translation()=reference_position;
        Eigen::Vector3d variance=Eigen::Vector3d::Constant(.04);
        if(!native_offline_mode_)for(int i=0;i<3;++i) {
            const double v=reference->pose.covariance[i*7];
            if(!std::isfinite(v)||v<0||v>1){degrade("REFERENCE_COVARIANCE");return;}
            variance[i]=std::max(.04,v);
        }
        const Eigen::Vector3d error=reference_position-predicted.translation();
        const double nis=(error.array().square()/(variance.array()+.25)).sum();
        if(error.norm()>3||nis>16.266){degrade("GLOBAL_POSE_DISAGREEMENT");return;}
        if(!verifyRecovery(time))return;
        if(!new_component&&!graph_.frames.empty()&&time-last_keyframe_<2&&
           (native.translation()-graph_.frames.back().native.translation()).norm()<keyframe_distance_&&
           KeyframeGraph::rotationLog(graph_.frames.back().native.linear().transpose()*native.linear()).norm()<.17) {publish(time);return;}
        if(last_keyframe_>=0&&time-last_keyframe_<.5)return;
        auto raw=std::make_shared<MappingCloud>();pcl::fromROSMsg(*msg,*raw);
        auto filtered=std::make_shared<MappingCloud>();
        for(const auto &p:*raw)if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&p.getVector3fMap().norm()<=max_cloud_range_)filtered->push_back(p);
        filtered=voxel(filtered,.25);if(filtered->size()<100){degrade("TOO_FEW_KEYFRAME_POINTS");return;}
        if(filtered->size()>8000) {auto bounded=std::make_shared<MappingCloud>();const size_t stride=(filtered->size()+7999)/8000;for(size_t i=0;i<filtered->size();i+=stride)bounded->push_back((*filtered)[i]);filtered=bounded;}
        GraphFrame frame;frame.native=native;frame.pose=predicted;frame.reference=reference_position;frame.variance=variance;frame.stamp=time;
        const size_t id=graph_.frames.size();
        if(id==0)frame.pose.translation()=reference_position; // Establish the global gauge once.
        const auto file=directory_/(std::to_string(id)+".pcd"),temporary=directory_/(std::to_string(id)+".tmp");
        if(pcl::io::savePCDFileBinary(temporary.string(),*filtered)<0)throw std::runtime_error("Cannot save keyframe (disk full)");
        std::filesystem::rename(temporary,file);graph_.frames.push_back(frame);cache_[id]=filtered;
        if(id&&!new_component) {GraphEdge edge;edge.first=id-1;edge.second=id;edge.relative=graph_.frames[id-1].native.inverse()*native;
            edge.sigma.head<3>().setConstant(.10);edge.sigma.tail<3>().setConstant(.03);graph_.edges.push_back(edge);}
        const auto frames_before=graph_.frames;
        const auto edges_before=graph_.edges.size(),loops_before=loops_;tryLoop(id);
        if(!graph_.optimize()) {
            graph_.edges.resize(edges_before);loops_=loops_before;
            if(!graph_.optimize()) {
                graph_.frames.pop_back();if(id&&!new_component)graph_.edges.pop_back();cache_.erase(id);
                std::filesystem::remove(file);degrade("OPTIMIZATION_REJECTED");return;
            }
        }
        if((graph_.frames.back().pose.translation()-reference_position).norm()>.75) {
            graph_.edges.resize(edges_before);if(id&&!new_component)graph_.edges.pop_back();
            graph_.frames=frames_before;graph_.frames.pop_back();cache_.erase(id);std::filesystem::remove(file);
            loops_=loops_before;degrade("OPTIMIZED_POSE_DISAGREEMENT");return;
        }
        // Frozen keyframes no longer participate as variables. Their full body
        // clouds stay on disk; only an adaptive global preview stays resident.
        const size_t first=graph_.frames.size()>graph_.window?graph_.frames.size()-graph_.window:0;
        while(frozen_<first) {MappingCloud world;pcl::transformPointCloud(*cloud(frozen_),world,graph_.frames[frozen_].pose.matrix().cast<float>());
            *frozen_map_+=world;cache_.erase(frozen_++);frozen_map_=voxel(frozen_map_,leaf_);trimPreview(frozen_map_);}
        // Edges whose endpoints are both fixed add only a constant cost.
        graph_.edges.erase(std::remove_if(graph_.edges.begin(),graph_.edges.end(),[first](const auto &e){return e.first<first&&e.second<first;}),graph_.edges.end());
        // Append a pose journal for the variable window; the last record for a
        // keyframe is authoritative, including changes made by a later loop.
        std::ofstream poses(directory_/"poses.txt",std::ios::app);poses.precision(17);
        for(size_t i=first;i<graph_.frames.size();++i) {const auto &f=graph_.frames[i];
            Eigen::Quaterniond q(f.pose.linear());poses<<i<<' '<<f.stamp<<' '<<f.pose.translation().transpose()<<' '<<q.w()<<' '<<q.vec().transpose()<<'\n';}
        if(!poses)RCLCPP_ERROR(get_logger(),"Keyframe pose journal write failed");
        if(new_component)component_break_pending_=false;
        last_keyframe_=time;last_process_=std::chrono::steady_clock::now();status(trusted_?"TRACKING_OK":"DEGRADED: OPTIMIZATION_REJECTED");publish(time);
    }
    bool save(std::string &message) {
        if(graph_.frames.empty()||save_path_.empty()){message="No trusted keyframes or save path configured";return false;}
        const std::string temporary=save_path_+".tmp";
        try {
            size_t total=0;for(size_t id=0;id<graph_.frames.size();++id)total+=cloud(id)->size();
            std::ofstream output(temporary,std::ios::binary|std::ios::trunc);
            if(!output)throw std::runtime_error("Cannot open global PCD destination");
            output<<"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH "<<total<<"\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "<<total<<"\nDATA binary\n";
            for(size_t id=0;id<graph_.frames.size();++id) {MappingCloud transformed;pcl::transformPointCloud(*cloud(id),transformed,graph_.frames[id].pose.matrix().cast<float>());
                for(const auto &p:transformed){const float xyz[]{p.x,p.y,p.z};output.write(reinterpret_cast<const char*>(xyz),sizeof(xyz));}}
            output.flush();if(!output)throw std::runtime_error("Global PCD write failed");output.close();
            if(std::filesystem::exists(save_path_))std::filesystem::create_hard_link(save_path_,save_path_+".previous_"+std::to_string(std::chrono::system_clock::now().time_since_epoch().count())+".pcd");
            std::filesystem::rename(temporary,save_path_);message="Saved "+std::to_string(total)+" optimized keyframe points to "+save_path_;return true;
        } catch(const std::exception &error){std::error_code ec;std::filesystem::remove(temporary,ec);message=error.what();return false;}
    }
public:
    ~FastlioGlobalMapper() override {if(auto_save_&&!graph_.frames.empty()) {std::string message;const bool ok=save(message);RCLCPP_INFO(get_logger(),"Global map shutdown save %s: %s",ok?"OK":"FAILED",message.c_str());}}
    explicit FastlioGlobalMapper(const rclcpp::NodeOptions &options=rclcpp::NodeOptions()):Node("fastlio_global_mapper",options) {
        native_offline_mode_=declare_parameter<bool>("native_offline_mode",false);
        wait_for_mapping_startup_=declare_parameter<bool>("wait_for_mapping_startup",false);
        const auto mounting_rpy=declare_parameter<std::vector<double>>("native_base_to_imu_rpy",
            {0.0,0.0,0.0});
        if(mounting_rpy.size()!=3)throw std::invalid_argument("native_base_to_imu_rpy must have 3 elements");
        base_from_imu_=native_lio_map::mountRpy(Eigen::Vector3d(
            mounting_rpy[0], mounting_rpy[1], mounting_rpy[2]));
        graph_.window=static_cast<size_t>(std::max<int64_t>(5,declare_parameter<int>("window_keyframes",60)));
        keyframe_distance_=declare_parameter<double>("keyframe_distance_m",1.5);
        // iris_mr20_2mmw/mid360s has a 30 m range. Retain its far
        // returns instead of silently clipping them at the old 25 m limit.
        max_cloud_range_=declare_parameter<double>("max_cloud_range_m",30.);
        if(!std::isfinite(max_cloud_range_)||max_cloud_range_<=0)
            throw std::invalid_argument("Invalid keyframe cloud range");
        const auto translation=declare_parameter<std::vector<double>>("reference_body_translation",{0,0,.08});
        if(translation.size()!=3||!std::isfinite(keyframe_distance_)||keyframe_distance_<.1)throw std::invalid_argument("Invalid global mapper parameters");
        body_translation_=Eigen::Map<const Eigen::Vector3d>(translation.data());
        if(!body_translation_.allFinite())throw std::invalid_argument("Invalid body translation");
        auto_save_=declare_parameter<bool>("auto_save",true);
        save_path_=declare_parameter<std::string>("map_file_path",std::string(std::getenv("HOME"))+"/fastlio_global_map.pcd");
        directory_=save_path_+".keyframes/"+std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
        std::filesystem::create_directories(directory_);
        const auto qos=rclcpp::QoS(1).reliable().transient_local();
        map_pub_=create_publisher<sensor_msgs::msg::PointCloud2>("/fastlio/global_map",qos);
        path_pub_=create_publisher<nav_msgs::msg::Path>("/fastlio/global_path",qos);
        status_pub_=create_publisher<std_msgs::msg::String>("/fastlio/global_status",qos);
        diagnostics_pub_=create_publisher<std_msgs::msg::String>("/fastlio/global_diagnostics",qos);
        odom_sub_=create_subscription<Odom>("/Odometry",rclcpp::SensorDataQoS(),[this](Odom::ConstSharedPtr m){
            if(native_offline_mode_ && !aligned_ &&
               (!wait_for_mapping_startup_ ||
                (mapping_startup_ready_&&stamp(m->header.stamp)>=mapping_start_stamp_))) {
                const Pose3 initial=pose(m->pose.pose);
                // A pure-LIO recording begins only after disarmed/stationary
                // preflight. Fix the native world to a local gravity-level frame
                // once; never follow PX4 position or later attitude resets.
                if(m->header.frame_id!="camera_init" || !initial.matrix().allFinite()) {
                    status("WAIT_VALID_INITIAL_NATIVE_ODOM");return;
                }
                alignment_.linear()=native_lio_map::levelFromLio(initial.linear(),base_from_imu_);
                native_frame_=m->header.frame_id;aligned_=true;
                RCLCPP_WARN(get_logger(),"GLOBAL_MAP_NATIVE_LIO_LOCKED initial_leveling_deg=%.3f frame=%s; "
                    "gravity-level local gauge, not geographic north",
                    Eigen::AngleAxisd(alignment_.linear()).angle()*180./M_PI,frame_.c_str());
            }
            push(odometry_,m);
        });
        if(!native_offline_mode_)reference_sub_=create_subscription<Odom>(
            "/ego/odom",rclcpp::SensorDataQoS(),[this](Odom::ConstSharedPtr m){push(reference_,m);});
        cloud_sub_=create_subscription<sensor_msgs::msg::PointCloud2>("/cloud_registered_body",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){pending_=m;received_=std::chrono::steady_clock::now();});
        if(!native_offline_mode_)alignment_sub_=create_subscription<geometry_msgs::msg::TransformStamped>(
            "/fastlio/reference_alignment",qos,[this](geometry_msgs::msg::TransformStamped::ConstSharedPtr m){
                if(aligned_)return;
                geometry_msgs::msg::Pose p;p.position.x=m->transform.translation.x;p.position.y=m->transform.translation.y;p.position.z=m->transform.translation.z;p.orientation=m->transform.rotation;
                const Pose3 transform=pose(p);if(!transform.matrix().allFinite()||m->header.frame_id!=frame_||m->child_frame_id.empty())return;
                alignment_=transform;native_frame_=m->child_frame_id;aligned_=true;});
        revision_sub_=create_subscription<std_msgs::msg::UInt64MultiArray>("/fastlio/local_map_revision",qos,
            std::bind(&FastlioGlobalMapper::localMapRevision,this,std::placeholders::_1));
        tracking_sub_=create_subscription<std_msgs::msg::String>("/fastlio/tracking_status",qos,
            std::bind(&FastlioGlobalMapper::frontendStatus,this,std::placeholders::_1));
        if(wait_for_mapping_startup_)mapping_startup_sub_=create_subscription<std_msgs::msg::String>(
            "/fastlio/mapping_status",qos,std::bind(&FastlioGlobalMapper::mappingStartupStatus,this,std::placeholders::_1));
        save_service_=create_service<std_srvs::srv::Trigger>("/fastlio/save_global_map",[this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){response->success=save(response->message);});
        timer_=create_wall_timer(std::chrono::milliseconds(100),[this](){try{process();}catch(const std::exception &e){degrade(std::string("ARCHIVE_OR_PROCESSING_ERROR: ")+e.what());}});
        status(native_offline_mode_?"WAIT_NATIVE_LIO_FRAME":"CALIBRATING_REFERENCE");
        RCLCPP_INFO(get_logger(),"Global keyframe archive: %s; mode=%s; control odometry/TF unchanged",
            directory_.c_str(),native_offline_mode_?"NATIVE_PURE_LIO":"REFERENCE_ALIGNED");
    }
};
}
#ifndef FASTLIO_GLOBAL_REGRESSION
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<px4_slam_ego_bridge::FastlioGlobalMapper>());rclcpp::shutdown();return 0;}
#endif
