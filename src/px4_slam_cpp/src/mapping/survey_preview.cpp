// Visualization-only map. Never publishes EV, odometry, TF or flight commands.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <vector>

namespace {
struct Key {
    int64_t x,y,z;
    bool operator==(const Key &o) const { return x==o.x && y==o.y && z==o.z; }
};
struct Hash {
    size_t operator()(const Key &k) const {
        size_t h=std::hash<int64_t>{}(k.x);
        h^=std::hash<int64_t>{}(k.y)+0x9e3779b9+(h<<6)+(h>>2);
        h^=std::hash<int64_t>{}(k.z)+0x9e3779b9+(h<<6)+(h>>2);
        return h;
    }
};
struct XYZ {float x,y,z;};
class SurveyPreview final : public rclcpp::Node {
    using Cloud=sensor_msgs::msg::PointCloud2;
    using Odom=nav_msgs::msg::Odometry;
    using String=std_msgs::msg::String;
    double leaf_;
    size_t cap_;
    bool tracking_=false,invalid_=false,capped_=false,have_scan_=false;
    int64_t last_scan_=0,last_pose_=0;
    std_msgs::msg::Header header_;
    std::chrono::steady_clock::time_point last_receive_{};
    std::unordered_set<Key,Hash> keys_;
    std::vector<XYZ> points_;
    nav_msgs::msg::Path path_;
    rclcpp::Publisher<Cloud>::SharedPtr map_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<String>::SharedPtr status_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_;
    rclcpp::Subscription<Odom>::SharedPtr odom_;
    rclcpp::Subscription<String>::SharedPtr tracking_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void invalidate(const char *reason) {
        if(!invalid_)RCLCPP_ERROR(get_logger(),"Survey preview invalid: %s; raw recording remains independent",reason);
        invalid_=true;
        points_.clear();keys_.clear();path_.poses.clear();
    }
    void scan(const Cloud &msg) {
        if(invalid_)return;
        const auto stamp=rclcpp::Time(msg.header.stamp).nanoseconds();
        if(msg.header.frame_id!="camera_init"||stamp<=0)return;
        if(have_scan_&&stamp<last_scan_){invalidate("scan timestamp regressed");return;}
        if(have_scan_&&stamp==last_scan_)return;
        if(!tracking_)return;
        // Only registered XYZ from the existing estimator. A malformed scan
        // cannot change the estimator or cause a control output.
        try {
            sensor_msgs::PointCloud2ConstIterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
            for(;x!=x.end();++x,++y,++z){
                if(!std::isfinite(*x)||!std::isfinite(*y)||!std::isfinite(*z))continue;
                const double a=std::floor(*x/leaf_),b=std::floor(*y/leaf_),c=std::floor(*z/leaf_);
                if(std::abs(a)>1e9||std::abs(b)>1e9||std::abs(c)>1e9)continue;
                Key key{static_cast<int64_t>(a),static_cast<int64_t>(b),static_cast<int64_t>(c)};
                if(keys_.find(key)!=keys_.end())continue;
                if(points_.size()>=cap_){capped_=true;continue;}
                keys_.insert(key);points_.push_back({*x,*y,*z});
            }
        }catch(const std::exception &e){RCLCPP_WARN(get_logger(),"Invalid preview cloud: %s",e.what());return;}
        have_scan_=true;last_scan_=stamp;header_=msg.header;last_receive_=std::chrono::steady_clock::now();
    }
    void pose(const Odom &msg) {
        if(!tracking_||invalid_||msg.header.frame_id!="camera_init")return;
        const int64_t stamp=rclcpp::Time(msg.header.stamp).nanoseconds();
        if(stamp<=0)return;
        if(last_pose_&&stamp<last_pose_){invalidate("odometry timestamp regressed");return;}
        if(last_pose_&&stamp-last_pose_<200000000)return;
        const auto &p=msg.pose.pose.position;const auto &q=msg.pose.pose.orientation;
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
           !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w))return;
        last_pose_=stamp;
        geometry_msgs::msg::PoseStamped sample;sample.header=msg.header;sample.pose=msg.pose.pose;
        path_.header=msg.header;path_.poses.push_back(sample);
        if(path_.poses.size()>20000) {
            // Bounded preview, preserve start and thin old samples.
            for(size_t i=1;i<10000;++i)path_.poses[i]=path_.poses[2*i];
            path_.poses.erase(path_.poses.begin()+10000,path_.poses.end()-1);
        }
    }
    void publish() {
        String state;
        const bool fresh=have_scan_&&(std::chrono::steady_clock::now()-last_receive_)<std::chrono::seconds(3);
        state.data=std::string(invalid_?"INVALID":!tracking_||!fresh?"PAUSED":capped_?"CAPACITY_REACHED":"ACTIVE")
            +" voxels="+std::to_string(points_.size())+" max_voxels="+std::to_string(cap_);
        status_->publish(state);
        if(capped_)RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),10000,"Survey preview capacity reached; new regions omitted. Raw bag continues.");
        if(!have_scan_&&!invalid_)return;
        Cloud msg;msg.header=header_;msg.header.frame_id="camera_init";
        sensor_msgs::PointCloud2Modifier modifier(msg);
        modifier.setPointCloud2FieldsByString(1,"xyz");
        modifier.resize(points_.size());
        if(!points_.empty()) {
            sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
            for(const auto &p:points_){*x=p.x;*y=p.y;*z=p.z;++x;++y;++z;}
        }
        map_->publish(msg);
        path_.header.frame_id="camera_init";path_pub_->publish(path_);
    }
public:
    SurveyPreview():Node("survey_preview") {
        leaf_=declare_parameter<double>("voxel_leaf_m",.30);
        const auto limit=declare_parameter<int64_t>("max_voxels",500000);
        if(!std::isfinite(leaf_)||leaf_<.05||leaf_>2.||limit<1000||limit>2000000)
            throw std::invalid_argument("Invalid survey preview limits");
        cap_=static_cast<size_t>(limit);
        auto durable=rclcpp::QoS(1).reliable().transient_local();
        map_=create_publisher<Cloud>("/Laser_map",durable);
        path_pub_=create_publisher<nav_msgs::msg::Path>("/survey/preview_path",durable);
        status_=create_publisher<String>("/survey/preview_status",durable);
        tracking_sub_=create_subscription<String>("/fastlio/tracking_status",durable,[this](String::ConstSharedPtr msg){
            tracking_=msg->data=="TRACKING_OK";
            if(msg->data.rfind("STOPPED",0)==0||msg->data=="WAIT_IMU_INITIALIZATION"){
                if(have_scan_)invalidate("localization session stopped/reinitialized");
            }
        });
        cloud_=create_subscription<Cloud>("/cloud_registered",rclcpp::SensorDataQoS().keep_last(2),
            [this](Cloud::ConstSharedPtr msg){scan(*msg);});
        odom_=create_subscription<Odom>("/Odometry",rclcpp::SensorDataQoS().keep_last(5),
            [this](Odom::ConstSharedPtr msg){pose(*msg);});
        timer_=create_wall_timer(std::chrono::seconds(2),[this](){publish();});
        RCLCPP_INFO(get_logger(),"Independent survey preview started; no estimator or EV ownership");
    }
};
}
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<SurveyPreview>());
    rclcpp::shutdown();
    return 0;
}
