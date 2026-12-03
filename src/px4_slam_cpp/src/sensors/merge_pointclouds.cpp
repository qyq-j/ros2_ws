#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/time.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <px4_slam_cpp/cloud_motion_geometry.hpp>
#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

class MergePointCloud : public rclcpp::Node {
    using Message=sensor_msgs::msg::PointCloud2;
    using Cloud=pcl::PointCloud<pcl::PointXYZ>;
    using Clock=std::chrono::steady_clock;
    struct Frame { Message::ConstSharedPtr message;Clock::time_point receipt; };
public:
    MergePointCloud():Node("merge_pointcloud"),buffer_(get_clock()),listener_(buffer_) {
        world_=declare_parameter<std::string>("output_frame","odom");
        body_=declare_parameter<std::string>("body_frame","base_link");
        half_size_={declare_parameter<double>("body_filter_half_x",0.35),
                    declare_parameter<double>("body_filter_half_y",0.35),
                    declare_parameter<double>("body_filter_half_z",0.20)};
        const std::array<std::string,7> topics={"/mr20_front/filtered","/mr20_back/filtered",
            "/mr20_left/filtered","/mr20_right/filtered","/mr20_up_pc/fixed",
            "/mr20_down_pc/fixed","/unitree_lidar/filtered"};
        const bool radar=declare_parameter<bool>("use_radar_sensors",true);
        for(size_t i=0;i<topics.size();++i) {
            if(!radar&&i+1<topics.size())continue;
            subscriptions_[i]=create_subscription<Message>(topics[i],rclcpp::SensorDataQoS().keep_last(1),
                [this,i](Message::ConstSharedPtr message) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    frames_[i]={message,Clock::now()};
                });
        }
        pub_=create_publisher<Message>("/merged_pointcloud",rclcpp::QoS(1).reliable());
        timer_=create_wall_timer(std::chrono::milliseconds(50),std::bind(&MergePointCloud::merge,this));
        RCLCPP_INFO(get_logger(),"Motion-compensated cloud merge: acquisition TF -> %s, body filter=(%.2f %.2f %.2f)m",
            world_.c_str(),half_size_.x(),half_size_.y(),half_size_.z());
    }
private:
    static Eigen::Isometry3d matrix(const geometry_msgs::msg::TransformStamped &tf) {
        const auto &q=tf.transform.rotation;const auto &p=tf.transform.translation;
        Eigen::Isometry3d out=Eigen::Isometry3d::Identity();
        out.linear()=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
        out.translation()=Eigen::Vector3d(p.x,p.y,p.z);return out;
    }
    void merge() {
        std::array<Frame,7> frames;
        {std::lock_guard<std::mutex> lock(mutex_);frames=frames_;}
        const auto receipt=Clock::now();
        Cloud merged;int usable=0,stale=0,tf_missing=0;int64_t newest=0;
        for(size_t i=0;i<frames.size();++i) {
            const auto &frame=frames[i];if(!frame.message)continue;
            if(std::chrono::duration<double>(receipt-frame.receipt).count()>0.50) {++stale;continue;}
            const auto &msg=*frame.message;
            const int64_t stamp=int64_t(msg.header.stamp.sec)*1000000000LL+msg.header.stamp.nanosec;
            if(msg.header.frame_id.empty()||stamp<=0) {++tf_missing;continue;}
            Eigen::Isometry3d world_sensor,body_sensor;
            try {
                geometry_msgs::msg::TransformStamped acquisition;
                try {
                    acquisition=buffer_.lookupTransform(world_,msg.header.frame_id,rclcpp::Time(msg.header.stamp),rclcpp::Duration::from_seconds(0));
                } catch(const tf2::TransformException &) {
                    // Tolerate only a small, quantified publication lag. Replacing
                    // an old sensor pose with today's pose moves walls with UAV.
                    acquisition=buffer_.lookupTransform(world_,msg.header.frame_id,tf2::TimePointZero);
                    if(std::fabs((rclcpp::Time(acquisition.header.stamp)-rclcpp::Time(msg.header.stamp)).seconds())>0.03)
                        throw;
                }
                world_sensor=matrix(acquisition);
                body_sensor=matrix(buffer_.lookupTransform(body_,msg.header.frame_id,tf2::TimePointZero));
            } catch(const tf2::TransformException &error) {
                ++tf_missing;
                RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Cloud acquisition TF unavailable for %s: %s",
                    msg.header.frame_id.c_str(),error.what());
                continue;
            }
            ++usable;
            newest=std::max(newest,stamp);
            Cloud raw,projected;pcl::fromROSMsg(msg,raw);projected.reserve(raw.size());
            for(const auto &p:raw) {
                Eigen::Vector3d world_point;
                if(px4_slam_cpp::projectObstacle({p.x,p.y,p.z},world_sensor,body_sensor,half_size_,world_point))
                    projected.emplace_back(world_point.x(),world_point.y(),world_point.z());
            }
            if(i!=5&&!projected.empty()) {
                pcl::VoxelGrid<pcl::PointXYZ> voxel;Cloud filtered;
                voxel.setLeafSize(0.1f,0.1f,0.1f);voxel.setInputCloud(projected.makeShared());
                voxel.filter(filtered);merged+=filtered;
            } else merged+=projected; // Keep the down radar's original sampling.
        }
        if(usable==0) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"No usable acquisition-time cloud: stale=%d TF_missing=%d",stale,tf_missing);
            return;
        }
        merged.width=merged.size();merged.height=1;merged.is_dense=true;
        Message output;pcl::toROSMsg(merged,output);
        output.header.frame_id=world_;output.header.stamp=rclcpp::Time(newest,RCL_ROS_TIME);
        pub_->publish(output);
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,"World merged=%zu usable=%d stale=%d TF_missing=%d",
            merged.size(),usable,stale,tf_missing);
    }
    std::string world_,body_;Eigen::Vector3d half_size_;
    tf2_ros::Buffer buffer_;tf2_ros::TransformListener listener_;
    std::array<Frame,7> frames_;
    std::array<rclcpp::Subscription<Message>::SharedPtr,7> subscriptions_;
    std::mutex mutex_;
    rclcpp::Publisher<Message>::SharedPtr pub_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<MergePointCloud>());rclcpp::shutdown();
}
