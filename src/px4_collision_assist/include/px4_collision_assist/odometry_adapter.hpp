#pragma once
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include "px4_collision_assist/px4_v117_topics.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <Eigen/Geometry>
#include <cmath>
#include <optional>
#include <limits>
#include <deque>
#include <chrono>

class OdomTfPublisher : public rclcpp::Node
{
public:
    explicit OdomTfPublisher(const rclcpp::NodeOptions &options=rclcpp::NodeOptions())
        : Node("odom_tf_publisher",options)
    {
        get_parameter_or<bool>("use_sim_time",use_sim_time_,false);
        tf_broadcaster_=std::make_shared<tf2_ros::TransformBroadcaster>(this);
        odom_pub_=create_publisher<nav_msgs::msg::Odometry>("/odom",10);
        // Companion to /odom (and /ego/odom, whose stamp is unchanged).
        // v1 data: ROS sample stamp ns, PX4 reset_counter, DDS wire sample us, wire publish us.
        state_pub_=create_publisher<std_msgs::msg::UInt64MultiArray>(
            "/odom/reference_state",rclcpp::SensorDataQoS().keep_last(200));
        const auto ns=declare_parameter<std::string>("px4_namespace","");
        const auto topic=px4_collision_assist::versioned_px4_topic<px4_msgs::msg::VehicleOdometry>(
            ns,"/fmu/out/vehicle_odometry");
        timesync_sub_=create_subscription<px4_msgs::msg::TimesyncStatus>(
            px4_collision_assist::unversioned_px4_topic(ns,"/fmu/out/timesync_status"),
            rclcpp::SensorDataQoS().keep_last(20),
            std::bind(&OdomTfPublisher::timesyncCallback,this,std::placeholders::_1));
        sub_=create_subscription<px4_msgs::msg::VehicleOdometry>(topic,
            rclcpp::SensorDataQoS().keep_last(10),
            std::bind(&OdomTfPublisher::odomCallback,this,std::placeholders::_1));
        // DDS delivers odometry and TimesyncStatus independently. Let a new
        // offset epoch arrive before converting samples serialized with it.
        pending_timer_=create_wall_timer(std::chrono::milliseconds(5),[this]{drainOdometry();});
        RCLCPP_INFO(get_logger(),"PX4 odometry: %s -> /odom NWU/FLU; acquisition stamps, covariance and reset state; sim_clock=%s",
                    topic.c_str(),use_sim_time_?"true":"false");
    }
private:
#ifdef EGO_REFERENCE_REGRESSION
    friend class ReferencePipelineRegression;
#endif
    void timesyncCallback(const px4_msgs::msg::TimesyncStatus::SharedPtr msg)
    {
        // PX4 serializes timestamp[_sample] + session.time_offset. Its DDS
        // TimesyncStatus reports the opposite signed offset in microseconds:
        // simulator/HIL time = DDS wire timestamp + estimated_offset.
        constexpr int64_t limit=std::numeric_limits<int64_t>::max()/1000;
        if(msg->source_protocol!=msg->SOURCE_PROTOCOL_DDS || !msg->timestamp ||
           msg->timestamp>uint64_t(limit) || msg->estimated_offset < -limit || msg->estimated_offset > limit)return;
        const int64_t boot_us=static_cast<int64_t>(msg->timestamp)+msg->estimated_offset;
        if(boot_us<=0||boot_us>limit)return;
        if(timesync_ && boot_us<timesync_boot_us_)return;
        // During PX4 filter convergence the offset can change on EVERY client
        // cycle; the status topic is rate-limited (10 Hz here). Its estimated
        // offset is not valid for all packets until the next status.
        const bool changing=timesync_&&std::llabs(msg->estimated_offset-timesync_->estimated_offset)>2000;
        const bool bridge_from_previous=!changing||last_clock_was_changing_;
        if(changing)
            unstable_clock_until_us_=boot_us+1000000;
        last_clock_was_changing_=changing;
        timesync_=msg;timesync_boot_us_=boot_us;
        clock_anchors_.push_back({boot_us,msg->estimated_offset,msg->timestamp,bridge_from_previous});
        while(clock_anchors_.size()>128||(clock_anchors_.size()>1&&boot_us-clock_anchors_.front().begin>2500000))
            clock_anchors_.pop_front();
        if(sync_epochs_.empty()||sync_epochs_.back().offset!=msg->estimated_offset)
            sync_epochs_.push_back({boot_us,msg->estimated_offset});
        // A constant offset may remain active for hours. Always keep its
        // start, plus the predecessor needed to classify delayed packets.
        while(sync_epochs_.size()>128||(sync_epochs_.size()>1&&boot_us-sync_epochs_[1].begin>10000000))
            sync_epochs_.pop_front();
    }
    std::optional<int64_t> sampleStamp(const px4_msgs::msg::VehicleOdometry &msg,int64_t now_ns,int64_t receipt_clock_ns=0)
    {
        auto reject=[this](const char *reason)->std::optional<int64_t>{clock_reason_=reason;return std::nullopt;};
        clock_uncertainty_s_=0;
        constexpr int64_t limit=std::numeric_limits<int64_t>::max()/1000;
        if(!msg.timestamp_sample||!msg.timestamp||msg.timestamp>uint64_t(limit)||
           msg.timestamp_sample>msg.timestamp||msg.timestamp-msg.timestamp_sample>500000)
            return reject("SOURCE_SAMPLE_INVALID_OR_STALE");
        if(now_ns<=0)return reject("WAIT_ROS_CLOCK");
        const int64_t source_ns=static_cast<int64_t>(msg.timestamp_sample)*1000;
        int64_t stamp=source_ns;
        if(use_sim_time_) {
            if(std::llabs(now_ns-source_ns)>10000000000LL) {
                if(!timesync_)return reject("WAIT_DDS_TIMESYNC");
                // Check sync freshness in simulation time: paused/slow Gazebo
                // must not make a valid PX4 sync expire by wall-clock time.
                const int64_t sync_age=now_ns-timesync_boot_us_*1000;
                if(sync_age>2500000000LL||sync_age < -100000000LL)
                    return reject("DDS_TIMESYNC_STALE_OR_WRONG_SIM_CLOCK");
                if(timesync_boot_us_<unstable_clock_until_us_) {
                    // Matching wire publication times certify that odometry
                    // and status used the same instantaneous session offset.
                    // Never relabel an uncertain packet with receipt time.
                    // Only the newest anchor is eligible. A wire value can
                    // repeat after a reset; matching an old anchor could pair
                    // a new pose with an old acquisition time.
                    const int64_t distance=std::llabs(static_cast<int64_t>(msg.timestamp)-static_cast<int64_t>(timesync_->timestamp));
                    const int64_t sampled=static_cast<int64_t>(msg.timestamp_sample)+timesync_->estimated_offset;
                    const int64_t published=static_cast<int64_t>(msg.timestamp)+timesync_->estimated_offset;
                    const bool arrival_consistent=receipt_clock_ns>0&&published>0&&published<=limit&&
                        published*1000-receipt_clock_ns>=-10000000LL&&published*1000-receipt_clock_ns<=5000000LL;
                    if((distance<=1000||arrival_consistent)&&sampled>0&&sampled<=limit) {
                        stamp=sampled*1000;
                        // Receipt time only checks a bound. The output stamp
                        // remains the recovered PX4 sample time, including its
                        // original sample-to-publication delay.
                        if(distance>1000)clock_uncertainty_s_=.01;
                    }
                    else {
                        // The status topic omits intermediate filter updates.
                        // Wait for bounding clock observations; interpolate
                        // only within a short, monotonic wire-time segment.
                        bool bounded=false;
                        for(size_t i=1;i<clock_anchors_.size();++i) {
                            const auto &a=clock_anchors_[i-1],&b=clock_anchors_[i];
                            if(!b.bridge_from_previous||b.begin<=a.begin||b.begin-a.begin>200000||b.wire<=a.wire||b.wire-a.wire>2000000)continue;
                            if(msg.timestamp<a.wire||msg.timestamp>b.wire)continue;
                            const long double ratio=static_cast<long double>(msg.timestamp-a.wire)/(b.wire-a.wire);
                            const int64_t publication=a.begin+std::llround(ratio*(b.begin-a.begin));
                            const int64_t value=publication-static_cast<int64_t>(msg.timestamp-msg.timestamp_sample);
                            if(value<=0||value>limit)continue;
                            stamp=value*1000;clock_uncertainty_s_=(b.begin-a.begin)*.5e-6;bounded=true;break;
                        }
                        if(!bounded)return reject("WAIT_DDS_CLOCK_BRACKET");
                    }
                    clock_mode_="DDS_CONVERGING_REFERENCE";
                } else {
                // Choose the offset used at SERIALIZATION, including an older
                // packet arriving after the new status. timestamp_sample can
                // precede the switch, so epoch membership uses publish time.
                int64_t best_publish=-1,best_sample=0;
                for(size_t i=0;i<sync_epochs_.size();++i) {
                    const auto &epoch=sync_epochs_[i];
                    const int64_t published=static_cast<int64_t>(msg.timestamp)+epoch.offset;
                    const int64_t sampled=static_cast<int64_t>(msg.timestamp_sample)+epoch.offset;
                    if(sampled<=0||sampled>limit||published<=0||published>limit||published<epoch.begin-2000||
                       (i+1<sync_epochs_.size()&&published>sync_epochs_[i+1].begin+2000))continue;
                    if(published*1000>now_ns+20000000LL||now_ns-published*1000>500000000LL)continue;
                    if(published>best_publish) {best_publish=published;best_sample=sampled;}
                }
                if(best_publish<0)return reject("DDS_OFFSET_EPOCH_UNAVAILABLE");
                stamp=best_sample*1000;clock_mode_="DDS_TO_SIMULATION";
                }
            } else clock_mode_="SIMULATION_DIRECT";
        } else {
            if(!clock_initialized_) {
                clock_offset_ns_=std::llabs(now_ns-source_ns)<10000000000LL ?
                    0 : now_ns-static_cast<int64_t>(msg.timestamp)*1000;
                clock_initialized_=true;
            }
            stamp=source_ns+clock_offset_ns_;clock_mode_="DEVICE_TO_ROS";
        }
        if(stamp<=0||now_ns-stamp>500000000LL||stamp-now_ns>100000000LL)
            return reject("SAMPLE_OUTSIDE_ROS_TIME_WINDOW");
        // DDS wire time may jump when its synchronization offset updates.
        // Monotonicity applies to recovered acquisition time, not wire time.
        if(last_stamp_ns_&&stamp<=last_stamp_ns_)return reject("SAMPLE_TIME_NOT_MONOTONIC");
        last_stamp_ns_=stamp;clock_reason_="OK";return stamp;
    }
    static std::optional<nav_msgs::msg::Odometry> convert(
        const px4_msgs::msg::VehicleOdometry &msg,int64_t stamp)
    {
        if(msg.pose_frame!=px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED ||
           msg.velocity_frame!=px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED)return std::nullopt;
        Eigen::Quaterniond q(msg.q[0],msg.q[1],-msg.q[2],-msg.q[3]);
        for(int i=0;i<3;++i)if(!std::isfinite(msg.position[i])||!std::isfinite(msg.velocity[i]))return std::nullopt;
        if(!q.coeffs().allFinite()||std::abs(q.norm()-1.0)>.01)return std::nullopt;
        q.normalize();
        nav_msgs::msg::Odometry odom;
        odom.header.stamp=rclcpp::Time(stamp);odom.header.frame_id="odom";odom.child_frame_id="base_link";
        odom.pose.pose.position.x=msg.position[0];odom.pose.pose.position.y=-msg.position[1];odom.pose.pose.position.z=-msg.position[2];
        odom.pose.pose.orientation.w=q.w();odom.pose.pose.orientation.x=q.x();
        odom.pose.pose.orientation.y=q.y();odom.pose.pose.orientation.z=q.z();
        odom.twist.twist.linear.x=msg.velocity[0];odom.twist.twist.linear.y=-msg.velocity[1];odom.twist.twist.linear.z=-msg.velocity[2];
        // PX4 orientation variance is in body axes. nav_msgs pose covariance
        // describes fixed/world-axis errors, so rotate the body covariance.
        Eigen::Vector3d orientation_variance;
        for(int i=0;i<3;++i)orientation_variance[i]=msg.orientation_variance[i];
        const Eigen::Matrix3d world_angle=q.toRotationMatrix()*orientation_variance.asDiagonal()*q.toRotationMatrix().transpose();
        for(int i=0;i<3;++i) {
            odom.pose.covariance[i*7]=msg.position_variance[i];
            odom.twist.covariance[i*7]=msg.velocity_variance[i];
            for(int j=0;j<3;++j)odom.pose.covariance[(i+3)*6+j+3]=world_angle(i,j);
        }
        return odom;
    }
    void odomCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {
        if(!use_sim_time_) {publishOdometry(msg);return;}
        pending_odometry_.push_back({msg,std::chrono::steady_clock::now(),now().nanoseconds()});
        if(pending_odometry_.size()>100)pending_odometry_.pop_front();
    }
    void drainOdometry(std::chrono::steady_clock::time_point current=std::chrono::steady_clock::now())
    {
        const auto cutoff=current-std::chrono::milliseconds(30);
        for(auto entry=pending_odometry_.begin();entry!=pending_odometry_.end();) {
            if(entry->second>cutoff)break;
            const bool published=publishOdometry(entry->first,entry->clock_ns);
            if(!published&&clock_reason_=="WAIT_DDS_CLOCK_BRACKET"&&current-entry->second<std::chrono::milliseconds(450)) {
                // An intermediate offset may never get a bounding status.
                // Keep that packet pending without starving newer samples
                // whose acquisition time IS certified. sampleStamp still
                // rejects any old packet resolved after a newer publication.
                ++entry;continue;
            }
            entry=pending_odometry_.erase(entry);
        }
    }
    bool publishOdometry(const px4_msgs::msg::VehicleOdometry::SharedPtr msg,int64_t receipt_clock_ns=0)
    {
        const auto clock_now=now().nanoseconds();
        const auto stamp=sampleStamp(*msg,clock_now,receipt_clock_ns);
        if(!stamp) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
                "PX4 odometry clock: %s sample_us=%lu publish_us=%lu ros_t=%.6f reset=%u",
                clock_reason_.c_str(),msg->timestamp_sample,msg->timestamp,clock_now*1e-9,unsigned(msg->reset_counter));return false;
        }
        auto odom=convert(*msg,*stamp);
        if(!odom) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
                "Reject PX4 odometry pose/velocity: pose_frame=%u velocity_frame=%u sample_us=%lu",
                unsigned(msg->pose_frame),unsigned(msg->velocity_frame),msg->timestamp_sample);return false;
        }
        // Carry clock-fit uncertainty into the reference observation. A
        // bounded time fit must never be presented as an exact pose sample.
        if(clock_uncertainty_s_>0) {
            double speed2=0,angular2=0;
            for(int i=0;i<3;++i) {speed2+=double(msg->velocity[i])*msg->velocity[i];angular2+=double(msg->angular_velocity[i])*msg->angular_velocity[i];}
            const double time_variance=clock_uncertainty_s_*clock_uncertainty_s_;
            for(int i=0;i<3;++i) {
                odom->pose.covariance[i*7]+=speed2*time_variance;
                odom->twist.covariance[i*7]+=9*time_variance; // 3m/s^2 reference acceleration envelope.
                odom->pose.covariance[(i+3)*7]+=angular2*time_variance;
            }
        }
        if(last_logged_clock_mode_!=clock_mode_) {
            RCLCPP_INFO(get_logger(),"ODOMETRY_CLOCK mode=%s source_t=%.6f output_t=%.6f ros_t=%.6f",
                clock_mode_.c_str(),msg->timestamp_sample*1e-6,*stamp*1e-9,clock_now*1e-9);
            last_logged_clock_mode_=clock_mode_;
        }
        std_msgs::msg::UInt64MultiArray state;
        state.layout.dim.resize(1);state.layout.dim[0].label="px4_reference_v1";
        state.layout.dim[0].size=4;state.layout.dim[0].stride=4;
        state.data={static_cast<uint64_t>(*stamp),msg->reset_counter,msg->timestamp_sample,msg->timestamp};
        state_pub_->publish(state);
        odom_pub_->publish(*odom);
        geometry_msgs::msg::TransformStamped tf;
        tf.header=odom->header;tf.child_frame_id=odom->child_frame_id;
        tf.transform.translation.x=odom->pose.pose.position.x;tf.transform.translation.y=odom->pose.pose.position.y;
        tf.transform.translation.z=odom->pose.pose.position.z;tf.transform.rotation=odom->pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf);
        return true;
    }
    bool use_sim_time_=false,clock_initialized_=false;
    int64_t clock_offset_ns_=0;
    int64_t last_stamp_ns_=0,timesync_boot_us_=0;
    std::string clock_reason_="WAIT_CLOCK",clock_mode_,last_logged_clock_mode_;
    px4_msgs::msg::TimesyncStatus::SharedPtr timesync_;
    struct SyncEpoch {int64_t begin,offset;uint64_t wire=0;bool bridge_from_previous=false;};
    std::deque<SyncEpoch> sync_epochs_;
    std::deque<SyncEpoch> clock_anchors_;
    int64_t unstable_clock_until_us_=0;
    bool last_clock_was_changing_=false;
    double clock_uncertainty_s_=0;
    struct PendingOdometry {
        px4_msgs::msg::VehicleOdometry::SharedPtr first;
        std::chrono::steady_clock::time_point second;
        int64_t clock_ns;
    };
    std::deque<PendingOdometry> pending_odometry_;
    rclcpp::TimerBase::SharedPtr pending_timer_;
    rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr timesync_sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt64MultiArray>::SharedPtr state_pub_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr sub_;
};
