#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <chrono>
#include <cstdint>
#include <rmw/rmw.h>

// Gazebo sensor headers already carry simulation time. Relay that clock instead
// of changing IMU integration intervals to wall-clock receipt intervals.
class SensorClockBridge : public rclcpp::Node
{
public:
    SensorClockBridge() : Node("sensor_clock_bridge") {
        const auto topic=declare_parameter<std::string>("imu_topic","/sim/imu");
        pub_=create_publisher<rosgraph_msgs::msg::Clock>("/clock",rclcpp::ClockQoS());
        clock_sub_=create_subscription<rosgraph_msgs::msg::Clock>("/clock",rclcpp::ClockQoS(),
            [this](rosgraph_msgs::msg::Clock::ConstSharedPtr msg,const rclcpp::MessageInfo &info) {
                bool own=false;
                const auto &gid=info.get_rmw_message_info().publisher_gid;
                if(rmw_compare_gids_equal(&gid,&pub_->get_gid(),&own)!=RMW_RET_OK)return;
                if(!own && (msg->clock.sec>0||msg->clock.nanosec>0))
                    external_receipt_=std::chrono::steady_clock::now();
            });
        sub_=create_subscription<sensor_msgs::msg::Imu>(topic,rclcpp::SensorDataQoS().keep_last(20),
            [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
                const bool external=external_receipt_!=std::chrono::steady_clock::time_point{} &&
                    std::chrono::steady_clock::now()-external_receipt_<std::chrono::milliseconds(500);
                if(external!=external_clock_)
                    RCLCPP_WARN(get_logger(),"Sensor clock relay %s",external?"PAUSED: external clock is active":"ENABLED: external clock is absent/stale");
                external_clock_=external;
                if(external_clock_)return;
                const int64_t stamp=int64_t(msg->header.stamp.sec)*1000000000LL+msg->header.stamp.nanosec;
                if(stamp<=0||stamp<=last_stamp_)return;
                last_stamp_=stamp;
                rosgraph_msgs::msg::Clock clock;clock.clock=msg->header.stamp;
                pub_->publish(clock);
            });
        RCLCPP_INFO(get_logger(),"Simulation clock source: %s header -> /clock; no PX4 commands",topic.c_str());
    }
private:
    int64_t last_stamp_{0};bool external_clock_{false};
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
    rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
    std::chrono::steady_clock::time_point external_receipt_{};
};
