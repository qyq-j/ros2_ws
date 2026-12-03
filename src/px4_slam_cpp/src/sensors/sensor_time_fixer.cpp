#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <builtin_interfaces/msg/time.hpp>

#include <map>
#include <vector>
#include <string>
#include <chrono>
#include <mutex>

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;

class SensorTimeFixer : public rclcpp::Node
{
public:

    SensorTimeFixer()
        : Node("sensor_time_fixer"),
          sub_qos_(rclcpp::SensorDataQoS()),
          pub_qos_(10)
    {
        pub_qos_.reliable();

        callback_group_ =
            create_callback_group(
                rclcpp::CallbackGroupType::Reentrant);

        topic_map_ =
        {
            {"/mr20_down_pc/out",    "/mr20_down_pc/fixed"},
            {"/mr20_down_scan/out",  "/mr20_down_scan/fixed"},

            {"/mr20_front_pc/out",   "/mr20_front_pc/fixed"},
            {"/mr20_front_scan/out", "/mr20_front_scan/fixed"},

            {"/mr20_back_pc/out",    "/mr20_back_pc/fixed"},
            {"/mr20_back_scan/out",  "/mr20_back_scan/fixed"},

            {"/mr20_left_pc/out",    "/mr20_left_pc/fixed"},
            {"/mr20_left_scan/out",  "/mr20_left_scan/fixed"},

            {"/mr20_right_pc/out",   "/mr20_right_pc/fixed"},
            {"/mr20_right_scan/out", "/mr20_right_scan/fixed"},

            {"/mr20_up_pc/out",      "/mr20_up_pc/fixed"},
            {"/mr20_up_scan/out",    "/mr20_up_scan/fixed"},

            {"/rplidar_ros/out",     "/unitree_lidar/points"}
        };

        if(!declare_parameter<bool>("use_radar_sensors",true)) {
            for(auto it=topic_map_.begin();it!=topic_map_.end();) {
                if(it->first.rfind("/mr20_",0)==0)it=topic_map_.erase(it);else ++it;
            }
        }
        createTopics();

        monitor_timer_ =
            create_wall_timer(
                std::chrono::seconds(1),
                std::bind(
                    &SensorTimeFixer::monitorCallback,
                    this));

        RCLCPP_INFO(
            get_logger(),
            "========================================");

        RCLCPP_INFO(
            get_logger(),
            "Sensor Time Fixer Started");

        RCLCPP_INFO(
            get_logger(),
            "Topic Count: %zu",
            topic_map_.size());

        RCLCPP_INFO(
            get_logger(),
            "========================================");
    }

private:

    void createTopics()
    {
        rclcpp::SubscriptionOptions options;
        options.callback_group = callback_group_;

        for (const auto& [in_topic, out_topic] : topic_map_)
        {
            msg_count_[in_topic] = 0;
            last_stamp_ns_[in_topic] = 0;

            bool is_scan =
                (in_topic.find("scan")
                 != std::string::npos);

            if (is_scan)
            {
                laser_pubs_[in_topic] =
                    create_publisher<LaserScan>(
                        out_topic,
                        pub_qos_);

                auto sub =
                    create_subscription<LaserScan>(
                        in_topic,
                        sub_qos_,
                        [this, in_topic]
                        (const LaserScan::SharedPtr msg)
                        {
                            laserCb(msg, in_topic);
                        },
                        options);

                subs_.push_back(sub);
            }
            else
            {
                cloud_pubs_[in_topic] =
                    create_publisher<PointCloud2>(
                        out_topic,
                        pub_qos_);

                auto sub =
                    create_subscription<PointCloud2>(
                        in_topic,
                        sub_qos_,
                        [this, in_topic]
                        (const PointCloud2::SharedPtr msg)
                        {
                            cloudCb(msg, in_topic);
                        },
                        options);

                subs_.push_back(sub);
            }
        }
    }

    void checkTimestamp(
        const std::string& topic,
        const builtin_interfaces::msg::Time& stamp)
    {
        uint64_t current_ns =
            static_cast<uint64_t>(stamp.sec)
            * 1000000000ULL +
            static_cast<uint64_t>(stamp.nanosec);

        if (current_ns == 0)
        {
            RCLCPP_WARN(
                get_logger(),
                "[%s] timestamp == 0",
                topic.c_str());
        }

        if (last_stamp_ns_[topic] != 0 &&
            current_ns < last_stamp_ns_[topic])
        {
            RCLCPP_WARN(
                get_logger(),
                "[%s] timestamp rollback",
                topic.c_str());
        }

        last_stamp_ns_[topic] = current_ns;
    }

    void cloudCb(
        const PointCloud2::SharedPtr msg,
        const std::string& topic)
    {
        {
            std::lock_guard<std::mutex> lock(stats_mutex_);
            msg_count_[topic]++;
            checkTimestamp(topic,msg->header.stamp);
        }

        PointCloud2 out = *msg;

        if (!get_parameter("use_sim_time").as_bool()) out.header.stamp=now();

        cloud_pubs_.at(topic)
            ->publish(out);
    }

    void laserCb(
        const LaserScan::SharedPtr msg,
        const std::string& topic)
    {
        {
            std::lock_guard<std::mutex> lock(stats_mutex_);
            msg_count_[topic]++;
            checkTimestamp(topic,msg->header.stamp);
        }

        LaserScan out = *msg;

        if (!get_parameter("use_sim_time").as_bool()) out.header.stamp=now();

        laser_pubs_.at(topic)
            ->publish(out);
    }

    void monitorCallback()
    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        RCLCPP_INFO(
            get_logger(),
            "========== Sensor Rate ==========");

        for (auto& [topic, count] : msg_count_)
        {
            RCLCPP_INFO(
                get_logger(),
                "%-30s : %3d Hz",
                topic.c_str(),
                count);

            count = 0;
        }
    }

private:

    rclcpp::QoS sub_qos_;
    rclcpp::QoS pub_qos_;

    rclcpp::CallbackGroup::SharedPtr
        callback_group_;

    std::map<std::string, std::string>
        topic_map_;

    std::map<
        std::string,
        rclcpp::Publisher<PointCloud2>::SharedPtr>
        cloud_pubs_;

    std::map<
        std::string,
        rclcpp::Publisher<LaserScan>::SharedPtr>
        laser_pubs_;

    std::vector<
        rclcpp::SubscriptionBase::SharedPtr>
        subs_;

    std::map<std::string, int>
        msg_count_;

    std::map<std::string, uint64_t>
        last_stamp_ns_;

    rclcpp::TimerBase::SharedPtr
        monitor_timer_;
    std::mutex stats_mutex_;
};

int main(
    int argc,
    char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<SensorTimeFixer>();

    rclcpp::executors::MultiThreadedExecutor executor;

    executor.add_node(node);

    executor.spin();

    rclcpp::shutdown();

    return 0;
}
