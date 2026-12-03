#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pcl_conversions/pcl_conversions.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <chrono>
#include <deque>
#include <stdexcept>

using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointT = pcl::PointXYZ;

class MR20Filter : public rclcpp::Node
{
public:

    MR20Filter()
        : Node("mr20_filter")
    {
        declare_parameter(
            "input_topic",
            "/mr20_front_pc/fixed");

        declare_parameter(
            "output_topic",
            "/mr20_front/filtered");

        declare_parameter(
            "ego_radius",
            0.30);

        declare_parameter(
            "ground_margin",
            0.05);

        /*
         * 传感器正常扫描但没有目标时也必须发布零点帧。
         * 下游以该帧的持续到达判断“传感器在线且当前无回波”。
         */
        declare_parameter(
            "publish_empty_cloud",
            true);

        ego_radius_ =
            get_parameter("ego_radius")
                .as_double();

        ground_margin_ =
            get_parameter("ground_margin")
                .as_double();

        publish_empty_cloud_ =
            get_parameter("publish_empty_cloud")
                .as_bool();

        ground_frame_ = declare_parameter<std::string>("ground_frame", "odom");
        ground_z_ = declare_parameter<double>("ground_z", 0.0);
        if (ground_frame_.empty() || !std::isfinite(ground_z_) ||
            !std::isfinite(ground_margin_) || !std::isfinite(ego_radius_) || ego_radius_ < 0)
            throw std::invalid_argument("Invalid point cloud filter geometry");

        ego_r2_ =
            ego_radius_ * ego_radius_;

        tf_buffer_ =
            std::make_shared<
                tf2_ros::Buffer>(
                    this->get_clock());

        tf_listener_ =
            std::make_shared<
                tf2_ros::TransformListener>(
                    *tf_buffer_);

        auto qos =
            rclcpp::SensorDataQoS();

        sub_ =
            create_subscription<PointCloud2>(
                get_parameter(
                    "input_topic")
                    .as_string(),
                qos,
                std::bind(
                    &MR20Filter::callback,
                    this,
                    std::placeholders::_1));

        pub_ =
            create_publisher<PointCloud2>(
                get_parameter(
                    "output_topic")
                    .as_string(),
                qos);

        // A cloud can arrive a few milliseconds ahead of its acquisition TF.
        // Retry briefly without replacing its pose/time with the latest one.
        retry_timer_ = create_wall_timer(std::chrono::milliseconds(10),
            std::bind(&MR20Filter::processPending, this));

        RCLCPP_INFO(
            get_logger(),
            "================================");

        RCLCPP_INFO(
            get_logger(),
            "MR20 Filter Started");

        RCLCPP_INFO(
            get_logger(),
            "Input : %s",
            get_parameter(
                "input_topic")
                .as_string()
                .c_str());

        RCLCPP_INFO(
            get_logger(),
            "Output: %s",
            get_parameter(
                "output_topic")
                .as_string()
                .c_str());

        RCLCPP_INFO(
            get_logger(),
            "Publish empty cloud: %s",
            publish_empty_cloud_ ?
                "ON" :
                "OFF");

        RCLCPP_INFO(
            get_logger(),
            "================================");
    }

private:

    void callback(
        const PointCloud2::SharedPtr msg)
    {
        if (msg->header.frame_id.empty() ||
            (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0))
            return;
        if (pending_.size() >= 8) pending_.pop_front();
        pending_.push_back({msg, std::chrono::steady_clock::now()});
        processPending();
    }

    void processPending()
    {
        while (!pending_.empty()) {
            const auto &frame = pending_.front();
            if (std::chrono::duration<double>(std::chrono::steady_clock::now() - frame.received).count() > 0.20) {
                pending_.pop_front();
                continue;
            }
            if (filter(frame.message)) {
                pending_.pop_front();
                continue;
            }
            break;
        }
    }

    bool filter(const PointCloud2::SharedPtr &msg)
    {
        // Empty returns still report a live sensor, and require no geometry.
        if (msg->width == 0 || msg->height == 0) {
            if (publish_empty_cloud_) pub_->publish(*msg);
            return true;
        }
        tf2::Transform sensor_to_ground;

        try
        {
            auto tf =
                tf_buffer_->lookupTransform(
                    ground_frame_,
                    msg->header.frame_id,
                    rclcpp::Time(msg->header.stamp),
                    rclcpp::Duration::from_seconds(0.0));
            tf2::fromMsg(tf.transform, sensor_to_ground);
        }
        catch (
            const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "Waiting for cloud acquisition TF: %s",
                ex.what());

            return false;
        }

        pcl::PointCloud<PointT>::Ptr cloud(
            new pcl::PointCloud<PointT>);

        pcl::fromROSMsg(
            *msg,
            *cloud);

        pcl::PointCloud<PointT>::Ptr filtered(
            new pcl::PointCloud<PointT>);

        filtered->header =
            cloud->header;

        filtered->reserve(
            cloud->size());

        for (const auto& p :
             cloud->points)
        {
            if (!std::isfinite(p.x) ||
                !std::isfinite(p.y) ||
                !std::isfinite(p.z))
            {
                continue;
            }

            // Ground is a plane in odom, not a constant z in a tilted sensor.
            // The full mount (translation + rotation) and acquisition body pose
            // are already included in this transform.
            const auto ground_point = sensor_to_ground * tf2::Vector3(p.x, p.y, p.z);
            if (ground_point.z() <= ground_z_ + ground_margin_)
            {
                continue;
            }

            double dist2 =
                p.x * p.x +
                p.y * p.y +
                p.z * p.z;

            if (dist2 <= ego_r2_)
            {
                continue;
            }

            filtered->push_back(p);
        }

        filtered->width =
            static_cast<std::uint32_t>(
                filtered->size());

        filtered->height = 1;
        filtered->is_dense = true;

        if (filtered->empty() &&
            !publish_empty_cloud_)
        {
            return true;
        }

        PointCloud2 out;

        pcl::toROSMsg(
            *filtered,
            out);

        // Filtering does not change the acquisition time used for motion TF.
        out.header.stamp = msg->header.stamp;

        out.header.frame_id =
            msg->header.frame_id;

        pub_->publish(out);

        if (filtered->empty())
        {
            RCLCPP_INFO_THROTTLE(
                get_logger(),
                *get_clock(),
                1000,
                "Fresh scan contains no valid returns -> publish empty cloud heartbeat");
        }
        return true;
    }

private:

    double ego_radius_;
    double ego_r2_;

    double ground_margin_;
    double ground_z_;
    std::string ground_frame_;
    struct PendingCloud {
        PointCloud2::SharedPtr message;
        std::chrono::steady_clock::time_point received;
    };
    std::deque<PendingCloud> pending_;
    rclcpp::TimerBase::SharedPtr retry_timer_;

    bool publish_empty_cloud_{true};

    std::shared_ptr<
        tf2_ros::Buffer>
        tf_buffer_;

    std::shared_ptr<
        tf2_ros::TransformListener>
        tf_listener_;

    rclcpp::Subscription<
        PointCloud2>::SharedPtr sub_;

    rclcpp::Publisher<
        PointCloud2>::SharedPtr pub_;
};

int main(
    int argc,
    char* argv[])
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<
            MR20Filter>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
