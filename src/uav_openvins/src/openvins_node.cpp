#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "core/VioManager.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "utils/print.h"

class OpenVinsNode : public rclcpp::Node
{
    using Image = sensor_msgs::msg::Image;
    using Imu = sensor_msgs::msg::Imu;
    using Odometry = nav_msgs::msg::Odometry;

    struct StereoPair
    {
        Image::ConstSharedPtr left;
        Image::ConstSharedPtr right;
    };

public:
    OpenVinsNode() : Node("openvins_node")
    {
        auto config = declare_parameter<std::string>("config_file", "");
        if (config.empty()) {
            config = ament_index_cpp::get_package_share_directory("uav_openvins")
                + "/config/openvins_estimator.yaml";
        }

        auto parser = std::make_shared<ov_core::YamlParser>(config);
        ov_msckf::VioManagerOptions options;
        std::string verbosity = "INFO";
        parser->parse_config("verbosity", verbosity);
        ov_core::Printer::setPrintLevel(verbosity);
        options.print_and_load(parser);
        if (!parser->successful())
            throw std::invalid_argument("OpenVINS config could not be loaded");
        options.use_multi_threading_subs = false;
        options.use_multi_threading_pubs = false;
        time_offset_ = options.calib_camimu_dt;
        vio_ = std::make_unique<ov_msckf::VioManager>(options);

        output_ = create_publisher<Odometry>(
            declare_parameter<std::string>("odom_topic", "/uav_vio/openvins_odom"), 10);
        const auto qos = rclcpp::SensorDataQoS();
        left_.subscribe(this, "/sim_camera/stereo/left/image_raw", qos.get_rmw_qos_profile());
        right_.subscribe(this, "/sim_camera/stereo/right/image_raw", qos.get_rmw_qos_profile());
        stereo_.connectInput(left_, right_);
        stereo_.registerCallback(&OpenVinsNode::receivePair, this);
        imu_ = create_subscription<Imu>(
            "/sim/imu", rclcpp::SensorDataQoS().keep_last(500),
            [this](const Imu::ConstSharedPtr msg) {
                const double stamp = rclcpp::Time(msg->header.stamp).seconds();
                if (stamp <= latest_imu_)
                    return;
                ov_core::ImuData reading;
                reading.timestamp = stamp;
                reading.wm << msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z;
                reading.am << msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z;
                if (!reading.wm.allFinite() || !reading.am.allFinite())
                    return;
                vio_->feed_measurement_imu(reading);
                latest_imu_ = stamp;
                processPairs();
            });
    }

private:
    void receivePair(const Image::ConstSharedPtr &left, const Image::ConstSharedPtr &right)
    {
        if (pending_.size() == 10)
            pending_.pop_front();
        pending_.push_back({left, right});
        processPairs();
    }
    void processPairs()
    {
        while (!pending_.empty()) {
            const auto pair = pending_.front();
            const double stamp = rclcpp::Time(pair.left->header.stamp).seconds();
            if (stamp + time_offset_ >= latest_imu_)
                return;
            pending_.pop_front();
            if (stamp <= last_image_)
                continue;
            last_image_ = stamp;

            ov_core::CameraData data;
            data.timestamp = stamp;
            data.sensor_ids = {0, 1};
            try {
                for (const auto &msg : {pair.left, pair.right}) {
                    const auto image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
                    data.images.push_back(image->image);
                    data.masks.push_back(cv::Mat::zeros(image->image.size(), CV_8UC1));
                }
            } catch (const cv_bridge::Exception &error) {
                RCLCPP_WARN(get_logger(), "%s", error.what());
                continue;
            }
            vio_->feed_measurement_camera(data);
            // Startup zero-velocity updates advance the state before the first visual update.
            if (vio_->get_state()->_timestamp == stamp)
                publishPose(pair.left->header.stamp);
        }
    }

    void publishPose(const builtin_interfaces::msg::Time &stamp)
    {
        const auto state = vio_->get_state();
        const auto imu = state->_imu;
        const Eigen::Matrix3d world_from_imu = imu->Rot().transpose();
        const Eigen::Quaterniond orientation(world_from_imu);
        const Eigen::Vector3d position = imu->pos();
        const Eigen::Matrix<double, 6, 6> local_cov =
            ov_msckf::StateHelper::get_marginal_covariance(state, {imu->p(), imu->q()});
        // OpenVINS stores attitude error in the IMU frame. ROS uses fixed world axes.
        Eigen::Matrix<double, 6, 6> jacobian = Eigen::Matrix<double, 6, 6>::Identity();
        jacobian.bottomRightCorner<3, 3>() = world_from_imu;
        const Eigen::Matrix<double, 6, 6> covariance = jacobian * local_cov * jacobian.transpose();
        if (!position.allFinite() || !orientation.coeffs().allFinite() || !covariance.allFinite())
            return;

        Odometry message;
        message.header.stamp = stamp;
        message.header.frame_id = "mb02_openvins_odom";
        message.child_frame_id = "imu0";
        message.pose.pose.position.x = position.x();
        message.pose.pose.position.y = position.y();
        message.pose.pose.position.z = position.z();
        message.pose.pose.orientation.x = orientation.x();
        message.pose.pose.orientation.y = orientation.y();
        message.pose.pose.orientation.z = orientation.z();
        message.pose.pose.orientation.w = orientation.w();
        Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(message.pose.covariance.data()) = covariance;
        output_->publish(message);
    }

    std::unique_ptr<ov_msckf::VioManager> vio_;
    message_filters::Subscriber<Image> left_, right_;
    message_filters::TimeSynchronizer<Image, Image> stereo_{10};
    rclcpp::Subscription<Imu>::SharedPtr imu_;
    rclcpp::Publisher<Odometry>::SharedPtr output_;
    std::deque<StereoPair> pending_;
    double latest_imu_{-1};
    double last_image_{-1};
    double time_offset_{0};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OpenVinsNode>());
    rclcpp::shutdown();
}