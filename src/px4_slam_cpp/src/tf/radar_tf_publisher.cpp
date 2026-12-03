#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <cmath>
#include <vector>
#include <tuple>
#include <set>
#include <stdexcept>

using namespace std::chrono_literals;

// =========================
// RPY → Quaternion
// =========================
void rpyToQuaternion(
    double roll, double pitch, double yaw,
    double& qx, double& qy, double& qz, double& qw)
{
    double cy = cos(yaw * 0.5);
    double sy = sin(yaw * 0.5);
    double cp = cos(pitch * 0.5);
    double sp = sin(pitch * 0.5);
    double cr = cos(roll * 0.5);
    double sr = sin(roll * 0.5);

    qw = cr * cp * cy + sr * sp * sy;
    qx = sr * cp * cy - cr * sp * sy;
    qy = cr * sp * cy + sr * cp * sy;
    qz = cr * cp * sy - sr * sp * cy;
}

class RadarTfPublisher : public rclcpp::Node
{
public:
    RadarTfPublisher()
        : Node("radar_tf_publisher")
    {
        // ========== TF Broadcaster ==========
        tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

        // Rigid sensor mounts are timeless; acquisition-time TF must not depend
        // on when a 50 Hz timer most recently repeated the same transform.

        // ========== 雷达位姿 (child, x, y, z, roll, pitch, yaw) ==========
        radar_poses_ = {
            {"mr20_front_link",  0.04,  0.00,  0.08, 0.0, 0.0, 0.0},
            {"mr20_left_link",   0.00,  0.02,  0.08, 0.0, 0.0, M_PI / 2},
            {"mr20_right_link",  0.00, -0.02,  0.08, 0.0, 0.0, -M_PI / 2},
            {"mr20_back_link",  -0.04,  0.00,  0.08, 0.0, 0.0, M_PI},
            {"mr20_up_link",     0.00,  0.00,  0.12, 0.0, -M_PI / 2, 0.0},
            {"mr20_down_link",   0.00,  0.00, -0.02, 0.0, M_PI / 2, 0.0},
        };
        const bool publish_radars = declare_parameter<bool>("publish_radar_mounts", true);
        if (!publish_radars) radar_poses_.clear();

        // ========== 激光雷达位姿 ==========
        const auto xyz=declare_parameter<std::vector<double>>("lidar_xyz",{0.,0.,.08});
        const auto rpy=declare_parameter<std::vector<double>>("lidar_rpy",{0.,0.,0.});
        if(xyz.size()!=3||rpy.size()!=3)throw std::invalid_argument("LiDAR mounting requires XYZ and RPY triples");
        for(const auto &v:{xyz,rpy})for(double x:v)if(!std::isfinite(x))throw std::invalid_argument("Nonfinite LiDAR mounting");
        lidar_poses_ = {{"mid360s",xyz[0],xyz[1],xyz[2],rpy[0],rpy[1],rpy[2]}};

        // Gazebo Classic may use the included model's scoped link name in
        // PointCloud2.header.frame_id. Both names refer to the same rigid link.
        // Keep the original frame and point timestamps; never strip arbitrary
        // model prefixes (which could belong to another UAV).
        lidar_alias_frames_ = declare_parameter<std::vector<std::string>>(
            "lidar_alias_frames", {"mid360s::mid360s", "unitree_lidar", "unitree_lidar::unitree_lidar"});
        std::set<std::string> aliases;
        for (const auto &alias : lidar_alias_frames_) {
            if (alias.empty() || alias == "base_link" || alias == "mid360s" ||
                alias.front() == '/' || !aliases.insert(alias).second)
                throw std::invalid_argument("Invalid or duplicate LiDAR TF alias: " + alias);
            for (const auto &mount : radar_poses_)
                if (alias == std::get<0>(mount))
                    throw std::invalid_argument("LiDAR alias conflicts with radar TF: " + alias);
        }

        // gazebo_ros_ray_sensor may publish the nested model's scoped link
        // name when frame_name is not set at the plugin root. These are the
        // exact include names in iris_mr20_2mmw, not arbitrary prefix removal.
        radar_aliases_ = {{"mr20_up_link", "mr20_up::mr20_up_link"},
                          {"mr20_down_link", "mr20_down::mr20_down_link"}};
        if (!publish_radars) radar_aliases_.clear();
        for (const auto &[parent, alias] : radar_aliases_) {
            (void)parent;
            if (!aliases.insert(alias).second)
                throw std::invalid_argument("LiDAR alias conflicts with radar alias: " + alias);
        }

        publishTfs();
        RCLCPP_INFO(this->get_logger(), "Static radar/LiDAR mounting TF published; %zu LiDAR aliases",
                    lidar_alias_frames_.size());
    }

private:
    void publishTfs()
    {
        auto stamp = this->now();

        // ✅ 毫米波雷达
        for (const auto& [child, x, y, z, roll, pitch, yaw] : radar_poses_) {
            double qx, qy, qz, qw;
            rpyToQuaternion(roll, pitch, yaw, qx, qy, qz, qw);
            publishTransform(stamp, child, x, y, z, qx, qy, qz, qw);
        }

        // ✅ 激光雷达
        for (const auto& [child, x, y, z, roll, pitch, yaw] : lidar_poses_) {
            double qx, qy, qz, qw;
            rpyToQuaternion(roll, pitch, yaw, qx, qy, qz, qw);
            publishTransform(stamp, child, x, y, z, qx, qy, qz, qw);
        }

        for (const auto &alias : lidar_alias_frames_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header.stamp = stamp;
            tf.header.frame_id = "mid360s";
            tf.child_frame_id = alias;
            tf.transform.rotation.w = 1.0;
            tf_broadcaster_->sendTransform(tf);
            RCLCPP_INFO(get_logger(), "LiDAR frame alias: mid360s -> %s (identity)", alias.c_str());
        }
        for (const auto &[parent, alias] : radar_aliases_) {
            geometry_msgs::msg::TransformStamped tf;
            tf.header.stamp = stamp;
            tf.header.frame_id = parent;
            tf.child_frame_id = alias;
            tf.transform.rotation.w = 1.0;
            tf_broadcaster_->sendTransform(tf);
        }
    }

    void publishTransform(
        const rclcpp::Time& stamp,
        const std::string& child,
        double x, double y, double z,
        double qx, double qy, double qz, double qw)
    {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = "base_link";
        tf.child_frame_id = child;

        tf.transform.translation.x = x;
        tf.transform.translation.y = y;
        tf.transform.translation.z = z;

        tf.transform.rotation.x = qx;
        tf.transform.rotation.y = qy;
        tf.transform.rotation.z = qz;
        tf.transform.rotation.w = qw;

        tf_broadcaster_->sendTransform(tf);
    }

    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<std::tuple<std::string, double, double, double, double, double, double>> radar_poses_;
    std::vector<std::tuple<std::string, double, double, double, double, double, double>> lidar_poses_;
    std::vector<std::string> lidar_alias_frames_;
    std::vector<std::pair<std::string, std::string>> radar_aliases_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RadarTfPublisher>());
    rclcpp::shutdown();
    return 0;
}
