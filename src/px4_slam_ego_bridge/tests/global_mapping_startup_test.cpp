#define FASTLIO_GLOBAL_REGRESSION
#include "../src/fastlio_global_mapper.cpp"

#include <iostream>
#include <stdexcept>
#include <unistd.h>

namespace px4_slam_ego_bridge {
class GlobalMapperRegression {
    using Cloud = sensor_msgs::msg::PointCloud2;
    using Odom = nav_msgs::msg::Odometry;
    static constexpr int64_t start_ns = 100000000000LL;

    static void require(bool condition, const char *message) {
        if (!condition) throw std::runtime_error(message);
    }

    static std_msgs::msg::String::SharedPtr statusMessage(const std::string &text) {
        auto message = std::make_shared<std_msgs::msg::String>();
        message->data = text;
        return message;
    }

    template<class Message>
    static void deliver(const std::shared_ptr<rclcpp::Subscription<Message>> &subscription,
                        const std::shared_ptr<Message> &message) {
        // Exercise the production subscription callback without DDS or an executor.
        std::shared_ptr<void> erased = message;
        const rmw_message_info_t information{};
        subscription->handle_message(erased, rclcpp::MessageInfo(information));
    }

    static Odom::SharedPtr odometry(int64_t stamp_ns) {
        auto message = std::make_shared<Odom>();
        message->header.stamp = rclcpp::Time(stamp_ns);
        message->header.frame_id = "camera_init";
        message->child_frame_id = "body";
        message->pose.pose.orientation.w = 1.0;
        return message;
    }

    static Cloud::SharedPtr roomCloud(int64_t stamp_ns) {
        MappingCloud room;
        for (int i = -6; i <= 6; ++i) {
            for (int j = -6; j <= 6; ++j) {
                const float a = i * 0.5f, b = j * 0.5f;
                room.emplace_back(a, b, -1.0f);
                room.emplace_back(a, b, 4.0f);
                room.emplace_back(a, -3.0f, b + 1.5f);
                room.emplace_back(a, 3.0f, b + 1.5f);
                room.emplace_back(-3.0f, a, b + 1.5f);
                room.emplace_back(3.0f, a, b + 1.5f);
            }
        }
        auto message = std::make_shared<Cloud>();
        pcl::toROSMsg(room, *message);
        message->header.stamp = rclcpp::Time(stamp_ns);
        message->header.frame_id = "body";
        return message;
    }

    static void feed(FastlioGlobalMapper &node, int64_t stamp_ns) {
        deliver(node.odom_sub_, odometry(stamp_ns));
        deliver(node.cloud_sub_, roomCloud(stamp_ns));
        node.process();
    }

    static rclcpp::NodeOptions options(const std::filesystem::path &map,
                                      bool explicitly_wait) {
        std::vector<rclcpp::Parameter> parameters{
            {"map_file_path", map.string()}, {"native_offline_mode", true},
            {"auto_save", false}};
        if (explicitly_wait) parameters.emplace_back("wait_for_mapping_startup", true);
        return rclcpp::NodeOptions().parameter_overrides(parameters);
    }

    static void stagedBackend(const std::filesystem::path &directory) {
        auto node = std::make_shared<FastlioGlobalMapper>(options(directory / "staged.pcd", true));
        node->timer_->cancel();
        node->frontendStatus(statusMessage("TRACKING_OK"));
        require(node->wait_for_mapping_startup_ && node->mapping_startup_sub_,
                "Staged backend did not subscribe to frontend mapping readiness");

        feed(*node, 90000000000LL);
        require(!node->aligned_, "Warmup odometry locked the native mapping frame early");
        require(!node->pending_ && node->graph_.frames.empty() && node->cache_.empty(),
                "Warmup cloud reached the global map archive");

        // Also prove that readiness, rather than missing alignment/tracking,
        // is the reason no warmup geometry is admitted.
        node->aligned_ = true;
        node->native_frame_ = "camera_init";
        for (int i = 0; i < 8; ++i) feed(*node, 95000000000LL + i * 100000000LL);
        require(node->graph_.frames.empty() && node->good_frames_ == 0,
                "Healthy aligned LIO bypassed startup mapping admission");
        require(node->last_status_ == "WAIT_LIO_STABLE_FOR_MAPPING",
                "Backend did not report the startup wait condition");
        std::string save_result;
        require(!node->save(save_result) && !std::filesystem::exists(directory / "staged.pcd"),
                "Map saving accepted an empty warmup archive");

        for (const auto *text : {"", "LIO_WARMUP start_stamp_ns=100000000000",
             "MAPPING_PAUSED start_stamp_ns=100000000000", "MAPPING_ACTIVE",
             "MAPPING_ACTIVE start_stamp_ns=0", "MAPPING_ACTIVE start_stamp_ns=-1",
             "MAPPING_ACTIVE start_stamp_ns=nan", "MAPPING_ACTIVE start_stamp_ns=100000000000junk"}) {
            deliver(node->cloud_sub_, roomCloud(start_ns - 100000000LL));
            node->mappingStartupStatus(statusMessage(text));
            node->process();
            require(!node->mapping_startup_ready_ && !node->pending_ && node->graph_.frames.empty(),
                    "Malformed or inactive mapping status admitted a warmup cloud");
        }

        deliver(node->cloud_sub_, roomCloud(start_ns - 100000000LL));
        require(static_cast<bool>(node->pending_), "Fixture failed to queue a warmup cloud");
        node->mappingStartupStatus(statusMessage("MAPPING_ACTIVE start_stamp_ns=100000000000"));
        require(node->mapping_startup_ready_ && node->mapping_start_stamp_ == 100.0 && !node->pending_,
                "Activation did not establish the acquisition boundary and discard queued warmup");

        node->aligned_ = false;
        feed(*node, start_ns - 100000000LL);
        require(!node->aligned_, "Delayed warmup odometry fixed the native frame after activation");
        require(node->graph_.frames.empty() && node->good_frames_ == 0,
                "Delayed pre-activation cloud entered recovery verification or map storage");

        for (int i = 0; i < 8; ++i) feed(*node, start_ns + i * 100000000LL);
        require(node->trusted_ && !node->graph_.frames.empty() && !node->cache_.empty(),
                "Valid post-activation room geometry did not produce a trusted keyframe");
        require(std::filesystem::exists(node->directory_ / "0.pcd"),
                "Post-activation keyframe was not archived by the production backend");
        for (const auto &frame : node->graph_.frames)
            require(frame.stamp >= 100.0, "Archive contains a pre-activation keyframe");

        const auto count_before_pause = node->graph_.frames.size();
        deliver(node->cloud_sub_, roomCloud(start_ns + 2000000000LL));
        node->mappingStartupStatus(statusMessage("MAPPING_PAUSED start_stamp_ns=100000000000"));
        node->process();
        require(!node->mapping_startup_ready_ && !node->pending_ &&
                    node->graph_.frames.size() == count_before_pause && node->mapping_start_stamp_ == 100.0,
                "Pause admitted a pending cloud or changed the original mapping boundary");
        node->mappingStartupStatus(statusMessage("MAPPING_ACTIVE start_stamp_ns=100000000000"));
        require(node->mapping_startup_ready_ && node->mapping_start_stamp_ == 100.0,
                "Resume changed the frontend's original mapping boundary");
        feed(*node, start_ns - 100000000LL);
        require(node->graph_.frames.size() == count_before_pause,
                "Resume allowed a delayed warmup cloud into the existing archive");
        require(node->save(save_result) && std::filesystem::is_regular_file(directory / "staged.pcd"),
                "Trusted post-activation map could not be saved");
    }

    static void legacyBackend(const std::filesystem::path &directory) {
        auto node = std::make_shared<FastlioGlobalMapper>(options(directory / "legacy.pcd", false));
        node->timer_->cancel();
        require(!node->wait_for_mapping_startup_ && !node->mapping_startup_sub_,
                "Legacy backend unexpectedly requires the new mapping status topic");
        node->frontendStatus(statusMessage("TRACKING_OK"));
        for (int i = 0; i < 8; ++i) feed(*node, 30000000000LL + i * 100000000LL);
        require(node->aligned_ && node->trusted_ && !node->graph_.frames.empty(),
                "Legacy default no longer maps healthy LIO without startup status");
    }

public:
    static void run(const std::filesystem::path &directory) {
        stagedBackend(directory);
        legacyBackend(directory);
        std::cout << "PASS backend startup wait, native alignment admission, malformed status rejection, "
                     "acquisition cutoff, queued warmup discard, room keyframe/save, pause/resume and legacy bypass\n";
    }
};
} // namespace px4_slam_ego_bridge

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    char pattern[] = "/tmp/global_mapping_startup_XXXXXX";
    const char *created = ::mkdtemp(pattern);
    if (!created) {rclcpp::shutdown(); return 1;}
    const std::filesystem::path directory(created);
    int result = 0;
    try {
        px4_slam_ego_bridge::GlobalMapperRegression::run(directory);
    } catch (const std::exception &error) {
        std::cerr << "FAIL global mapping startup admission: " << error.what() << '\n';
        result = 1;
    }
    rclcpp::shutdown();
    std::error_code cleanup_error;
    std::filesystem::remove_all(directory, cleanup_error);
    return result;
}
