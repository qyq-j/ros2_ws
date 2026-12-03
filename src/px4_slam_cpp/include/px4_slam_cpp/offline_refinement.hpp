#pragma once
#include <px4_slam_cpp/inspection_scene.hpp>

namespace inspection_scene {
struct RefinementFrame {
    size_t id=0;
    double stamp=0;
    Pose initial=Pose::Identity(),pose=Pose::Identity();
    Cloud::Ptr body{new Cloud};
};
// Read the LAST pose-journal entry for every body cloud, including frozen
// keyframes. Refine only the saved map: no ROS publishers, TF, or flight owner.
std::vector<RefinementFrame> readKeyframes(const std::filesystem::path &archive);
Json refineKeyframes(std::vector<RefinementFrame> &frames,int sweeps=6);
}
