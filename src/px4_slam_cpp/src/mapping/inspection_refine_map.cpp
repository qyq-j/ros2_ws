#include <px4_slam_cpp/offline_refinement.hpp>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <fstream>
#include <iostream>

int main(int argc,char **argv) {
    using namespace inspection_scene;
    try {
        if(argc!=4)throw std::runtime_error("usage: inspection_refine_map KEYFRAME_ARCHIVE NEW_OUTPUT.pcd NEW_REPORT.json");
        const std::filesystem::path archive(argv[1]),output(argv[2]),report(argv[3]);
        if(std::filesystem::exists(output)||std::filesystem::exists(report))throw std::runtime_error("Refinement outputs already exist; choose a new destination");
        auto frames=readKeyframes(archive);auto result=refineKeyframes(frames);
        auto merged=Cloud::Ptr(new Cloud);
        for(const auto &f:frames){Cloud world;pcl::transformPointCloud(*f.body,world,f.pose.matrix().cast<float>());*merged+=world;}
        // Keep unmatched/newly observed surfaces; never erase points just to
        // improve the score. Spatial sampling only removes redundant density.
        auto sampled=Store::downsample(merged,.20,5000000);
        const auto temporary=output.string()+".tmp";
        if(pcl::io::savePCDFileBinary(temporary,*sampled)<0)throw std::runtime_error("Cannot save refined map");
        std::filesystem::rename(temporary,output);
        const auto poses=report.string()+".poses.txt";
        std::ofstream journal(poses);journal.precision(17);
        for(const auto &f:frames){Eigen::Quaterniond q(f.pose.linear());journal<<f.id<<' '<<f.stamp<<' '<<f.pose.translation().transpose()<<' '<<q.w()<<' '<<q.vec().transpose()<<'\n';}
        journal.flush();if(!journal)throw std::runtime_error("Cannot save refined pose journal");
        result.update({{"archive",std::filesystem::absolute(archive).string()},{"output_map",std::filesystem::absolute(output).string()},
                       {"input_points",merged->size()},{"output_points",sampled->size()},{"output_leaf_m",.20},{"pose_journal",poses}});
        std::ofstream stream(report);stream<<result.dump(2)<<'\n';stream.flush();if(!stream)throw std::runtime_error("Cannot save refinement quality report");
        std::cout<<"REFINEMENT_SAVED "<<output<<" quality="<<report<<std::endl;
    }catch(const std::exception &error){std::cerr<<error.what()<<std::endl;return 1;}
}
