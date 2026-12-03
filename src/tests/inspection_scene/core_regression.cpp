#include <px4_slam_cpp/inspection_scene.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <cassert>
#include <fstream>
#include <iostream>
#include <unistd.h>
using namespace inspection_scene;
template<class F> void refuses(F f){bool rejected=false;try{f();}catch(const std::exception&){rejected=true;}assert(rejected);}
Cloud::Ptr room() {
    auto map=Cloud::Ptr(new Cloud);
    for(float a=-8;a<=8;a+=.25)for(float b=-8;b<=8;b+=.25)map->emplace_back(a,b,0);
    for(float a=-8;a<=8;a+=.25)for(float z=0;z<=7;z+=.25){map->emplace_back(8,a,z);map->emplace_back(a,8,z);}
    for(float x=-4;x<=-2;x+=.25)for(float z=0;z<=4;z+=.25)map->emplace_back(x,-3,z);
    return map;
}
int main(int argc,char **argv) {
    if(argc==4&&std::string(argv[1])=="--capture") {
        const std::filesystem::path scene=argv[2],capture_directory=argv[3];Json metadata,capture;
        std::ifstream(scene/"scene.json")>>metadata;std::ifstream(capture_directory/"capture.json")>>capture;
        auto map=Store::downsample(Store::readCloud(scene/metadata.at("map_file").get<std::string>()),.25);
        auto source=Store::readCloud(capture_directory/"source_ego.pcd");Pose frozen=Pose::Identity();
        for(int i=0;i<4;++i)for(int j=0;j<4;++j)frozen.matrix()(i,j)=capture["scene_from_ego"][i][j];
        Eigen::Vector3d center(capture["center"][0],capture["center"][1],capture["center"][2]);
        const auto before=verifyCloud(source,map,frozen,center),checked=recoverCloud(source,map,frozen,center);
        std::cout<<"CAPTURE frozen="<<before.reason<<" rms="<<before.rms<<" stopped_recovery="<<checked.reason
            <<" surface="<<checked.rms<<" euclidean="<<checked.euclidean_rms<<" overlap="<<checked.overlap
            <<" geometry="<<checked.geometry<<" correction_m="<<checked.correction_m<<std::endl;
        assert(checked.accepted&&checked.rms<=.25&&checked.overlap>=.65&&checked.geometry>=.001);
        assert(checked.correction_m<=.25&&checked.correction_rad<=.035);
        assert((checked.scene_from_ego.linear()*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()<1e-6);
        for(int axis=0;axis<3;++axis) {
            Pose wrong=checked.scene_from_ego;wrong.translation()[axis]+=1.;
            const auto rejected=verifyCloud(source,map,wrong,center);
            std::cout<<"CAPTURE shifted axis="<<axis<<" result="<<rejected.reason<<std::endl;
            assert(!rejected.accepted);
        }
        Pose outside=checked.scene_from_ego;outside.translation().x()+=4.;
        assert(!recoverCloud(source,map,outside,center).accepted);
        std::cout<<"PASS captured stop independently relocalized in gravity-aligned ENU; meter-scale XYZ verification errors and recovery outside 2m envelope rejected\n";
        return 0;
    }
    const auto root=std::filesystem::temp_directory_path()/("inspection_scene_test_"+std::to_string(getpid()));
    std::filesystem::create_directories(root);const auto source=root/"input.pcd";auto map=room();
    assert(pcl::io::savePCDFileBinary(source.string(),*map)==0);
    const Json reference={{"valid",true},{"lat",47.0},{"lon",8.0},{"alt",500.0}};
    {
        Store store(root/"site");refuses([&](){Store duplicate(root/"site");});
        auto scene=store.snapshot(source,reference);refuses([&](){store.load(true);});
        const std::vector<Eigen::Vector3d> points{{0,0,3},{3,2,4}};
        store.saveMission(scene,points);auto loaded=store.load(true);assert(loaded.waypoints.size()==2);
        assert((loaded.waypoints.back()-points.back()).norm()<1e-9);
        refuses([&](){store.saveMission(scene,{{8,0,3}});});
        refuses([&](){store.saveMission(scene,{{NAN,0,3}});});
        refuses([&](){store.saveMission(scene,{{0,0,-3}});});
        refuses([&](){store.saveMission(scene,{{50,0,3}});});
        const auto protected_id=scene.metadata["map_id"].get<std::string>();
        for(int i=0;i<4;++i)scene=store.snapshot(source,reference);
        assert(std::filesystem::exists(root/"site/versions"/(protected_id+".pcd")));
        size_t retained=0;for(const auto &p:std::filesystem::directory_iterator(root/"site/versions")){(void)p;++retained;}
        assert(retained<=3);refuses([&](){store.load(true);});
        assert(store.load(false).waypoints.empty()); // Edit can repair a stale task.
        store.saveMission(scene,points);assert(store.load(true).waypoints.size()==2);
        auto invalid=scene.metadata;invalid["map_file"]="../../input.pcd";
        {std::ofstream f(root/"site/scene.json");f<<invalid;}
        refuses([&](){store.load(false);});
        {std::ofstream f(root/"site/scene.json");f<<scene.metadata;}
        {std::ofstream f(root/"site"/scene.metadata["map_file"].get<std::string>(),std::ios::app);f<<"changed";}
        refuses([&](){store.load(true);});
    }
    {
        std::ofstream huge(root/"huge.pcd");huge<<"POINTS 5000000000\nDATA binary\n";huge.close();
        refuses([&](){Store::readCloud(root/"huge.pcd");});
    }
    std::cout<<"PASS immutable map versions, exclusive session, bounded snapshots, map-bound mission, clearance, corrupt/oversized/path-traversal rejection\n";
    const Json current={{"valid",true},{"lat",47.00001},{"lon",8.00002},{"alt",501.5}};
    const auto geo=geographicGuess(reference,current);assert(geo.translation().x()>1&&geo.translation().y()>1&&geo.translation().z()==1.5);
    refuses([&](){geographicGuess(Json{{"valid",false}},current);});
    Pose truth=Pose::Identity();truth.linear()=Eigen::AngleAxisd(.12,Eigen::Vector3d::UnitZ()).toRotationMatrix();truth.translation()=Eigen::Vector3d(2,-1,.3);
    auto source_cloud=Cloud::Ptr(new Cloud);pcl::transformPointCloud(*map,*source_cloud,truth.inverse().matrix().cast<float>());
    Pose guess=truth;guess.translation()+=Eigen::Vector3d(.3,-.2,.1);guess.linear()=guess.linear()*Eigen::AngleAxisd(.03,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const auto match=registerCloud(source_cloud,map,guess,Eigen::Vector3d::Zero());
    std::cout<<"MATCH "<<match.reason<<" rms="<<match.rms<<" overlap="<<match.overlap<<" geometry="<<match.geometry<<std::endl;
    assert(match.accepted&&(match.scene_from_ego.translation()-truth.translation()).norm()<.06);
    assert(Eigen::AngleAxisd(truth.linear().transpose()*match.scene_from_ego.linear()).angle()<.015);
    Pose tilted_seed=guess;tilted_seed.linear()*=Eigen::AngleAxisd(.02,Eigen::Vector3d::UnitX()).toRotationMatrix();
    const auto gravity_match=registerCloud(source_cloud,map,tilted_seed,Eigen::Vector3d::Zero());
    assert(gravity_match.accepted&&(gravity_match.scene_from_ego.linear()*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()<1e-6);
    const auto verified=verifyCloud(source_cloud,map,truth,Eigen::Vector3d::Zero());
    assert(verified.accepted&&verified.metric=="fixed_surface"&&verified.rms<=.25&&verified.correction_m<=.25);
    // The diagnostic accounting must not alter acceptance or hide unknown
    // cells; the final accepted set is a subset of near-map normal support.
    assert(verified.surface_sample_points>0);
    assert(verified.near_map_points>=verified.matched_surface_points);
    assert(verified.valid_source_normals>=verified.matched_surface_points);
    assert(verified.valid_target_normals>=verified.aligned_surface_normals);
    assert(verified.aligned_surface_normals==verified.matched_surface_points);
    assert((verified.scene_from_ego.matrix()-truth.matrix()).norm()<1e-12);
    // Legacy overlap counts every live point, including returns beyond the
    // archived survey. A verified ray-coverage cache removes only truly
    // unobserved volume, with at least 35% of the scan still supporting ICP.
    SceneCoverage observed;
    for(const auto &p:*map) {
        for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx)
            observed.observed.insert(CoverageCell{static_cast<int>(std::floor(p.x))+dx,
                                      static_cast<int>(std::floor(p.y))+dy,
                                      static_cast<int>(std::floor(p.z))+dz});
    }
    auto partial=Cloud::Ptr(new Cloud(*source_cloud));
    for(int i=0;i<12000;++i) {
        // These are outside the saved room but within the 32m local scan.
        partial->emplace_back(15.f+float(i%60)*.16f,
                              -8.f+float((i/60)%50)*.32f,
                              10.f+float(i/3000)*1.5f);
    }
    const auto partial_raw=verifyCloud(partial,map,truth,Eigen::Vector3d::Zero());
    const auto partial_known=verifyCloud(partial,map,truth,Eigen::Vector3d::Zero(),&observed);
    std::cout<<"PARTIAL_MAP raw="<<partial_raw.overlap
             <<" visible="<<partial_known.overlap
             <<" observed_fraction="<<partial_known.coverage_fraction
             <<" result="<<partial_known.reason<<std::endl;
    assert(!partial_raw.accepted);
    assert(partial_known.accepted);
    assert(partial_known.coverage_fraction>=.35&&partial_known.coverage_fraction<1.);
    assert(partial_known.overlap>=.65&&partial_known.geometry>=.001);

    // New obstacles inside HISTORICALLY OBSERVED FREE cells must still count
    // as mismatches. Generate every point in SAVED SCENE coordinates, then
    // invert the known map->ego transform before feeding the live scanner.
    // Feeding scene points directly as ego coordinates masked this regression.
    // The 0.5m lattice also produces independent 0.3m ICP voxels: repeated
    // points inside one voxel should not pretend to be new spatial evidence.
    auto moderately_changed=Cloud::Ptr(new Cloud(*source_cloud));
    auto blocked=Cloud::Ptr(new Cloud(*source_cloud));
    size_t added=0;
    for(float x=-6.f;x<=6.001f;x+=.5f)
        for(float y=-6.f;y<=6.001f;y+=.5f)
            for(float z=1.f;z<=5.001f;z+=.5f) {
                const Eigen::Vector3d occupied_scene(x,y,z);
                observed.observed.insert(CoverageCell{
                    static_cast<int32_t>(std::floor(x)),
                    static_cast<int32_t>(std::floor(y)),
                    static_cast<int32_t>(std::floor(z))});
                const Eigen::Vector3d occupied_ego=truth.inverse()*occupied_scene;
                const pcl::PointXYZ return_point(
                    static_cast<float>(occupied_ego.x()),
                    static_cast<float>(occupied_ego.y()),
                    static_cast<float>(occupied_ego.z()));
                blocked->push_back(return_point);
                if((++added)%5==0)moderately_changed->push_back(return_point);
            }
    const auto partial_change=verifyCloud(moderately_changed,map,truth,Eigen::Vector3d::Zero(),&observed);
    const auto obstacle=verifyCloud(blocked,map,truth,Eigen::Vector3d::Zero(),&observed);
    std::cout<<"KNOWN_FREE_NEW_OBSTACLES moderate_overlap="<<partial_change.overlap
             <<" severe_overlap="<<obstacle.overlap
             <<" observed_fraction="<<obstacle.coverage_fraction
             <<" severe_result="<<obstacle.reason<<std::endl;
    // Minor changes lower the overlap but do not necessarily invalidate
    // localization. Extensive independent changes must fail the 0.65 gate.
    assert(partial_change.overlap<verified.overlap);
    assert(obstacle.coverage_fraction>=.35);
    assert(obstacle.overlap<.65&& !obstacle.accepted);
    std::cout<<"PASS partial-map unknown returns excluded; known-free new obstacles counted and extensive changes rejected\n";
    for(int axis=0;axis<3;++axis) {
        Pose wrong=truth;wrong.translation()[axis]+=.8;
        const auto invalid=verifyCloud(source_cloud,map,wrong,Eigen::Vector3d::Zero());
        std::cout<<"SURFACE_SHIFT axis="<<axis<<" reason="<<invalid.reason<<" overlap="<<invalid.overlap
            <<" geometry="<<invalid.geometry<<" correction="<<invalid.correction_m<<std::endl;
        assert(!invalid.accepted);
    }
    Pose wrong_yaw=truth;wrong_yaw.linear()*=Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    assert(!verifyCloud(source_cloud,map,wrong_yaw,Eigen::Vector3d::Zero()).accepted);
    std::cout<<"PASS fixed-frame surface monitoring preserves TF, checks bounded XYZ/yaw correction and rejects real drift\n";
    // A fresh PX4 heading has not inherited the survey's yaw calibration.
    // Check recovery within the initial-pose envelope against known geometry,
    // with a noisy scan rather than an exact duplicate of the stored map.
    auto noisy=Cloud::Ptr(new Cloud(*source_cloud));
    for(size_t i=0;i<noisy->size();++i) {
        noisy->at(i).x+=.015*std::sin(i*.23);
        noisy->at(i).y+=.017*std::cos(i*.17);
        noisy->at(i).z+=.012*std::sin(i*.11);
    }
    Pose yaw_guess=truth;
    yaw_guess.linear()*=Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    yaw_guess.translation()+=Eigen::Vector3d(.3,-.2,.1);
    const auto heading_match=registerCloud(noisy,map,yaw_guess,Eigen::Vector3d::Zero());
    std::cout<<"HEADING rms="<<heading_match.rms<<" yaw_error="<<Eigen::AngleAxisd(truth.linear().transpose()*heading_match.scene_from_ego.linear()).angle()<<std::endl;
    assert(heading_match.accepted&&heading_match.rms<=.25&&heading_match.overlap>=.65&&heading_match.geometry>=.001);
    assert((heading_match.scene_from_ego.translation()-truth.translation()).norm()<.1);
    assert(Eigen::AngleAxisd(truth.linear().transpose()*heading_match.scene_from_ego.linear()).angle()<.015);
    Pose tilted=truth;tilted.linear()*=Eigen::AngleAxisd(.12,Eigen::Vector3d::UnitX()).toRotationMatrix();
    const auto unsafe=registerCloud(source_cloud,map,tilted,Eigen::Vector3d::Zero());
    assert(!unsafe.accepted);
    auto floor=Cloud::Ptr(new Cloud);for(float x=-8;x<=8;x+=.25)for(float y=-8;y<=8;y+=.25)floor->emplace_back(x,y,0);
    const auto degenerate=registerCloud(floor,floor,Pose::Identity(),Eigen::Vector3d::Zero());
    assert(!degenerate.accepted&&degenerate.reason=="DEGENERATE_GEOMETRY");
    const auto floor_monitor=verifyCloud(floor,floor,Pose::Identity(),Eigen::Vector3d::Zero());
    assert(!floor_monitor.accepted&&floor_monitor.reason=="DEGENERATE_GEOMETRY");
    auto unrelated=Cloud::Ptr(new Cloud(*source_cloud));for(auto &p:*unrelated)p.z+=100;
    assert(!registerCloud(unrelated,map,guess,Eigen::Vector3d::Zero()).accepted);
    assert(!verifyCloud(unrelated,map,truth,Eigen::Vector3d::Zero()).accepted);
    std::cout<<"PASS known/noisy XYZ and 23-degree yaw relocation, excessive tilt rejection, ENU translation, floor degeneracy and unrelated scans\n";
    std::filesystem::remove_all(root);
}
