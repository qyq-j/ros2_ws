#include <px4_slam_cpp/inspection_scene.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace inspection_scene {
namespace fs=std::filesystem;
namespace {
std::string revision(){return std::to_string(std::chrono::system_clock::now().time_since_epoch().count());}
void atomicJson(const fs::path &path,const Json &data) {
    const fs::path temporary=path.string()+".tmp_"+revision();
    try {
        std::ofstream out(temporary);out<<data.dump(2)<<'\n';out.flush();
        if(!out)throw std::runtime_error("Cannot write "+temporary.string());
        out.close();fs::rename(temporary,path);
    }catch(...){std::error_code ec;fs::remove(temporary,ec);throw;}
}
Json readJson(const fs::path &path){std::ifstream input(path);if(!input)throw std::runtime_error("Missing "+path.string());Json j;input>>j;return j;}
bool pointsFree(const Cloud::ConstPtr &map,const std::vector<Eigen::Vector3d> &points,double clearance) {
    if(!map||map->empty()||!std::isfinite(clearance)||clearance<=0)return false;
    Eigen::Vector3d low=Eigen::Vector3d::Constant(1e9),high=Eigen::Vector3d::Constant(-1e9);
    for(const auto &p:*map){low=low.cwiseMin(p.getVector3fMap().cast<double>());high=high.cwiseMax(p.getVector3fMap().cast<double>());}
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(map);std::vector<int> ids(1);std::vector<float> distances(1);
    for(const auto &p:points)if(!p.allFinite()||p.cwiseAbs().maxCoeff()>100000||p.x()<low.x()-1||p.x()>high.x()+1||
        p.y()<low.y()-1||p.y()>high.y()+1||p.z()<low.z()+clearance||p.z()>high.z()+30||
        tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),1,ids,distances)<1||distances[0]<clearance*clearance)return false;
    return true;
}
}
Store::Store(fs::path directory):directory_(fs::absolute(directory).lexically_normal()) {
    fs::create_directories(directory_/"versions");
    lock_=::open((directory_/".scene.lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
    if(lock_<0||flock(lock_,LOCK_EX|LOCK_NB)!=0) {
        if(lock_>=0)::close(lock_);
        lock_=-1;
        throw std::runtime_error("Scene is already open by another process: "+directory_.string());
    }
}
Store::~Store(){if(lock_>=0){flock(lock_,LOCK_UN);::close(lock_);}}
std::string Store::digest(const fs::path &file) {
    std::ifstream input(file,std::ios::binary);if(!input)throw std::runtime_error("Cannot hash map");
    uint64_t hash=14695981039346656037ULL;char block[65536];
    while(input.read(block,sizeof(block))||input.gcount())for(std::streamsize i=0;i<input.gcount();++i){hash^=static_cast<unsigned char>(block[i]);hash*=1099511628211ULL;}
    if(!input.eof())throw std::runtime_error("Map read failed");
    std::ostringstream text;text<<std::hex<<std::setw(16)<<std::setfill('0')<<hash;return text.str();
}
Cloud::Ptr Store::readCloud(const fs::path &file) {
    if(!fs::is_regular_file(file)||fs::file_size(file)>512ULL*1024*1024)throw std::runtime_error("Map missing or larger than 512 MiB");
    std::ifstream header(file,std::ios::binary);std::string line;size_t points=0;bool data=false;
    for(int i=0;i<100&&std::getline(header,line);++i){std::istringstream row(line);std::string key;row>>key;if(key=="POINTS")row>>points;if(key=="DATA"){data=true;break;}}
    if(!data||points<300||points>5000000)throw std::runtime_error("PCD must contain 300..5000000 points");
    auto cloud=Cloud::Ptr(new Cloud);
    if(pcl::io::loadPCDFile(file.string(),*cloud)<0||cloud->size()!=points)throw std::runtime_error("Invalid PCD data");
    for(const auto &p:*cloud)if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
        std::max({std::abs(p.x),std::abs(p.y),std::abs(p.z)})>100000)throw std::runtime_error("Nonfinite or unreasonable map coordinates");
    return cloud;
}
Cloud::Ptr Store::downsample(const Cloud::ConstPtr &cloud,double leaf,size_t limit) {
    auto output=Cloud::Ptr(new Cloud);
    if(!std::isfinite(leaf)||leaf<=0||!limit)throw std::invalid_argument("Invalid voxel size/limit");
    for(int attempt=0;attempt<10;++attempt){pcl::VoxelGrid<pcl::PointXYZ> grid;grid.setInputCloud(cloud);grid.setLeafSize(leaf,leaf,leaf);grid.filter(*output);if(output->size()<=limit)return output;leaf*=1.5;}
    throw std::runtime_error("Unable to bound map point count");
}
bool Store::freeWaypoint(const Cloud::ConstPtr &map,const Eigen::Vector3d &p,double clearance) {
    return pointsFree(map,{p},clearance);
}
Scene Store::snapshot(const fs::path &source,const Json &reference) const {
    if(!fs::is_regular_file(source)||fs::file_size(source)>512ULL*1024*1024)throw std::runtime_error("Map missing or larger than 512 MiB");
    const std::string version=revision();
    const fs::path relative=fs::path("versions")/(version+".pcd"),destination=directory_/relative;
    fs::copy_file(source,destination,fs::copy_options::none);
    auto full=readCloud(destination);
    Scene scene;scene.map=downsample(full,.25);
    scene.metadata={{"schema",1},{"scene_id",directory_.filename().string()},{"map_id",version},
        {"map_file",relative.generic_string()},{"map_digest",digest(destination)},
        {"frame_id","inspection_map"},{"coordinates","ENU"},{"points",full->size()},
        {"px4_reference",reference},{"finalized",false}};
    atomicJson(directory_/"scene.json",scene.metadata);
    // Bound draft snapshots while retaining any version already bound to a task.
    std::string protected_version;
    if(fs::exists(directory_/"mission.json"))protected_version=readJson(directory_/"mission.json").at("map_id").get<std::string>();
    std::vector<fs::path> versions;
    for(const auto &entry:fs::directory_iterator(directory_/"versions"))if(entry.is_regular_file()&&entry.path().extension()==".pcd")versions.push_back(entry.path());
    std::sort(versions.rbegin(),versions.rend());
    for(size_t i=2;i<versions.size();++i)if(versions[i].stem()!=protected_version)fs::remove(versions[i]);
    return scene;
}
Scene Store::load(bool require_mission) const {
    Scene scene;scene.metadata=readJson(directory_/"scene.json");const auto &meta=scene.metadata;
    if(meta.at("schema")!=1||meta.at("frame_id")!="inspection_map"||meta.at("coordinates")!="ENU")throw std::runtime_error("Unsupported scene schema/frame");
    const fs::path relative=meta.at("map_file").get<std::string>();
    if(relative.is_absolute()||relative.parent_path()!=fs::path("versions")||relative.extension()!=".pcd")throw std::runtime_error("Map must be a scene-owned version file");
    const fs::path file=directory_/relative;
    if(!fs::is_regular_file(file)||fs::file_size(file)>512ULL*1024*1024||fs::is_symlink(file)||digest(file)!=meta.at("map_digest").get<std::string>())throw std::runtime_error("Scene map changed or checksum mismatch");
    scene.map=downsample(readCloud(file),.25);
    if(require_mission||fs::exists(directory_/"mission.json")) {
      try {
        const auto mission=readJson(directory_/"mission.json");
        if(mission.at("schema")!=1||mission.at("map_id")!=meta.at("map_id")||mission.at("map_digest")!=meta.at("map_digest")||
           mission.at("frame_id")!="inspection_map")throw std::runtime_error("Mission belongs to a different map version");
        const auto &points=mission.at("waypoints");
        if(!points.is_array()||points.empty()||points.size()>1000)throw std::runtime_error("Mission requires 1..1000 waypoints");
        for(const auto &wp:points)scene.waypoints.emplace_back(wp.at("x").get<double>(),wp.at("y").get<double>(),wp.at("z").get<double>());
        if(!pointsFree(scene.map,scene.waypoints,.8))throw std::runtime_error("Mission waypoint too close to the map or invalid");
      } catch(...) {if(require_mission)throw;scene.waypoints.clear();}
    }
    // Optional derived observation cache. A partial or stale cache is a
    // configuration error; absence retains conservative legacy full-scan ICP.
    const fs::path reference_dir=directory_/"localization"/"sc_seeded"/meta.at("map_id").get<std::string>();
    const fs::path coverage_meta=reference_dir/"coverage_v1.json";
    const fs::path coverage_file=reference_dir/"coverage_v1.pcd";
    if(fs::exists(coverage_meta)||fs::exists(coverage_file)) {
        if(!fs::is_regular_file(coverage_meta)||!fs::is_regular_file(coverage_file)||
           fs::is_symlink(coverage_meta)||fs::is_symlink(coverage_file))
            throw std::runtime_error("SC_COVERAGE_PARTIAL_CACHE");
        const auto record=readJson(coverage_meta);
        const auto manifest=readJson(reference_dir/"manifest.json");
        if(record.value("schema",0)!=1||record.value("method",std::string())!="archived_sensor_ray_voxels_v1"||
           record.value("map_id",std::string())!=meta.at("map_id")||
           record.value("map_digest",std::string())!=meta.at("map_digest")||
           record.value("map_sha256",std::string())!=manifest.at("map_sha256").get<std::string>()||
           record.value("poses_sha256",std::string())!=manifest.at("poses_sha256").get<std::string>()||
           record.value("leaf_m",0.)!=1.||
           record.value("pcd_fnv64",std::string())!=digest(coverage_file))
            throw std::runtime_error("SC_COVERAGE_MAP_BINDING_OR_DIGEST_MISMATCH");
        const auto cells=readCloud(coverage_file);
        const size_t expected=record.at("cells").get<size_t>();
        if(expected<300||expected>500000||cells->size()!=expected)
            throw std::runtime_error("SC_COVERAGE_CELL_COUNT_MISMATCH");
        auto result=std::make_shared<SceneCoverage>();
        for(const auto &point:*cells) {
            if(!result->observed.insert(CoverageCell{
                static_cast<int32_t>(std::floor(point.x/result->leaf)),
                static_cast<int32_t>(std::floor(point.y/result->leaf)),
                static_cast<int32_t>(std::floor(point.z/result->leaf))}).second)
                throw std::runtime_error("SC_COVERAGE_DUPLICATE_CELLS");
        }
        if(result->observed.size()!=expected)
            throw std::runtime_error("SC_COVERAGE_CELL_COUNT_MISMATCH");
        scene.coverage=std::move(result);
    }
    return scene;
}
void Store::saveMission(const Scene &scene,const std::vector<Eigen::Vector3d> &points) const {
    const auto current=readJson(directory_/"scene.json");
    if(current.at("map_id")!=scene.metadata.at("map_id")||current.at("map_digest")!=scene.metadata.at("map_digest"))throw std::runtime_error("Scene version changed; reload before saving waypoints");
    if(points.empty()||points.size()>1000)throw std::runtime_error("Select 1..1000 waypoints first");
    if(!pointsFree(scene.map,points,.8))throw std::runtime_error("Waypoint clearance is less than 0.8 m");
    Json list=Json::array();for(const auto &p:points)list.push_back({{"x",p.x()},{"y",p.y()},{"z",p.z()}});
    Json mission={{"schema",1},{"frame_id","inspection_map"},{"scene_id",scene.metadata.at("scene_id")},
        {"map_id",scene.metadata.at("map_id")},{"map_digest",scene.metadata.at("map_digest")},{"waypoints",list}};
    atomicJson(directory_/"mission.json",mission);
    auto finalized=current;finalized["finalized"]=true;atomicJson(directory_/"scene.json",finalized);
}
Pose geographicGuess(const Json &stored,const Json &current) {
    Pose guess=Pose::Identity();
    if(!stored.value("valid",false)||!current.value("valid",false))throw std::runtime_error("Need valid PX4 reference or RViz initial pose");
    constexpr double rad=3.14159265358979323846/180.,earth=6378137.;
    for(const char *key:{"lat","lon","alt"})if(!std::isfinite(stored.at(key).get<double>())||!std::isfinite(current.at(key).get<double>()))throw std::runtime_error("Invalid reference");
    const double lat=stored.at("lat").get<double>(),lon=stored.at("lon").get<double>();
    guess.translation()=Eigen::Vector3d((current.at("lon").get<double>()-lon)*rad*earth*std::cos(lat*rad),
        (current.at("lat").get<double>()-lat)*rad*earth,current.at("alt").get<double>()-stored.at("alt").get<double>());
    if(guess.translation().norm()>2000)throw std::runtime_error("PX4 reference is over 2 km from this scene");
    return guess;
}
}
