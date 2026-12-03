#include <px4_slam_cpp/inspection_scene.hpp>
#include <fstream>
#include <iostream>
int main(int argc,char **argv) {
    try {
        if(argc!=4)throw std::runtime_error("usage: inspection_scene_import SCENE_DIRECTORY MAP.pcd REFERENCE.json");
        inspection_scene::Store store(argv[1]);
        if(std::filesystem::exists(store.directory()/"scene.json"))throw std::runtime_error("Scene already exists; choose a NEW scene name");
        inspection_scene::Json reference;std::ifstream input(argv[3]);input>>reference;
        const auto scene=store.snapshot(argv[2],reference);
        std::cout<<scene.metadata.dump(2)<<std::endl;
    }catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
}
