#pragma once
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace inspection_scene {
// All scene modes currently share fixed ROS topics, services and map-frame names.
// A per-map file lock alone cannot prevent two DIFFERENT scenes from publishing
// incompatible TF/mission readiness into the same ROS domain.
class SessionLock {
public:
    static std::filesystem::path path() {
        const char *configured=std::getenv("ROS_DOMAIN_ID");
        const std::string domain=configured?configured:"0";
        if(domain.empty()||domain.find_first_not_of("0123456789")!=std::string::npos)
            throw std::runtime_error("Invalid ROS_DOMAIN_ID for inspection session");
        return std::filesystem::path("/tmp")/("ego_inspection_scene_"+std::to_string(getuid())+
            "_domain"+std::to_string(std::stoul(domain))+".lock");
    }
    SessionLock(const std::string &mode,const std::filesystem::path &scene) {
        const auto file=path();
        descriptor_=::open(file.c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0600);
        if(descriptor_<0)throw std::runtime_error("Cannot open inspection session lock: "+file.string());
        if(::flock(descriptor_,LOCK_EX|LOCK_NB)!=0) {
            ::close(descriptor_);descriptor_=-1;
            std::ifstream input(file);std::string owner;std::getline(input,owner);
            throw std::runtime_error("Another inspection_scene session is running in this ROS domain. "
                "Close its edit/mapping/inspection launch first. "+owner);
        }
        const std::string owner="pid="+std::to_string(getpid())+" mode="+mode+" scene="+scene.string()+"\n";
        if(::ftruncate(descriptor_,0)!=0||::write(descriptor_,owner.data(),owner.size())!=static_cast<ssize_t>(owner.size())) {
            ::close(descriptor_);descriptor_=-1;throw std::runtime_error("Cannot write inspection session owner");
        }
    }
    ~SessionLock(){if(descriptor_>=0)::close(descriptor_);}
    SessionLock(const SessionLock&)=delete;
    SessionLock& operator=(const SessionLock&)=delete;
private:
    int descriptor_=-1;
};
} // namespace inspection_scene
