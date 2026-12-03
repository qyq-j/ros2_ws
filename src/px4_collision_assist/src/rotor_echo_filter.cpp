// MB01A_CP_V10_ROTOR_ECHO_FILTER
// C++ upstream geometric suppression of *self rotor* returns only.
// Raw Livox CustomMsg -> filtered CustomMsg (preserve timing, tag, IMU untouched).
// Gazebo explicit ray cloud -> filtered ray cloud: self hits become INVALID (0), not FREE (2).
#include <rclcpp/rclcpp.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>
#include <Eigen/Geometry>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Vec=Eigen::Vector3d;
using Iso=Eigen::Isometry3d;
struct Rotor{Vec c;double r=0,h=0;};
Iso makeMount(const std::vector<double> &p){
  if(p.size()!=6)throw std::invalid_argument("base_to_sensor must contain XYZ+RPY (6 values)");
  for(double v:p)if(!std::isfinite(v))throw std::invalid_argument("nonfinite sensor extrinsic");
  Iso t=Iso::Identity();t.translation()=Vec(p[0],p[1],p[2]);
  t.linear()=(Eigen::AngleAxisd(p[5],Vec::UnitZ())*Eigen::AngleAxisd(p[4],Vec::UnitY())*
              Eigen::AngleAxisd(p[3],Vec::UnitX())).toRotationMatrix();
  return t;
}
std::vector<Rotor> rotors(const std::vector<double> &v){
  // [cx,cy,cz,radius,z_half_height] in aircraft base_link FLU, 4 rotors.
  if(v.size()!=20)throw std::invalid_argument("rotor_disks_xyzrh must define exactly four 5-number disks from MB-01A SDF");
  std::vector<Rotor> out;
  for(size_t i=0;i<v.size();i+=5){
    for(size_t j=0;j<5;++j)if(!std::isfinite(v[i+j]))throw std::invalid_argument("nonfinite rotor geometry");
    if(v[i+3]<0.05||v[i+3]>0.25||v[i+4]<0.005||v[i+4]>0.10)
      throw std::invalid_argument("rotor radius / thickness outside configured safety bounds");
    out.push_back({Vec(v[i],v[i+1],v[i+2]),v[i+3],v[i+4]});
  }
  return out;
}
bool inRotor(const Vec &p,const std::vector<Rotor> &rotors){
  for(const auto &r:rotors){
    const double dx=p.x()-r.c.x(),dy=p.y()-r.c.y();
    if(dx*dx+dy*dy<=r.r*r.r&&std::abs(p.z()-r.c.z())<=r.h)return true;
  }
  return false;
}
}

class RotorEchoFilter: public rclcpp::Node {
public:
  RotorEchoFilter():Node("rotor_echo_filter"){
    const auto extrinsic=declare_parameter<std::vector<double>>("base_to_sensor",{0.08,0.0,0.08,0.0,0.122173048,0.0});
    const auto disks=declare_parameter<std::vector<double>>("rotor_disks_xyzrh",std::vector<double>{});
    body_from_sensor_=makeMount(extrinsic);rotors_=rotors(disks);
    const auto raw=declare_parameter<std::string>("input_lidar_topic","/livox/lidar");
    const auto filtered=declare_parameter<std::string>("output_lidar_topic","/livox/lidar_rotor_filtered");
    const auto ray=declare_parameter<std::string>("input_ray_topic","/mid360s/obstacle_ray_cloud");
    const auto filtered_ray=declare_parameter<std::string>("output_ray_topic","/mid360s/obstacle_ray_cloud_rotor_filtered");
    if(raw==filtered||ray==filtered_ray)throw std::invalid_argument("rotor filter must not overwrite raw sensor topic");
    auto qos=rclcpp::SensorDataQoS().keep_last(5);
    pub_=create_publisher<livox_ros_driver2::msg::CustomMsg>(filtered,qos);
    sub_=create_subscription<livox_ros_driver2::msg::CustomMsg>(raw,qos,
      [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg){onLidar(*msg);});
    ray_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(filtered_ray,qos);
    ray_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(ray,qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg){onRays(*msg);});
    status_pub_=create_publisher<std_msgs::msg::String>("~/status",rclcpp::QoS(1).reliable().transient_local());
    timer_=create_wall_timer(std::chrono::seconds(1),[this]{status();});
    RCLCPP_WARN(get_logger(),"MB01A V10 rotor filter: 4 SDF-derived disks; raw LiDAR %s -> %s; raw rays %s -> %s; suppress self hits as INVALID, never free",raw.c_str(),filtered.c_str(),ray.c_str(),filtered_ray.c_str());
  }
private:
  bool selfHit(const Vec &sensor_point) const {
    return inRotor(body_from_sensor_*sensor_point,rotors_);
  }
  void onLidar(const livox_ros_driver2::msg::CustomMsg &m){
    auto out=m;out.points.clear();out.points.reserve(m.points.size());
    size_t masked=0;
    for(const auto &p:m.points){
      const Vec v(p.x,p.y,p.z);
      if(v.allFinite()&&selfHit(v)){++masked;continue;}
      out.points.push_back(p);
    }
    out.point_num=static_cast<decltype(out.point_num)>(out.points.size());
    points_in_+=m.points.size();points_out_+=out.points.size();points_masked_+=masked;
    ++lidar_frames_;last_lidar_masked_=masked;
    pub_->publish(std::move(out));
  }
  static int offsetOf(const sensor_msgs::msg::PointCloud2 &m,const char *name,uint8_t datatype){
    for(const auto &f:m.fields)if(f.name==name&&f.datatype==datatype&&f.count==1&&f.offset<m.point_step)return int(f.offset);
    return -1;
  }
  void onRays(const sensor_msgs::msg::PointCloud2 &m){
    auto out=m;
    const int ox=offsetOf(m,"x",sensor_msgs::msg::PointField::FLOAT32);
    const int oy=offsetOf(m,"y",sensor_msgs::msg::PointField::FLOAT32);
    const int oz=offsetOf(m,"z",sensor_msgs::msg::PointField::FLOAT32);
    const int ok=offsetOf(m,"ray_return",sensor_msgs::msg::PointField::UINT8);
    if(m.is_bigendian||ox<0||oy<0||oz<0||ok<0||
       ox+4>int(m.point_step)||oy+4>int(m.point_step)||oz+4>int(m.point_step)||
       uint64_t(m.row_step)*m.height>m.data.size()||
       uint64_t(m.row_step)<uint64_t(m.width)*m.point_step){
      ++invalid_ray_frames_;return; // do not forward malformed rays
    }
    size_t masked=0;
    for(size_t row=0;row<m.height;++row)for(size_t col=0;col<m.width;++col){
      const size_t pos=row*m.row_step+col*m.point_step;
      if(m.data[pos+size_t(ok)]!=1)continue; // leave certified free/no-return untouched
      float x,y,z;
      std::memcpy(&x,m.data.data()+pos+size_t(ox),4);
      std::memcpy(&y,m.data.data()+pos+size_t(oy),4);
      std::memcpy(&z,m.data.data()+pos+size_t(oz),4);
      const Vec point(x,y,z);
      if(point.allFinite()&&selfHit(point)){
        out.data[pos+size_t(ok)]=0; // INVALID; NEVER convert rotor hit to NO-RETURN
        ++masked;
      }
    }
    rays_masked_+=masked;++ray_frames_;last_ray_masked_=masked;
    ray_pub_->publish(std::move(out));
  }
  void status(){
    std::ostringstream s;
    s<<"{\"algorithm\":\"rotor_echo_filter_v10\",\"rotor_disks\":"<<rotors_.size()
     <<",\"lidar_frames\":"<<lidar_frames_.load()<<",\"raw_points\":"<<points_in_.load()
     <<",\"filtered_points\":"<<points_out_.load()<<",\"rotor_masked_points\":"<<points_masked_.load()
     <<",\"last_lidar_rotor_masked\":"<<last_lidar_masked_.load()
     <<",\"ray_frames\":"<<ray_frames_.load()<<",\"ray_rotor_masked\":"<<rays_masked_.load()
     <<",\"last_ray_rotor_masked\":"<<last_ray_masked_.load()
     <<",\"invalid_ray_frames\":"<<invalid_ray_frames_.load()<<"}";
    std_msgs::msg::String msg;msg.data=s.str();status_pub_->publish(msg);
  }
  Iso body_from_sensor_;std::vector<Rotor> rotors_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ray_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ray_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::atomic<uint64_t> points_in_{0},points_out_{0},points_masked_{0},
    lidar_frames_{0},ray_frames_{0},rays_masked_{0},invalid_ray_frames_{0},
    last_lidar_masked_{0},last_ray_masked_{0};
};
int main(int argc,char **argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<RotorEchoFilter>());}
  catch(const std::exception &e){RCLCPP_FATAL(rclcpp::get_logger("rotor_echo_filter"),"%s",e.what());rclcpp::shutdown();return 2;}
  rclcpp::shutdown();return 0;
}
