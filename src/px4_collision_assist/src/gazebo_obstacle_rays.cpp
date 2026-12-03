#include <rclcpp/rclcpp.hpp>
#include <gazebo/transport/transport.hh>
#include <px4_collision_assist/gazebo_obstacle_rays.hpp>

class GazeboObstacleRays : public rclcpp::Node {
public:
  GazeboObstacleRays():rclcpp::Node("gazebo_obstacle_rays") {
    topic_=declare_parameter<std::string>("gazebo_scan_topic", "");
    frame_=declare_parameter<std::string>("sensor_frame", "mid360s");
    pub_=create_publisher<sensor_msgs::msg::PointCloud2>(
      declare_parameter<std::string>("output_topic","/manual_collision_assist/ray_cloud"),rclcpp::SensorDataQoS().keep_last(1));
    transport_.reset(new gazebo::transport::Node());transport_->Init();
    timer_=create_wall_timer(std::chrono::seconds(1),[this]{discover();});
    discover();
  }
  ~GazeboObstacleRays() override { subscriber_.reset();transport_->Fini(); }
private:
  void discover() {
    if(subscriber_) return;
    const auto topics=gazebo::transport::getAdvertisedTopics("gazebo.msgs.LaserScanStamped");
    std::vector<std::string> matches;
    for(const auto &name:topics) {
      if(!topic_.empty() ? name==topic_ : (name.find("mid360s")!=std::string::npos && name.size()>=5 && name.substr(name.size()-5)=="/scan"))
        matches.push_back(name);
    }
    if(matches.size()!=1) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
        "Waiting for one mid360s Gazebo LaserScanStamped (found %zu); for multiple UAVs set gazebo_scan_topic explicitly. No free space fabricated.",matches.size());
      return;
    }
    subscriber_=transport_->Subscribe(matches.front(),&GazeboObstacleRays::scan,this,false);
    RCLCPP_INFO(get_logger(),"Preserving hit/no-return rays from %s",matches.front().c_str());
  }
  void scan(const boost::shared_ptr<const gazebo::msgs::LaserScanStamped> &message) {
    try { pub_->publish(px4_collision_assist::manual_obstacle::rayCloud(*message,frame_)); }
    catch(const std::exception &error) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Rejected Gazebo ray scan: %s",error.what());
    }
  }
  std::string topic_,frame_;
  gazebo::transport::NodePtr transport_;
  gazebo::transport::SubscriberPtr subscriber_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef GAZEBO_OBSTACLE_RAYS_TEST
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  if(!gazebo::transport::init("",0,5)) {rclcpp::shutdown();return 1;}
  gazebo::transport::run();
  auto node=std::make_shared<GazeboObstacleRays>();rclcpp::spin(node);node.reset();
  gazebo::transport::fini();rclcpp::shutdown();return 0;
}
#endif
