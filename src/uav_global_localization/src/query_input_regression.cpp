#define BTC_LOCALIZER_REGRESSION
#include "btc_localizer.cpp"
#include <unistd.h>

void require(bool value,const char *message){if(!value)throw std::runtime_error(message);}
struct GlobalRegression {
  static void sequence(const std::string &config,const std::string &request_file){
    Json request;std::ifstream(request_file)>>request;
    const auto output=std::filesystem::path(request.at("output_directory").get<std::string>());
    std::filesystem::create_directories(output);
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"map_dir",request.at("map_dir").get<std::string>()},{"btc_config",config},
      {"confirmation_tracking",request.value("confirmation_tracking",true)}});
    auto node=std::make_shared<Global>(options);node->worker_timer->cancel();
    Json context=request.value("context",Json{{"schema",1},{"session","isolated_query_replay"},{"epoch",0},{"eligible",true},
      {"map_id",node->manifest.at("map_id")},{"map_digest",node->manifest.at("map_digest")},
      {"map_frame","inspection_map"},{"local_frame","ego_map"}});
    require(context.at("eligible").get<bool>(),"sequence replay requires an eligible isolated scene context");
    node->acceptContext(context);
    std::vector<Json> candidates;
    auto subscriber=node->create_subscription<std_msgs::msg::String>("/inspection_scene/global_candidate",10,
      [&](std_msgs::msg::String::ConstSharedPtr msg){candidates.push_back(Json::parse(msg->data));});
    Json windows=Json::array();size_t index=0;
    for(const auto &item:request.at("queries")){
      const auto local=btc_adapter::rigid(item.at("local_pose"));
      const auto prior=node->confirmationPrior(local);
      node->diagnostic_dir=(output/("window_"+std::to_string(index++))).string();
      Global::Outcome outcome;outcome.context=context;outcome.generation=node->input_generation;
      outcome.local=local;outcome.stamp=node->now().nanoseconds();
      outcome.ok=node->match(node->read(item.at("file")),outcome.global,prior,Eigen::Matrix3d(local.block<3,3>(0,0)));
      // The live node receives context on its executor while matching in an
      // async worker. This synchronous offline driver refreshes the same epoch.
      node->acceptContext(context);
      const bool matched=outcome.ok;
      std::promise<Global::Outcome> result;node->job=result.get_future();result.set_value(outcome);node->finish();
      windows.push_back({{"file",item.at("file")},{"tracking_prior",prior.has_value()},{"matched",matched},
        {"confirmations",node->good},{"overlap",node->last_overlap},{"mse",node->last_mse}});
      rclcpp::spin_some(node);
      std::cout<<"SEQUENCE_WINDOW "<<windows.back().dump()<<std::endl;
    }
    const auto delivery_deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(candidates.empty()&&std::chrono::steady_clock::now()<delivery_deadline){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(10));}
    Json result={{"windows",windows},{"candidate",candidates.empty()?Json():candidates.back()},
      {"scope","Three disjoint captured query aggregates; production matching/confirmation and output, synchronous isolated replay."}};
    std::ofstream(output/"result.json")<<result.dump(2)<<'\n';
    require(!candidates.empty()&&candidates.back().at("confirmations").get<int>()>=3,
      "captured independent queries did not confirm a global candidate");
    std::cout<<"PASS actual captured query sequence reaches three confirmations and unchanged candidate output\n";
  }
  static void run(const std::string &config){
    const auto root=std::filesystem::temp_directory_path()/("btc_input_"+std::to_string(getpid()));
    std::filesystem::create_directories(root/"patches");
    auto points=std::make_shared<Cloud>();
    for(float x=-4;x<=4;x+=.25f)for(float y=-4;y<=4;y+=.25f)points->emplace_back(pcl::PointXYZI{x,y,0,0});
    pcl::io::savePCDFileBinary((root/"patches/0.pcd").string(),*points);
    std::ofstream(root/"poses.txt")<<"0.pcd 0 0 0 1 0 0 0\n";
    std::ofstream(root/"manifest.json")<<Json{{"schema",1},{"frame_id","inspection_map"},{"map_id","1"},{"map_digest","fixture"}};
    rclcpp::NodeOptions options;options.parameter_overrides({{"map_dir",root.string()},{"btc_config",config},
      {"query_frames",30},{"submap_half_frames",0},{"tf_queue_size",2},{"tf_wait_timeout_s",.2}});
    auto node=std::make_shared<Global>(options);node->worker_timer->cancel();
    const auto context=[&](int epoch,bool allowed=true){return Json{{"schema",1},{"session","regression"},{"epoch",epoch},
      {"map_id","1"},{"map_digest","fixture"},{"map_frame","inspection_map"},{"local_frame","ego_map"},{"eligible",allowed}};};
    node->acceptContext(context(1));
    const auto base=node->now()-rclcpp::Duration::from_seconds(.1);
    auto scan=std::make_shared<Scan>();pcl::toROSMsg(*points,*scan);scan->header.frame_id="sensor";
    scan->header.stamp=base+rclcpp::Duration::from_seconds(.02);
    geometry_msgs::msg::TransformStamped transform;transform.header.frame_id="ego_map";transform.child_frame_id="sensor";
    transform.header.stamp=base;transform.transform.rotation.w=1;
    node->tf.setTransform(transform,"regression",false);
    node->callback(scan);
    require(node->pending.size()==1&&node->window.empty(),"scan must wait for its future TF bracket");
    transform.header.stamp=base+rclcpp::Duration::from_seconds(.04);transform.transform.translation.x=4;
    node->tf.setTransform(transform,"regression",false);node->processPending();
    require(node->pending.empty()&&node->window.size()==1,"late acquisition TF must release the queued scan");
    require(std::abs(node->window.front().pose(0,3)-2.)<1e-6,"use interpolated acquisition pose, not the latest TF");
    node->callback(scan);require(node->window.size()==1,"duplicate source time cannot create an independent frame");
    auto missing=std::make_shared<Scan>(*scan);missing->header.frame_id="missing";missing->header.stamp=node->now();
    node->callback(missing);require(node->pending.size()==1,"unknown TF enters bounded queue");
    node->pending.front().receipt-=std::chrono::seconds(1);node->good=2;node->processPending();
    require(node->pending.empty()&&node->window.empty()&&node->good==0,"expired TF cannot retain confirmations");
    node->resetInput();node->tf_wait_timeout=0;node->callback(scan);
    require(node->window.size()==1,"zero waiting still permits already-available acquisition TF");
    missing->header.stamp=node->now();node->callback(missing);require(node->pending.empty(),"zero waiting drops unavailable TF immediately");
    node->tf_wait_timeout=.2;node->resetInput();
    for(int i=0;i<3;++i){missing->header.stamp=node->now()+rclcpp::Duration(0,i+1);node->callback(missing);}
    require(node->pending.size()<=2,"pending queue must remain bounded");
    node->acceptContext(context(1,false));require(node->pending.empty()&&node->window.empty()&&!node->eligible(),"ineligible context clears all queued work");
    node->acceptContext(context(2));
    const auto generation=node->input_generation;
    std::promise<Global::Outcome> promise;node->job=promise.get_future();Global::Outcome result;
    result.ok=true;result.context=context(2);result.stamp=node->now().nanoseconds();result.generation=generation;promise.set_value(result);
    node->acceptContext(context(3));node->good=2;node->finish();
    require(!node->job.valid()&&node->good==0,"old asynchronous result cannot cross a context epoch");
    node->last_stamp=node->now().nanoseconds();const auto before=node->input_generation;
    scan->header.stamp=node->now()-rclcpp::Duration::from_seconds(1.);node->callback(scan);
    require(node->input_generation>before&&node->last_stamp==-1,"clock regression invalidates old query generations");
    const auto hash=btc_adapter::sha256(root/"poses.txt");std::ofstream(root/"poses.txt",std::ios::app)<<"changed\n";
    require(hash!=btc_adapter::sha256(root/"poses.txt"),"reference checksums must detect changes");
    bool rejected=false;try{btc_adapter::inside(root,"../outside");}catch(const std::exception &){rejected=true;}
    require(rejected,"reference paths cannot escape the bank");
    node->manifest["reference_map_file"]="fixture.pcd";node->good=1;node->last_overlap=.79;node->last_mse=.01;
    require(!node->confirmationPrior(Mat::Identity()),"weak overlap cannot seed confirmation tracking");
    node->last_overlap=.9;node->last_mse=.07;
    require(!node->confirmationPrior(Mat::Identity()),"weak fitness cannot seed confirmation tracking");
    node->last_mse=.03;require(node->confirmationPrior(Mat::Identity()).has_value(),"strong confirmed query may seed only the next independent window");
    Mat rejected_pose;
    require(!node->match(points,rejected_pose,node->confirmationPrior(Mat::Identity())),
      "a strong previous candidate cannot confirm a descriptor-free plane");
    node->confirmation_tracking=false;require(!node->confirmationPrior(Mat::Identity()),"legacy comparison switch disables confirmation tracking");
    node->confirmation_tracking=true;node->resetInput();
    require(!node->confirmationPrior(Mat::Identity()),"reset epochs must retire confirmation tracking seeds");
    node.reset();std::filesystem::remove_all(root);
    std::cout<<"PASS delayed/interpolated TF, duplicates, timeout, zero-wait, capacity, eligibility, epoch/clock reset, checksum and reference path checks\n";
  }
};
int main(int argc,char **argv){
  if(argc<2)return 2;
  const std::string config=argv[1];rclcpp::init(argc,argv);
  try{if(argc==4&&std::string(argv[2])=="--sequence")GlobalRegression::sequence(config,argv[3]);
      else GlobalRegression::run(config);rclcpp::shutdown();return 0;}
  catch(const std::exception &e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}
}
