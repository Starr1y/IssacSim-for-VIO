#include <deque>
#include <map>
#include <memory>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <boost/filesystem.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/bool.hpp>
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/sensor_data.h"
class Live:public rclcpp::Node {
 std::shared_ptr<ov_msckf::VioManager> vio;
 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu;
 rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image,image_right;
 rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub;
 rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_initialized;
 rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_msckf,pub_slam;
 rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_tracks;
 std::ofstream feature_out;std::string track_dir;
 sensor_msgs::msg::PointCloud2 cloud(const std::vector<Eigen::Vector3d>& points,const std_msgs::msg::Header& header){
  sensor_msgs::msg::PointCloud2 msg;msg.header=header;msg.header.frame_id="vio_local";
  sensor_msgs::PointCloud2Modifier mod(msg);mod.setPointCloud2FieldsByString(1,"xyz");
  size_t valid=0;for(const auto&p:points)if(p.allFinite())valid++;mod.resize(valid);
  sensor_msgs::PointCloud2Iterator<float> x(msg,"x"),y(msg,"y"),z(msg,"z");
  for(const auto&p:points)if(p.allFinite()){*x=p.x();*y=p.y();*z=p.z();++x;++y;++z;}
  msg.is_dense=true;return msg;
 }
 void visualize(const std_msgs::msg::Header& header){
  // Read-only estimator getters, capped at 5 Hz. Never feed visualized points back.
  if(images%4!=0)return;
  auto msckf=vio->initialized()?vio->get_good_features_MSCKF():std::vector<Eigen::Vector3d>{};
  auto slam=vio->initialized()?vio->get_features_SLAM():std::vector<Eigen::Vector3d>{};
  pub_msckf->publish(cloud(msckf,header));pub_slam->publish(cloud(slam,header));
  auto tracks=vio->get_historical_viz_image();
  if(!tracks.empty()){
   if(tracks.type()!=CV_8UC3)throw std::runtime_error("Unexpected OpenVINS tracking-image type");
   sensor_msgs::msg::Image msg;msg.header=header;msg.header.frame_id="camera_optical";
   msg.width=tracks.cols;msg.height=tracks.rows;msg.encoding="bgr8";msg.step=tracks.cols*3;
   if(!tracks.isContinuous())tracks=tracks.clone();msg.data.assign(tracks.data,tracks.data+tracks.total()*tracks.elemSize());pub_tracks->publish(msg);
   if(!track_dir.empty()&&!cv::imwrite(track_dir+"/"+std::to_string(ns(header.stamp))+".png",tracks))throw std::runtime_error("Cannot save tracking image");
  }
  if(feature_out){
   feature_out<<"{\"timestamp_ns\":"<<ns(header.stamp)<<",\"frame_id\":\"vio_local\",\"initialized\":"<<(vio->initialized()?"true":"false")<<",\"msckf\":[";
   auto write_points=[this](const std::vector<Eigen::Vector3d>& points){bool first=true;for(const auto&p:points)if(p.allFinite()){if(!first)feature_out<<",";first=false;feature_out<<"["<<p.x()<<","<<p.y()<<","<<p.z()<<"]";}};
   write_points(msckf);feature_out<<"],\"slam\":[";write_points(slam);feature_out<<"]}\n";feature_out.flush();
  }
  if(images%100==0)RCLCPP_INFO(get_logger(),"FEATURES msckf=%zu slam=%zu tracks=%dx%d",msckf.size(),slam.size(),tracks.cols,tracks.rows);
 }

 using Msg=sensor_msgs::msg::Image::ConstSharedPtr;
 struct Pair {Msg left,right;};
 std::deque<Pair> queue;std::map<int64_t,Msg> lefts,rights;
 nav_msgs::msg::Path path;
 int64_t origin=-1,last_ns=-1;size_t images=0,imus=0;std::ofstream out;
 int64_t ns(const builtin_interfaces::msg::Time&t){return int64_t(t.sec)*1000000000+t.nanosec;}
 void process(){
  while(!queue.empty() && ns(queue.front().left->header.stamp)+5000000<=last_ns){
   auto pair=queue.front();queue.pop_front();auto m=pair.left;auto right=pair.right;
   if(m->encoding!="mono8" || m->step<m->width || m->data.size()<size_t(m->step)*m->height){RCLCPP_ERROR(get_logger(),"Invalid mono8 image");continue;}
   ov_core::CameraData c;c.timestamp=double(ns(m->header.stamp)-origin)*1e-9;c.sensor_ids={0,1};
   c.images={cv::Mat(m->height,m->width,CV_8UC1,const_cast<uint8_t*>(m->data.data()),m->step).clone()};c.masks={cv::Mat::zeros(m->height,m->width,CV_8UC1)};
   if(right->encoding!="mono8" || right->width!=m->width || right->height!=m->height || right->data.size()<size_t(right->step)*right->height)throw std::runtime_error("Invalid right image");
   c.images.push_back(cv::Mat(right->height,right->width,CV_8UC1,const_cast<uint8_t*>(right->data.data()),right->step).clone());c.masks.push_back(cv::Mat::zeros(right->height,right->width,CV_8UC1));
   vio->feed_measurement_camera(c);images++;
   // Static initialization can succeed while ZUPT keeps initialized() false
   // until a full visual update. Flight readiness must not depend on motion.
   std_msgs::msg::Bool ready;ready.data=vio->initialized_time()>=0.;
   pub_initialized->publish(ready);
   if(vio->initialized()){
    auto s=vio->get_state();auto p=s->_imu->pos();auto q=s->_imu->quat();geometry_msgs::msg::PoseStamped v;
    v.header=m->header;v.header.frame_id="vio_local";v.pose.position.x=p(0);v.pose.position.y=p(1);v.pose.position.z=p(2);
    v.pose.orientation.x=q(0);v.pose.orientation.y=q(1);v.pose.orientation.z=q(2);v.pose.orientation.w=q(3);
    path.header=v.header;path.poses.push_back(v);pub->publish(path);
    if(out){out<<std::fixed<<std::setprecision(9)<<s->_timestamp<<" "<<p(0)<<" "<<p(1)<<" "<<p(2)<<" "<<q(0)<<" "<<q(1)<<" "<<q(2)<<" "<<q(3)<<"\n";out.flush();}
   }
   visualize(m->header);
   if(images%100==0)RCLCPP_INFO(get_logger(),"LIVE images=%zu imu=%zu estimates=%zu initialized=%d",images,imus,path.poses.size(),vio->initialized());
  }
 }
 void add_image(Msg m,bool right){
  if(origin<0)return;auto t=ns(m->header.stamp);auto &buffer=right?rights:lefts;buffer[t]=m;
  auto l=lefts.find(t),r=rights.find(t);
  if(l!=lefts.end() && r!=rights.end()){queue.push_back({l->second,r->second});lefts.erase(l);rights.erase(r);process();}
  if(lefts.size()>100 || rights.size()>100 || queue.size()>100)throw std::runtime_error("Stereo pairing backlog; stop and restart session");
 }
 public:
 Live(const std::string&config,const std::string&file):Node("openvins_live"){
  auto parser=std::make_shared<ov_core::YamlParser>(config);ov_msckf::VioManagerOptions opts;opts.print_and_load(parser);
  opts.use_multi_threading_pubs=false;opts.use_multi_threading_subs=false;opts.num_opencv_threads=1;
  if(!parser->successful())throw std::runtime_error("Invalid OpenVINS configuration");vio=std::make_shared<ov_msckf::VioManager>(opts);
  if(!file.empty()){out.open(file);if(!out)throw std::runtime_error("Cannot open output trajectory");}
  pub=create_publisher<nav_msgs::msg::Path>("/live/estimate_raw",rclcpp::QoS(1).transient_local());
  pub_initialized=create_publisher<std_msgs::msg::Bool>("/live/estimator_initialized",rclcpp::QoS(1).transient_local());
  pub_msckf=create_publisher<sensor_msgs::msg::PointCloud2>("/live/points_msckf",rclcpp::QoS(1).transient_local());
  pub_slam=create_publisher<sensor_msgs::msg::PointCloud2>("/live/points_slam",rclcpp::QoS(1).transient_local());
  pub_tracks=create_publisher<sensor_msgs::msg::Image>("/live/trackhist",rclcpp::QoS(1).transient_local());
  if(!file.empty()){
   auto folder=boost::filesystem::path(file).parent_path();track_dir=(folder/"feature_tracks").string();boost::filesystem::create_directories(track_dir);
   feature_out.open((folder/"features.jsonl").string());if(!feature_out)throw std::runtime_error("Cannot open feature log");feature_out<<std::setprecision(9);
  }

  imu=create_subscription<sensor_msgs::msg::Imu>("/imu0",rclcpp::QoS(2000),[this](sensor_msgs::msg::Imu::ConstSharedPtr m){
   int64_t t=ns(m->header.stamp);if(origin<0)origin=t;
   if(t<=last_ns){RCLCPP_ERROR(get_logger(),"Non-monotonic IMU; stop/restart estimator for a new session");return;}
   ov_core::ImuData d;d.timestamp=double(t-origin)*1e-9;d.wm<<m->angular_velocity.x,m->angular_velocity.y,m->angular_velocity.z;d.am<<m->linear_acceleration.x,m->linear_acceleration.y,m->linear_acceleration.z;
   vio->feed_measurement_imu(d);last_ns=t;imus++;process();});
  image=create_subscription<sensor_msgs::msg::Image>("/camera/image_raw",rclcpp::QoS(20),[this](Msg m){add_image(m,false);});
  image_right=create_subscription<sensor_msgs::msg::Image>("/camera/right/image_raw",rclcpp::QoS(20),[this](Msg m){add_image(m,true);});
  RCLCPP_INFO(get_logger(),"LIVE_READY: subscribes only to images and IMU; GT not used by estimator");
 }
};
int main(int argc,char**argv){if(argc<2)return 2;rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Live>(argv[1],argc>2?argv[2]:""));}catch(const std::exception&e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();}
