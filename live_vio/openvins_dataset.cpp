// Offline mono/stereo EuRoC adapter for OpenVINS; no ground-truth initialization.
#include <fstream>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/sensor_data.h"
#include "utils/print.h"
std::vector<std::vector<std::string>> csv(const std::string &p) {
 std::ifstream f(p); if(!f) throw std::runtime_error("Cannot open "+p);
 std::vector<std::vector<std::string>> rows; std::string line;
 while(std::getline(f,line)){ if(line.empty()||line[0]=='#')continue; if(line.back()=='\r')line.pop_back();
 std::stringstream s(line); std::string v; std::vector<std::string> r; while(std::getline(s,v,','))r.push_back(v); rows.push_back(r); }return rows;
}
int main(int argc,char**argv){try{
 if(argc!=4){std::cerr<<"Usage: openvins_dataset config.yaml sequence output.tum\n";return 2;}
 auto parser=std::make_shared<ov_core::YamlParser>(argv[1]);
 ov_core::Printer::setPrintLevel("INFO"); ov_msckf::VioManagerOptions opts;opts.print_and_load(parser);
 opts.use_multi_threading_pubs=false;opts.use_multi_threading_subs=false;opts.num_opencv_threads=1;
 if(!parser->successful())throw std::runtime_error("Invalid configuration");
 auto sys=std::make_shared<ov_msckf::VioManager>(opts);
 std::string root=argv[2]; auto im=csv(root+"/mav0/imu0/data.csv");auto cam=csv(root+"/mav0/cam0/data.csv");
 bool stereo=opts.state_options.num_cameras==2;
 auto right=stereo?csv(root+"/mav0/cam1/data.csv"):std::vector<std::vector<std::string>>{};
 if(stereo && right.size()!=cam.size())throw std::runtime_error("Stereo counts differ");
 long long origin=std::stoll(im.at(0).at(0));
 auto sec=[origin](const std::string& v){return double(std::stoll(v)-origin)*1e-9;};
 std::ofstream out(argv[3]);if(!out)throw std::runtime_error("Cannot create output");out<<std::fixed<<std::setprecision(9);
 size_t k=0,count=0;
 for(size_t n=0;n<cam.size();n++){
 double t=sec(cam[n][0]);while(k<im.size() && sec(im[k][0])<=t+0.01){auto&r=im[k++];ov_core::ImuData d;d.timestamp=sec(r[0]);for(int a=0;a<3;a++){d.wm(a)=std::stod(r[a+1]);d.am(a)=std::stod(r[a+4]);}sys->feed_measurement_imu(d);}
 ov_core::CameraData c;c.timestamp=t;c.sensor_ids={0};auto image=cv::imread(root+"/mav0/cam0/data/"+cam[n][1],cv::IMREAD_GRAYSCALE);
 if(image.empty())throw std::runtime_error("Empty image");c.images={image};c.masks={cv::Mat::zeros(image.size(),CV_8UC1)};if(stereo){if(right[n][0]!=cam[n][0])throw std::runtime_error("Stereo timestamps differ");auto r=cv::imread(root+"/mav0/cam1/data/"+right[n][1],cv::IMREAD_GRAYSCALE);if(r.empty())throw std::runtime_error("Empty right image");c.sensor_ids.push_back(1);c.images.push_back(r);c.masks.push_back(cv::Mat::zeros(r.size(),CV_8UC1));}sys->feed_measurement_camera(c);
 if(sys->initialized()){auto s=sys->get_state();auto p=s->_imu->pos();auto q=s->_imu->quat();
 // JPL global-to-IMU quaternion is equivalent to Hamilton IMU-to-global xyzw.
 out<<s->_timestamp<<" "<<p(0)<<" "<<p(1)<<" "<<p(2)<<" "<<q(0)<<" "<<q(1)<<" "<<q(2)<<" "<<q(3)<<"\n";count++;}
 if(n%100==0)std::cout<<"ADAPTER frame="<<n<<" initialized="<<sys->initialized()<<" estimates="<<count<<std::endl;
 }
 std::cout<<"ESTIMATES_WRITTEN="<<count<<std::endl;return count>100?0:3;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}}
