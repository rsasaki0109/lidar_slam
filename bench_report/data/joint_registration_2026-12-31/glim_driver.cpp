// GLIM (v1.2.2, unmodified) on a dump of raw scans and IMU, in one thread of control.
#include <glim/util/config.hpp>
#include <glim/util/raw_points.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/odometry/odometry_estimation_base.hpp>
#include <glim/mapping/sub_mapping_base.hpp>
#include <glim/mapping/global_mapping_base.hpp>
#include <glim/mapping/callbacks.hpp>
#include <fstream>
#include <deque>
#include <iostream>
using namespace glim;
int main(int argc,char**argv){
  GlobalConfig::instance(argv[1]); std::ifstream in(argv[2],std::ios::binary); std::string out=argv[3];
  auto so=[](const char*n,const char*mod){Config c(GlobalConfig::get_config_path(n));return c.param<std::string>(mod,"so_name","");};
  auto odom=OdometryEstimationBase::load_module(so("config_odometry","odometry_estimation"));
  auto sub=SubMappingBase::load_module(so("config_sub_mapping","sub_mapping"));
  auto glob=GlobalMappingBase::load_module(so("config_global_mapping","global_mapping"));
  if(!odom||!sub||!glob){std::cerr<<"module\n";return 1;}
  CloudPreprocessor pre; std::deque<PreprocessedFrame::Ptr> q; double last=0; std::vector<std::pair<double,Eigen::Isometry3d>> all; std::vector<SubMap::Ptr> subs;
  auto feed=[&](const std::vector<EstimationFrame::ConstPtr>&m){for(auto&f:m){all.emplace_back(f->stamp,f->T_world_imu);sub->insert_frame(f);} for(auto&s:sub->get_submaps()){subs.push_back(s);glob->insert_submap(s);} };
  auto run=[&](bool end){while(!q.empty()&&(end||q.front()->scan_end_time<=last)){std::vector<EstimationFrame::ConstPtr> m;odom->insert_frame(q.front(),m);q.pop_front();feed(m);} };
  char type;
  while(in.read(&type,1)){
    if(type=='I'){double v[7];in.read((char*)v,sizeof v);Eigen::Vector3d a(v[1],v[2],v[3]),w(v[4],v[5],v[6]);odom->insert_imu(v[0],a,w);sub->insert_imu(v[0],a,w);glob->insert_imu(v[0],a,w);last=v[0];run(false);}
    else{auto r=std::make_shared<RawPoints>();uint32_t n;in.read((char*)&r->stamp,8);in.read((char*)&n,4);std::vector<float> b(5*n);in.read((char*)b.data(),20*n);
      for(uint32_t i=0;i<n;i++){r->points.emplace_back(b[5*i],b[5*i+1],b[5*i+2],1.0);r->times.push_back(b[5*i+3]);r->intensities.push_back(b[5*i+4]);}
      auto p=pre.preprocess(r); if(p&&p->size()>100) q.push_back(p);}
  }
  run(true); feed(odom->get_remaining_frames()); for(auto&s:sub->submit_end_of_sequence()){subs.push_back(s);glob->insert_submap(s);} 
  glob->optimize(); glob->find_overlapping_submaps(0.2); for(int i=0;i<5;i++) glob->optimize();
  std::ofstream o(out+"/glim_odom.tum"),g(out+"/glim_global.tum"); o.precision(12);g.precision(12);
  auto w=[](std::ofstream&s,double t,const Eigen::Isometry3d&T){Eigen::Quaterniond q(T.linear());s<<t<<' '<<T.translation().transpose()<<' '<<q.x()<<' '<<q.y()<<' '<<q.z()<<' '<<q.w()<<'\n';};
  for(auto&f:all) w(o,f.first,f.second);
  for(auto&s:subs){ Eigen::Isometry3d T_origin_left=s->T_origin_endpoint_L; auto T0=s->odom_frames.front()->T_world_imu; for(auto&f:s->odom_frames) w(g,f->stamp,s->T_world_origin*T_origin_left*T0.inverse()*f->T_world_imu);}
  std::cout<<"frames "<<all.size()<<" submaps "<<subs.size()<<std::endl;
  return 0; }
