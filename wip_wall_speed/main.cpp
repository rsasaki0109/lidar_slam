#include <cstdio>
#include <cstdint>
#include <fstream>
#include <vector>
#include <string>
#include <iostream>
#include <algorithm>
extern "C" { int slam_create(const char*); void slam_add_imu(int32_t,uint32_t,const double*); }
#include "sig.inc"
int main(int c,char**v){ // dir out params from to stride(4|5)
  std::string d=v[1];double a=atof(v[4]),b=atof(v[5]);int st=atoi(v[6]);
  if(!slam_create(v[3]))return 1;
  FILE*fi=fopen((d+"/imu.bin").c_str(),"rb");FILE*fl=fopen((d+"/lidar.bin").c_str(),"rb");
  struct I{int64_t t;double x[6];};I q;bool have=fread(&q,56,1,fi)==1;int64_t h[2],first=-1;std::vector<int16_t>buf;std::vector<float>out;
  const char*F=R"([{"name":"x","offset":0,"datatype":7,"count":1},{"name":"y","offset":4,"datatype":7,"count":1},{"name":"z","offset":8,"datatype":7,"count":1},{"name":"intensity","offset":12,"datatype":7,"count":1},{"name":"time","offset":16,"datatype":7,"count":1}])";
  bool started=false;std::ofstream o(v[2]);o.precision(6);o<<std::fixed;int done=0;
  while(fread(h,16,1,fl)==1){if(first<0)first=h[0];double t=(h[0]-first)*1e-9;size_t n=h[1];
    if(t<a){fseek(fl,2*st*n,SEEK_CUR);continue;}if(t>b)break;
    buf.resize(st*n);if(fread(buf.data(),2*st,n,fl)!=n)break;out.resize(5*n);
    for(size_t i=0;i<n;i++){for(int j=0;j<3;j++)out[5*i+j]=buf[st*i+j]*.0025f;out[5*i+3]=st==5?buf[st*i+4]/16.f:0;out[5*i+4]=buf[st*i+3]*4e-6f;}
    while(have&&q.t<=h[0]+110000000){if(started||q.t>=h[0]-300000000)slam_add_imu(q.t/1000000000,q.t%1000000000,q.x);have=fread(&q,56,1,fi)==1;}
    started=true;
    slam_add_cloud(h[0]/1000000000,h[0]%1000000000,(int)n,1,20,(const uint8_t*)out.data(),(int)(20*n),F);
    for(int i=0;i<slam_output_count();i++){const double*p=slam_output_pose(i);o<<p[0];for(int j=1;j<8;j++)o<<' '<<p[j];o<<'\n';done++;}
    slam_clear_outputs();}
  std::cerr<<"poses "<<done<<"\n";}
