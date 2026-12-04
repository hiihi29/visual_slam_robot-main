#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/utilite/ULogger.h>
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <algorithm>
using namespace rtabmap;
int main(int argc,char **argv){
 if(argc<3)return 2;
 std::string mode=argv[1],dir=argv[2];
 ULogger::setLevel(ULogger::kWarning);
 cv::setNumThreads(2);
 std::ifstream cam(dir+"/camera.txt"); double fx,fy,cx,cy;cam>>fx>>fy>>cx>>cy;
 cv::Mat t(3,4,CV_32F);for(int i=0;i<12;++i){double v;cam>>v;t.at<float>(i)=v;}
 CameraModel model(fx,fy,cx,cy,Transform(t),0,cv::Size(640,480));
 ParametersMap p;
 // VO is purely visual: gyro is only fused later by robot_localization.
 p["Reg/Force3DoF"]="true";p["Odom/ResetCountdown"]="5";
 p["Vis/CorType"]="1";p["Vis/MaxFeatures"]="2000";
 p["OdomF2M/MaxSize"]="4000";
 p["Odom/FilteringStrategy"]="0";
 p["Optimizer/Slam2D"]="true";p["RGBD/ForceOdom3DoF"]="true";
 p["Grid/RangeMax"]="4";p["Grid/CellSize"]="0.05";
 p["Mem/DepthCompressionFormat"]=".png";
 std::unique_ptr<Odometry> odom;
 Rtabmap mapper;
 std::ifstream poses;
 std::ofstream output;
 if(mode=="vo"){
   odom.reset(Odometry::create(p));output.open(dir+"/vo.csv");
   output<<"stamp,id,valid,x,y,yaw,vx,vy,wz,var_vx,var_vy,var_wz,inliers,features,dt\n"<<std::setprecision(16);
 }else{
   if(argc<5)return 2;
   p["Vis/CorType"]="0";
   poses.open(argv[3]);std::string header;std::getline(poses,header);
   mapper.init(p,argv[4]);
 }
 std::ifstream f(dir+"/frames.bin",std::ios::binary);
 cv::Mat depth(480,640,CV_16UC1),rgb(480,640,CV_8UC3),bgr;
 double stamp;int id=0;
 while(f.read(reinterpret_cast<char*>(&stamp),8)){
  ++id;f.read(reinterpret_cast<char*>(depth.data),640*480*2);f.read(reinterpret_cast<char*>(rgb.data),640*480*3);
  if(!f)return 3;
  cv::cvtColor(rgb,bgr,cv::COLOR_RGB2BGR);
  SensorData data(bgr,depth,model,id,stamp);
  if(odom){
   OdometryInfo info;Transform pose=odom->process(data,&info);
   float x=0,y=0,z=0,r=0,pi=0,yaw=0,vx=0,vy=0,wz=0;
   if(!pose.isNull())pose.getTranslationAndEulerAngles(x,y,z,r,pi,yaw);
   if(!info.transform.isNull()&&info.interval>0){float dz,dr,dp;info.transform.getTranslationAndEulerAngles(vx,vy,dz,dr,dp,wz);vx/=info.interval;vy/=info.interval;wz/=info.interval;}
   double dt=std::max(info.interval,.001);
   auto var=[&](int i){return info.reg.covariance.empty()?1.:std::max(1e-6,info.reg.covariance.at<double>(i,i)/(dt*dt));};
   output<<stamp<<","<<id<<","<<(!pose.isNull())<<","<<x<<","<<y<<","<<yaw<<","<<vx<<","<<vy<<","<<wz<<","<<var(0)<<","<<var(1)<<","<<var(5)<<","<<info.reg.inliers<<","<<info.features<<","<<info.interval<<"\n";
  }else{
   std::string line; if(!std::getline(poses,line))return 4;
   std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);
   double ts,x,y,yaw,vx,vy,wz,cx,cy,cw;int rid,valid;
   row>>ts>>rid>>valid>>x>>y>>yaw>>vx>>vy>>wz>>cx>>cy>>cw;
   if(rid!=id||std::abs(ts-stamp)>.0001)return 5;
   if(valid && id%3==1){
    // Identical relative-pose noise for controlled VO/EKF graph comparison.
    cv::Mat cov=cv::Mat::eye(6,6,CV_64F)*.001;cov.at<double>(5,5)=.0001;
    mapper.process(data,Transform(x,y,0.,0.,0.,yaw),cov);
   }
  }
  if(id%100==0)std::cout<<mode<<" "<<id<<std::endl;
 }
 if(!odom)mapper.close();
 std::cout<<"completed "<<mode<<" "<<id<<std::endl;
}
