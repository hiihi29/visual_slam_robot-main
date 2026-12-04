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
#include <vector>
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
 p["Reg/Force3DoF"]="true";p["Odom/ResetCountdown"]="0";
 p["Vis/CorType"]="1";p["Vis/MaxFeatures"]="2000";
 p["OdomF2M/MaxSize"]="4000";
 p["Odom/FilteringStrategy"]="0";
 p["Optimizer/Slam2D"]="true";p["RGBD/ForceOdom3DoF"]="true";
 p["Grid/RangeMax"]="4";p["Grid/CellSize"]="0.05";
 p["Grid/Sensor"]="1";p["Grid/3D"]="true";
 p["Grid/NormalsSegmentation"]="true";p["Grid/RayTracing"]="true";
 p["Grid/MaxGroundHeight"]="0";p["Grid/MaxObstacleHeight"]="1.8";
 p["Mem/DepthCompressionFormat"]=".png";
 std::unique_ptr<Odometry> odom;
 Rtabmap mapper;
 std::ifstream poses;
 std::ofstream output;
 bool guided=mode=="vo_gyro";
 std::vector<double> gt,ga;double previousStamp=0,lastVx=0,lastVy=0;
 Transform lastPose=Transform::getIdentity();int lostCount=0;
 if(guided){
   std::ifstream g(dir+"/gyro_integral.csv");std::string line;std::getline(g,line);
   while(std::getline(g,line)){std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);double ts,a;row>>ts>>a;gt.push_back(ts);ga.push_back(a);}
   if(gt.empty())return 6;
 }
 auto gyroAngle=[&](double ts){auto it=std::lower_bound(gt.begin(),gt.end(),ts);size_t k=it-gt.begin();if(k==0)return ga.front();if(k>=gt.size())return ga.back();double u=(ts-gt[k-1])/(gt[k]-gt[k-1]);return ga[k-1]+u*(ga[k]-ga[k-1]);};
 if(mode=="vo"||guided){
   odom.reset(Odometry::create(p));output.open(dir+(guided?"/vo_gyro.csv":"/vo.csv"));
   output<<"stamp,id,valid,x,y,yaw,vx,vy,wz,var_vx,var_vy,var_wz,inliers,features,dt,reset\n"<<std::setprecision(16);
 }else{
   if(argc<5)return 2;
   p["RGBD/CreateOccupancyGrid"]="true";
   p["Vis/CorType"]="0";
   p["Mem/STMSize"]="30";
   if(argc>5 && (std::string(argv[5])=="tuned"||std::string(argv[5])=="depth_refined")){
     p["Rtabmap/LoopThr"]="0.15";
     p["Vis/MinInliers"]="35";p["Vis/Iterations"]="500";
     p["Vis/MaxDepth"]="4";p["Vis/MinInliersDistribution"]="0.015";
     p["RGBD/OptimizeMaxError"]="2.5";p["Optimizer/Iterations"]="50";
     p["RGBD/ProximityBySpace"]="true";p["RGBD/ProximityByTime"]="false";
     p["RGBD/ProximityPathMaxNeighbors"]="3";
     if(std::string(argv[5])=="depth_refined"){
       p["RGBD/ProximityByTime"]="true";p["RGBD/ProximityPathMaxNeighbors"]="5";
       p["Reg/Strategy"]="2";p["RGBD/NeighborLinkRefining"]="true";
       p["Icp/Strategy"]="0";p["Icp/PointToPlane"]="true";
       p["Icp/VoxelSize"]="0.04";p["Icp/MaxCorrespondenceDistance"]="0.12";
       p["Icp/CorrespondenceRatio"]="0.2";p["Icp/Iterations"]="30";
       p["Icp/MaxTranslation"]="0.25";p["Icp/MaxRotation"]="0.2";
     }
   }
   poses.open(argv[3]);std::string header;std::getline(poses,header);
   mapper.init(p,argv[4]);
 }
 std::ifstream f(dir+"/frames.bin",std::ios::binary);
 cv::Mat depth(480,640,CV_16UC1),rgb(480,640,CV_8UC3),bgr;
 double stamp;int id=0;double lastMapStamp=0;bool resetSinceMap=false;
 while(f.read(reinterpret_cast<char*>(&stamp),8)){
  ++id;f.read(reinterpret_cast<char*>(depth.data),640*480*2);f.read(reinterpret_cast<char*>(rgb.data),640*480*3);
  if(!f)return 3;
  cv::cvtColor(rgb,bgr,cv::COLOR_RGB2BGR);
  SensorData data(bgr,depth,model,id,stamp);
  if(odom){
   OdometryInfo info;Transform pose;
   double step=stamp-previousStamp;
   bool reset=lostCount>=5;
   if(reset){
     Transform initial=lastPose;
     if(guided && previousStamp>0)initial=lastPose*Transform(0.,0.,0.,0.,0.,gyroAngle(stamp)-gyroAngle(previousStamp));
     odom->reset(initial);lastVx=lastVy=0;lostCount=0;
   }
   if(guided && !reset && previousStamp>0 && step>0 && step<.5){
     Transform guess(lastVx*step,lastVy*step,0.,0.,0.,gyroAngle(stamp)-gyroAngle(previousStamp));
     pose=odom->process(data,guess,&info);
   }else pose=odom->process(data,&info);
   float x=0,y=0,z=0,r=0,pi=0,yaw=0,vx=0,vy=0,wz=0;
   if(!pose.isNull())pose.getTranslationAndEulerAngles(x,y,z,r,pi,yaw);
   if(!info.transform.isNull()&&info.interval>0){float dz,dr,dp;info.transform.getTranslationAndEulerAngles(vx,vy,dz,dr,dp,wz);vx/=info.interval;vy/=info.interval;wz/=info.interval;}
   double dt=std::max(info.interval,.001);
   auto var=[&](int i){return info.reg.covariance.empty()||info.interval<=0?1000.:std::max(1e-6,info.reg.covariance.at<double>(i,i)/(dt*dt));};
   if(!pose.isNull()){lastVx=vx;lastVy=vy;previousStamp=stamp;lastPose=pose;lostCount=0;}else ++lostCount;
   output<<stamp<<","<<id<<","<<(!pose.isNull())<<","<<x<<","<<y<<","<<yaw<<","<<vx<<","<<vy<<","<<wz<<","<<var(0)<<","<<var(1)<<","<<var(5)<<","<<info.reg.inliers<<","<<info.features<<","<<info.interval<<","<<reset<<"\n";
  }else{
   std::string line; if(!std::getline(poses,line))return 4;
   std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);
   double ts,x,y,yaw,vx,vy,wz,cx,cy,cw;int rid,valid;
   row>>ts>>rid>>valid>>x>>y>>yaw>>vx>>vy>>wz>>cx>>cy>>cw;
   double inliers,features,interval;int reset=0;row>>inliers>>features>>interval>>reset;
   resetSinceMap=resetSinceMap||reset;
   if(rid!=id||std::abs(ts-stamp)>.0001)return 5;
   if(valid && id%3==1){
    // Identical relative-pose noise for controlled VO/EKF graph comparison.
    cv::Mat cov=cv::Mat::eye(6,6,CV_64F)*.001;cov.at<double>(5,5)=.0001;
    if(resetSinceMap || (lastMapStamp>0 && stamp-lastMapStamp>.6)){
      cov=cv::Mat::eye(6,6,CV_64F)*.05;cov.at<double>(5,5)=.02;
    }
    mapper.process(data,Transform(x,y,0.,0.,0.,yaw),cov);
    lastMapStamp=stamp;resetSinceMap=false;
   }
  }
  if(id%100==0)std::cout<<mode<<" "<<id<<std::endl;
 }
 if(!odom)mapper.close();
 std::cout<<"completed "<<mode<<" "<<id<<std::endl;
}
