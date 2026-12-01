#!/usr/bin/env python3
"""Explicit simulation mapping acceptance; short VO-controlled loop, save database and artifacts."""
import os,sys,time,json,signal,subprocess,math,sqlite3,shutil
from pathlib import Path
from datetime import datetime,timezone
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import PointCloud2
from rtabmap_msgs.msg import Info,OdomInfo
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile,DurabilityPolicy
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from evaluate_vo_motion import matrix,angle,wrap

class Run(Node):
 def __init__(self):
  super().__init__('first_mapping_acceptance',parameter_overrides=[rclpy.Parameter('use_sim_time',value=True)])
  self.sim=None;self.vo=None;self.lost=True;self.poses=[];self.infos=[];self.maps=[];self.grid=None;self.clouds=[]
  self.pub=self.create_publisher(Twist,'/cmd_vel',10)
  self.create_subscription(Clock,'/clock',lambda m:setattr(self,'sim',m.clock.sec+m.clock.nanosec*1e-9),10)
  self.create_subscription(Odometry,'/vo/odom',self.odom,30)
  self.create_subscription(OdomInfo,'/vo/odom_info',lambda m:setattr(self,'lost',m.lost),30)
  self.create_subscription(Info,'/rtabmap/info',self.info,30)
  q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.create_subscription(OccupancyGrid,'/rtabmap/map',self.map,q)
  self.create_subscription(PointCloud2,'/rtabmap/cloud_map',self.cloud,q)
 def odom(self,m):
  p=m.pose.pose;self.vo=matrix([p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]);self.vo_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  self.poses.append([self.vo_stamp,*self.vo[:3,3],angle(self.vo)])
 def info(self,m):
  self.infos.append({'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'ref_id':m.ref_id,'loop_closure_id':m.loop_closure_id,'proximity_id':m.proximity_detection_id,'stats':dict(zip(m.stats_keys,m.stats_values))})
 def map(self,m):
  a=np.asarray(m.data);self.grid=m;self.maps.append({'sim':self.sim,'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,'known':int((a>=0).sum()),'occupied':int((a>=50).sum())})
 def cloud(self,m):self.clouds.append({'sim':self.sim,'points':m.width*m.height})
 def send(self,v=0.,w=0.):
  t=Twist();t.linear.x=float(v);t.angular.z=float(w);self.pub.publish(t)
 def wait(self,seconds):
  start=self.sim;deadline=time.monotonic()+max(60,seconds*10)
  while self.sim-start<seconds:
   self.send();rclpy.spin_once(self,timeout_sec=.02)
   assert time.monotonic()<deadline,'Clock stalled'
 def goal(self,xy):
  begin=self.sim;deadline=time.monotonic()+180
  while True:
   rclpy.spin_once(self,timeout_sec=.02)
   assert not self.lost and self.sim-self.vo_stamp<1,'VO lost/stale'
   local=np.linalg.inv(self.origin)@self.vo;dx,dy=xy[0]-local[0,3],xy[1]-local[1,3];d=math.hypot(dx,dy)
   if d<.04:break
   e=float(wrap(math.atan2(dy,dx)-angle(local)));self.send(min(.08,.6*d) if abs(e)<.15 else 0.,np.clip(e*1.2,-.18,.18))
   assert self.sim-begin<130 and time.monotonic()<deadline,'Route timeout'
  self.send();print('Reached',xy,'sim',self.sim,flush=True)
 def heading(self):
  deadline=time.monotonic()+150
  while True:
   rclpy.spin_once(self,timeout_sec=.02);e=float(wrap(-angle(np.linalg.inv(self.origin)@self.vo)))
   if abs(e)<.025:break
   assert not self.lost and time.monotonic()<deadline
   self.send(0,np.clip(e,-.18,.18))
  self.send()

def main():
 out=Path('/data/results')/('first_mapping_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'));out.mkdir();db=Path('/data/maps')/(out.name+'.db');db.parent.mkdir(exist_ok=True)
 print('Results',out,'Database',db,flush=True)
 env=os.environ.copy();env.update(ROS_DOMAIN_ID='145',IGN_PARTITION=out.name);os.environ.update(ROS_DOMAIN_ID='145')
 log=(out/'launch.log').open('w');launch=subprocess.Popen(['ros2','launch','robot_bringup','sim_mapping.launch.py','mode:=mapping','gui:=false','rviz:=false','database_path:='+str(db)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 node=None;report={'database':str(db),'status':'RUNNING','ground_truth':False,'controller':'VO feedback only','max_linear_m_s':.08,'max_angular_rad_s':.18}
 try:
  subprocess.run([sys.executable,'/ros2_ws/tools/check_mapping_tf.py','--output',str(out/'tf_audit.json')],env=env,stdout=(out/'audit.log').open('w'),stderr=subprocess.STDOUT,check=True,timeout=150)
  rclpy.init();node=Run();deadline=time.monotonic()+80
  while node.sim is None or node.vo is None or node.lost or not node.infos:
   rclpy.spin_once(node,timeout_sec=.02);assert time.monotonic()<deadline,'Mapping not ready'
  node.wait(3);node.origin=node.vo.copy()
  # One small square then restore the starting heading.
  for goal in [(0.8,0),(0.8,0.8),(0,0.8),(0,0)]:node.goal(goal);node.wait(1)
  node.heading();node.wait(8)
  report.update(status='RECORDED',route_nominal_m=3.2,return_vo_local=(np.linalg.inv(node.origin)@node.vo).tolist(),map_updates=node.maps,cloud_updates=node.clouds,loop_closures=[i for i in node.infos if i['loop_closure_id']>0],proximity_events=[i for i in node.infos if i['proximity_id']>0])
  np.savetxt(out/'vo_trajectory.csv',node.poses,delimiter=',',header='stamp,x,y,z,yaw',comments='')
  (out/'rtabmap_info.json').write_text(json.dumps(node.infos,indent=2))
  if node.grid:
   m=node.grid;a=np.array(m.data,dtype=np.int16).reshape(m.info.height,m.info.width);np.savez_compressed(out/'occupancy.npz',data=a,resolution=m.info.resolution,origin=[m.info.origin.position.x,m.info.origin.position.y]);fig,ax=plt.subplots(figsize=(8,8));ax.imshow(a,origin='lower',vmin=-1,vmax=100,cmap='gray_r',extent=[m.info.origin.position.x,m.info.origin.position.x+m.info.width*m.info.resolution,m.info.origin.position.y,m.info.origin.position.y+m.info.height*m.info.resolution]);ax.set(xlabel='map X (m)',ylabel='map Y (m)',title='First RGB-D occupancy map');fig.savefig(out/'occupancy.png',dpi=160);plt.close(fig)
  subprocess.run([sys.executable,'/ros2_ws/tools/check_mapping_tf.py','--output',str(out/'tf_audit_after.json')],env=env,stdout=(out/'audit_after.log').open('w'),stderr=subprocess.STDOUT,timeout=120)
 except Exception as e:report.update(status='FAIL',error=repr(e));raise
 finally:
  if node:node.send();node.destroy_node();rclpy.shutdown()
  launch.send_signal(signal.SIGINT)
  try:launch.wait(timeout=45)
  except subprocess.TimeoutExpired:os.killpg(launch.pid,signal.SIGTERM);launch.wait(timeout=15)
  log.close()
  if db.exists():
   con=sqlite3.connect(f'file:{db}?mode=ro',uri=True);report['database_integrity']=con.execute('pragma integrity_check').fetchone()[0];report['database_node_count']=con.execute('select count(*) from Node').fetchone()[0];con.close();report['database_bytes']=db.stat().st_size
  (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k not in ['map_updates','cloud_updates','loop_closures','proximity_events']},indent=2),flush=True)
if __name__=='__main__':main()
