#!/usr/bin/env python3
"""Read-only mapping TF writer and simulation-time audit."""
import argparse,json,time
import rclpy
from rcl_interfaces.srv import GetParameters
from check_sim_time_tf import Audit,tf_writer_sources

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);args=p.parse_args();rclpy.init();n=Audit()
 try:
  deadline=time.monotonic()+90
  while time.monotonic()<deadline:
   rclpy.spin_once(n,timeout_sec=.05)
   if ('map','odom') in n.seen_edges and all(len(n.headers[k])>=10 for k in ['rgb','depth','color_info','depth_info']):break
  sources=tf_writer_sources(n);result={}
  for edge,ids in sources.items():
   assert len(ids)==1,(edge,ids)
   expected='rtabmap' if edge==('map','odom') else 'rgbd_odometry' if edge==('odom','base_footprint') else 'robot_state_publisher'
   assert set(ids.values())=={expected},(edge,ids,expected)
   result[' -> '.join(edge)]=ids
  assert ('map','odom') in sources and ('odom','base_footprint') in sources
  params={}
  for name in ['/robot_state_publisher','/gazebo_bridge','/camera_bridge','/vo/rgbd_odometry','/rtabmap/rtabmap']:
   client=n.create_client(GetParameters,name+'/get_parameters');assert client.wait_for_service(timeout_sec=5),name
   f=client.call_async(GetParameters.Request(names=['use_sim_time']));rclpy.spin_until_future_complete(n,f,timeout_sec=8);assert f.done() and f.result().values[0].bool_value,name;params[name]=True
  assert not n.get_publishers_info_by_topic('/ground_truth/odometry')
  assert not any(x=='diff_drive_tf_bridge' for x in n.get_node_names())
  from pathlib import Path
  Path(args.output).write_text(json.dumps({'status':'PASS','use_sim_time':params,'tf_writer_gids':result,'ground_truth_publishers':0},indent=2))
  print('PASS: mapping TF writers and use_sim_time')
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
