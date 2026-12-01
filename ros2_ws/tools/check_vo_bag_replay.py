#!/usr/bin/env python3
"""Smoke-test a recorded reference with a fresh VO node and selective playback.

Does not launch Gazebo or replay reference VO/TF/ground-truth outputs as input.
This checks replay readiness, not full-trajectory accuracy or runtime speed.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import Image
from tf2_ros import Buffer,TransformListener
from tf2_msgs.msg import TFMessage

CAMERA = ['/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw',
          '/camera/color/camera_info','/camera/aligned_depth_to_color/camera_info']


def ns(message):
    return message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec


class ReplayProbe(Node):
    def __init__(self):
        super().__init__('replay_readiness',parameter_overrides=[rclpy.Parameter('use_sim_time',value=True)])
        self.valid=[];self.images=set();self.info=[]
        self.ground_messages=0;self.dynamic_edges=set()
        self.buffer=Buffer(node=self);self.listener=TransformListener(self.buffer,self)
        self.create_subscription(Odometry,'/replay/odom',self.odometry,30)
        self.create_subscription(OdomInfo,'/replay/odom_info',lambda m:self.info.append(m.lost),30)
        self.create_subscription(Image,CAMERA[0],lambda m:self.images.add(ns(m)),30)
        self.create_subscription(Odometry,'/ground_truth/odometry',self.ground,10)
        self.create_subscription(TFMessage,'/tf',self.tf,30)

    def ground(self,message):
        self.ground_messages+=1

    def tf(self,message):
        self.dynamic_edges.update((t.header.frame_id,t.child_frame_id) for t in message.transforms)

    def odometry(self,message):
        q=message.pose.pose.orientation
        if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.05:
            assert message.header.frame_id=='odom' and message.child_frame_id=='base_footprint'
            self.valid.append(ns(message))


def stop(process):
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL);process.wait()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('--results',type=Path,required=True)
    args=parser.parse_args()
    output=args.results
    env=os.environ.copy();env['ROS_DOMAIN_ID']=str(140+os.getpid()%10)
    replay_topics=[*CAMERA,'/tf_static']
    rclpy.init(domain_id=int(env['ROS_DOMAIN_ID']))
    node=ReplayProbe()
    binary=Path(get_package_prefix('rtabmap_odom'))/'lib/rtabmap_odom/rgbd_odometry'
    command=[str(binary),'--ros-args','-r','__node:=replay_rgbd_odometry','-r','__ns:=/replay',
             '--params-file',str(output/'configuration/rgbd_odometry.yaml'),
             '-r','rgb/image:='+CAMERA[0],'-r','depth/image:='+CAMERA[1],
             '-r','rgb/camera_info:='+CAMERA[2],'-r','odom:=/replay/odom',
             '-r','odom_info:=/replay/odom_info']
    vo=player=None
    try:
        with (output/'replay_vo.log').open('w') as vo_log,(output/'replay_player.log').open('w') as player_log:
            vo=subprocess.Popen(command,env=env,stdout=vo_log,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(args.bag),'--clock','--rate','1',
                                     '--topics',*replay_topics],env=env,stdout=player_log,
                                    stderr=subprocess.STDOUT,start_new_session=True)
            deadline=time.monotonic()+40
            ready=False
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.02)
                if len(node.valid)>=25 and node.info and not node.info[-1]:
                    try:
                        node.buffer.lookup_transform('base_footprint','camera_color_optical_frame',
                                                     Time(nanoseconds=node.valid[-1]))
                        ready=True;break
                    except Exception:
                        pass
            assert ready,'Replay did not produce valid VO and timestamped camera TF'
            assert all(stamp in node.images for stamp in node.valid),'Replay VO stamps differ from images'
            assert node.ground_messages==0,'Ground truth accidentally replayed'
            assert node.dynamic_edges=={('odom','base_footprint')},'Reference dynamic TF accidentally replayed'
            report={'status':'PASS','bag':str(args.bag),'fresh_vo_valid_samples':len(node.valid),
                    'replayed_topics':replay_topics,'clock_source':'bag player --clock',
                    'reference_dynamic_tf_replayed':False,'reference_odometry_replayed':False,
                    'ground_truth_replayed':False,'full_trajectory_accuracy_tested':False}
            (output/'bag_replay_smoke.json').write_text(json.dumps(report,indent=2)+'\n')
            print(json.dumps(report,indent=2),flush=True)
    finally:
        stop(player);stop(vo);node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
