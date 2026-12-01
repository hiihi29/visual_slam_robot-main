#!/usr/bin/env python3
"""Manual scene acceptance: rotate robot, save synchronized RGB/depth at eight headings.

Requires a freshly spawned mapping scene, no teleop or SLAM. Publishes cmd_vel
only when explicitly invoked; always sends stop on exit. Wheel odometry is
used only to select screenshot headings, never as a SLAM input.
"""
import argparse
from collections import OrderedDict
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from matplotlib.patches import Polygon


def stamp(message):
    return message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec


def image_array(message, dtype, channels=1):
    order = '>' if message.is_bigendian else '<'
    array = np.ndarray((message.height, message.width, channels),
                       dtype=np.dtype(dtype).newbyteorder(order), buffer=message.data,
                       strides=(message.step, np.dtype(dtype).itemsize*channels, np.dtype(dtype).itemsize))
    return array.copy().squeeze()


class CameraViews(Node):
    def __init__(self):
        super().__init__('mapping_scene_check', parameter_overrides=[rclpy.Parameter('use_sim_time', value=True)])
        self.cache = {name: OrderedDict() for name in ('rgb','depth','info','depth_info')}
        self.pair = None
        self.sim_time = None
        self.last_yaw = None
        self.heading = 0.
        self.xy = None
        self.start_xy = None
        self.max_drift = 0.
        self.command = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Clock, '/clock', self.clock, 10)
        self.create_subscription(Odometry, '/wheel/odometry', self.odom, 10)
        for name, topic, kind in [
                ('rgb','/camera/color/image_raw',Image),
                ('depth','/camera/aligned_depth_to_color/image_raw',Image),
                ('info','/camera/color/camera_info',CameraInfo),
                ('depth_info','/camera/aligned_depth_to_color/camera_info',CameraInfo)]:
            self.create_subscription(kind, topic, lambda m,n=name:self.image(n,m), 10)

    def clock(self, message):
        self.sim_time = message.clock.sec+message.clock.nanosec*1e-9

    def odom(self, message):
        q = message.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if self.last_yaw is not None:
            self.heading += math.atan2(math.sin(yaw-self.last_yaw), math.cos(yaw-self.last_yaw))
        self.last_yaw = yaw
        p = message.pose.pose.position
        self.xy = (p.x,p.y)
        if self.start_xy is None:
            self.start_xy = self.xy
        self.max_drift = max(self.max_drift, math.dist(self.start_xy,self.xy))

    def image(self, name, message):
        key = stamp(message)
        self.cache[name][key] = message
        while len(self.cache[name]) > 20:
            self.cache[name].popitem(last=False)
        if all(key in self.cache[n] for n in self.cache):
            self.pair = tuple(self.cache[n].pop(key) for n in ('rgb','depth','info','depth_info'))

    def wait(self, predicate, angular_speed=0., timeout=120):
        end, last_publish = time.monotonic()+timeout, 0.
        while not predicate():
            now = time.monotonic()
            if now >= end:
                raise RuntimeError('Timed out waiting for camera/clock or target heading')
            if now-last_publish >= .05:
                command = Twist()
                command.angular.z = angular_speed
                self.command.publish(command)
                last_publish = now
            rclpy.spin_once(self, timeout_sec=.01)

    def settle(self):
        end = self.sim_time+.7
        self.wait(lambda: self.sim_time >= end and self.pair is not None and stamp(self.pair[0])/1e9 >= end)


def save_view(node, output, index):
    rgb_message, depth_message, info, depth_info = node.pair
    assert rgb_message.encoding == 'rgb8' and depth_message.encoding == '32FC1'
    assert len({stamp(m) for m in node.pair}) == 1
    assert {m.header.frame_id for m in node.pair} == {'camera_color_optical_frame'}
    assert len({(m.width,m.height) for m in node.pair}) == 1
    assert list(info.k) == list(depth_info.k) and list(info.p) == list(depth_info.p)
    rgb, depth = image_array(rgb_message,'u1',3), image_array(depth_message,'f4')
    valid = np.isfinite(depth) & (depth >= .15) & (depth <= 6.)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    keypoints = cv2.ORB_create(nfeatures=1200).detect(gray,None)
    feature_depths = [bool(valid[min(round(k.pt[1]),depth.shape[0]-1),
                                min(round(k.pt[0]),depth.shape[1]-1)]) for k in keypoints]
    # Far pixels are bright and invalid depth is dark, with a fixed scale in every view.
    display = np.clip((depth-.15)/(6.-.15),0,1)
    depth_color = cv2.applyColorMap(np.uint8(np.nan_to_num(display,nan=0.,posinf=0.)*255),cv2.COLORMAP_TURBO)
    depth_color[~valid] = 0
    stem = f'view_{index:02d}'
    cv2.imwrite(str(output/f'{stem}_rgb.png'),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
    cv2.imwrite(str(output/f'{stem}_depth.png'),depth_color)
    np.savez_compressed(output/f'{stem}.npz',rgb=rgb,depth_m=depth,k=np.array(info.k).reshape(3,3),
                        stamp_ns=stamp(info), frame_id=info.header.frame_id)
    measurement = {'view':stem,'yaw_deg':math.degrees(node.heading),'stamp_ns':stamp(info),
                   'rgb_depth_skew_ns':stamp(rgb_message)-stamp(depth_message),
                   'frame_id':info.header.frame_id,'orb_keypoints':len(keypoints),
                   'keypoints_with_valid_depth':sum(feature_depths),
                   'valid_depth_fraction':float(valid.mean()),
                   'depth_median_m':float(np.median(depth[valid])) if valid.any() else None,
                   'pass':bool(len(keypoints)>=80 and sum(feature_depths)>=60 and valid.mean()>=.65)}
    print(json.dumps(measurement),flush=True)
    return measurement,rgb,cv2.cvtColor(depth_color,cv2.COLOR_BGR2RGB)


def save_layout(output):
    """Check a conservative 0.30 m robot-radius corridor along a suggested loop."""
    world_path = Path(__file__).resolve().parents[1]/'src/robot_gazebo/worlds/indoor_mapping.sdf'
    world = ET.parse(world_path).getroot().find('world')
    route = np.array([(0,0),(1.2,0),(1.2,1.2),(-1.2,1.2),
                      (-1.2,-1.2),(1.2,-1.2),(1.2,0),(0,0)])
    samples = np.concatenate([np.linspace(a,b,max(2,int(np.linalg.norm(b-a)/.025)))
                              for a,b in zip(route,route[1:])])
    fig,ax = plt.subplots(figsize=(8,8))
    clearance = float('inf')
    for model in world.findall('model'):
        pose = list(map(float,model.findtext('pose','0 0 0 0 0 0').split()))
        c,s = math.cos(pose[5]),math.sin(pose[5])
        rotation = np.array([[c,-s],[s,c]])
        has_collision = False
        for collision in model.findall('link/collision'):
            size = collision.findtext('geometry/box/size')
            if size is None:
                continue
            sx,sy,_ = map(float,size.split())
            p = list(map(float,collision.findtext('pose','0 0 0 0 0 0').split()))
            center = np.array(p[:2])@rotation.T+pose[:2]
            corners = np.array([[-sx/2,-sy/2],[sx/2,-sy/2],[sx/2,sy/2],[-sx/2,sy/2]])
            corners = corners@rotation.T+center
            ax.add_patch(Polygon(corners,facecolor='#a9b9c5',edgecolor='#344558',alpha=.8))
            # World-axis AABB is conservative for the few rotated crates.
            lower,upper = corners.min(axis=0),corners.max(axis=0)
            nearest = np.clip(samples,lower,upper)
            clearance = min(clearance,float(np.linalg.norm(samples-nearest,axis=1).min()))
            has_collision = True
        if has_collision and not model.get('name').endswith('_wall'):
            ax.text(pose[0],pose[1],model.get('name').replace('_','\n'),ha='center',va='center',fontsize=7)
    ax.plot(route[:,0],route[:,1],'--',color='#24806b',linewidth=22,alpha=.13)
    ax.plot(route[:,0],route[:,1],'--',color='#24806b',linewidth=2,label='Suggested manual route')
    ax.plot(0,0,'o',color='#d4891d',label='Start / return (0, 0)')
    ax.arrow(0,0,.55,0,width=.025,color='#d4891d',length_includes_head=True)
    for x,y,text in ((2.75,0,'EAST'),(-2.75,0,'WEST'),(0,2.8,'NORTH'),(0,-2.8,'SOUTH')):
        ax.text(x,y,text,ha='center',va='center',fontsize=9)
    ax.set(xlim=(-3.3,3.3),ylim=(-3.3,3.3),xlabel='X (m)',ylabel='Y (m)',aspect='equal',
           title=f'Mapping scene: clear route, camera height 0.163 m\n'
                 f'Minimum center-to-obstacle clearance: {clearance:.2f} m; robot envelope radius: 0.30 m')
    ax.grid(alpha=.2)
    ax.legend(loc='upper right',fontsize=8)
    fig.tight_layout()
    fig.savefig(output/'mapping_layout.png',dpi=150)
    plt.close(fig)
    assert clearance > .30, f'Suggested route obstructed: clearance={clearance}'
    return {'waypoints_m':route.tolist(),'min_center_clearance_m':clearance,
            'conservative_robot_radius_m':.30}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path('/data/results/mapping_scene'))
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'scene_check.json').unlink(missing_ok=True)
    route = save_layout(args.output)
    rclpy.init()
    node = CameraViews()
    measurements,images = [],[]
    try:
        node.wait(lambda:node.pair is not None and node.sim_time is not None and node.xy is not None)
        other = [p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')
                 if p.node_name != node.get_name()]
        assert not other, f'Stop other cmd_vel publishers first: {other}'
        assert math.hypot(*node.xy) < .1, 'Requires fresh spawn at the room center'
        for index in range(8):
            target = index*math.pi/4
            node.wait(lambda:node.heading>=target, angular_speed=.18)
            node.settle()
            measurement,rgb,depth = save_view(node,args.output,index)
            measurements.append(measurement)
            images.append((rgb,depth))
        node.wait(lambda:node.heading>=2*math.pi,angular_speed=.18)
        node.settle()
        fig,axes = plt.subplots(4,4,figsize=(18,13))
        for i,(rgb,depth) in enumerate(images):
            row,col = divmod(i,2)
            for offset,data,label in ((0,rgb,'RGB'),(1,depth,'Depth .15-6 m')):
                ax = axes[row,col*2+offset]
                ax.imshow(data)
                ax.set_title(f'{measurements[i]["yaw_deg"]:.1f} deg | {label}',fontsize=10)
                ax.axis('off')
        fig.suptitle('Mapping room: 8 synchronized RGB-D views at camera height 0.163 m\n'
                     'Scene acceptance only; VO / SLAM not running. Black depth pixels = invalid.',fontsize=14)
        fig.tight_layout(rect=(0,0,1,.95))
        fig.savefig(args.output/'mapping_views.png',dpi=150)
        plt.close(fig)
        success = all(view['pass'] for view in measurements) and node.max_drift < .15
        report = {'status':'PASS' if success else 'FAIL','world':'indoor_mapping',
                  'criteria':{'min_orb_keypoints':80,'min_keypoints_with_valid_depth':60,
                              'min_valid_depth_fraction':.65,'max_rotation_drift_m':.15},
                  'max_rotation_drift_m':node.max_drift,'final_yaw_deg':math.degrees(node.heading),
                  'suggested_route':route,
                  'vo_tested':False,'views':measurements}
        (args.output/'scene_check.json').write_text(json.dumps(report,indent=2)+'\n')
        assert success, 'Scene criteria failed; inspect scene_check.json and mapping_views.png'
    finally:
        for _ in range(5):
            node.command.publish(Twist())
            rclpy.spin_once(node,timeout_sec=.02)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
