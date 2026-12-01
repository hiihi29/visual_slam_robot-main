#!/usr/bin/env python3
"""Explicit VO acceptance experiment in the mapping room; not a bringup node.

Fresh spawn at (0,0), mode:=vo, ground_truth:=true, no teleop. Drives a timed
straight/turn/mixed route using sim clock only. Ground truth is recorded for
evaluation and NEVER controls commands or enters visual odometry.
"""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import Image

SOURCE_BYTES = Path(__file__).read_bytes()


def stamp(message):
    return message.header.stamp.sec+message.header.stamp.nanosec*1e-9


def pose(message):
    p,q = message.pose.pose.position,message.pose.pose.orientation
    return [p.x,p.y,p.z,q.x,q.y,q.z,q.w]


def matrix(values):
    x,y,z,w = values[3:]
    result = np.eye(4)
    result[:3,:3] = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                    [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                    [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    result[:3,3] = values[:3]
    return result


def angle(transform):
    return math.atan2(transform[1,0],transform[0,0])


def wrap(value):
    return np.arctan2(np.sin(value),np.cos(value))


def interpolate(a,b,fraction):
    xyz = np.asarray(a[:3])*(1-fraction)+np.asarray(b[:3])*fraction
    qa,qb = np.asarray(a[3:]),np.asarray(b[3:])
    dot = float(np.dot(qa,qb))
    if dot < 0:
        qb,dot = -qb,-dot
    if dot > .9995:
        q = qa*(1-fraction)+qb*fraction
        q /= np.linalg.norm(q)
    else:
        theta = math.acos(np.clip(dot,-1,1))
        q = (math.sin((1-fraction)*theta)*qa+math.sin(fraction*theta)*qb)/math.sin(theta)
    return [*xyz,*q]


class Experiment(Node):
    def __init__(self):
        super().__init__('vo_motion_evaluation',parameter_overrides=[rclpy.Parameter('use_sim_time',value=True)])
        self.sim = None
        self.vo,self.ground,self.info,self.images,self.commands,self.phases = [],[],[],[],[],[]
        self.phase = 'warmup'
        self.profile = 'short'
        self.publisher = self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(Clock,'/clock',self.clock,10)
        self.create_subscription(Odometry,'/vo/odom',self.vo_cb,50)
        self.create_subscription(Odometry,'/ground_truth/odometry',self.ground_cb,100)
        self.create_subscription(OdomInfo,'/vo/odom_info',self.info_cb,50)
        self.create_subscription(Image,'/camera/color/image_raw',self.image_cb,30)

    def clock(self,message):
        self.sim = message.clock.sec+message.clock.nanosec*1e-9

    def vo_cb(self,message):
        values = pose(message)
        valid = (all(math.isfinite(v) for v in values) and
                 abs(sum(v*v for v in values[3:])-1) < .05 and
                 all(math.isfinite(message.pose.covariance[i]) and
                     0 <= message.pose.covariance[i] < 9999 for i in (0,7,14,21,28,35)))
        self.vo.append({'stamp':stamp(message),'receipt_sim':self.sim,'receipt_wall':time.monotonic(),
                        'pose':values,'valid':valid,'frame_id':message.header.frame_id,
                        'child_frame_id':message.child_frame_id})

    def ground_cb(self,message):
        self.ground.append({'stamp':stamp(message),'pose':pose(message),
                            'frame_id':message.header.frame_id,'child_frame_id':message.child_frame_id})

    def info_cb(self,message):
        self.info.append({'stamp':stamp(message),'receipt_sim':self.sim,'lost':message.lost,
                          'inliers':message.inliers,'features':message.features,
                          'processing_wall_ms':message.time_estimation*1000})

    def image_cb(self,message):
        self.images.append(stamp(message))

    def send(self,linear=0.,angular=0.):
        message = Twist()
        message.linear.x,message.angular.z = linear,angular
        self.publisher.publish(message)
        self.commands.append({'stamp':self.sim,'linear':linear,'angular':angular,'phase':self.phase})

    def wait_ready(self):
        deadline = time.monotonic()+90
        while self.sim is None or len(self.vo)<8 or not self.ground or not self.info:
            rclpy.spin_once(self,timeout_sec=.02)
            if time.monotonic()>deadline:
                raise RuntimeError('Camera/VO/ground truth not ready')
        others = [p.node_name for p in self.get_publishers_info_by_topic('/cmd_vel')
                  if p.node_name != self.get_name()]
        assert not others, f'Stop other cmd_vel publishers: {others}'
        assert not any(name=='rtabmap' for name in self.get_node_names()), 'Run mode:=vo for this experiment'
        assert math.hypot(*self.ground[-1]['pose'][:2])<.05, 'Requires fresh spawn at origin'

    def drive(self,name,seconds,linear=0.,angular=0.):
        self.phase = name
        start,wall_start = self.sim,time.monotonic()
        entry = {'name':name,'start':start,'end':None,'linear':linear,'angular':angular}
        self.phases.append(entry)
        last_send = 0.
        while self.sim-start < seconds:
            now = time.monotonic()
            if now-wall_start > max(90,seconds*8):
                raise RuntimeError('Sim clock stopped or rendering too slow')
            if now-last_send >= .04:
                self.send(linear,angular)
                last_send = now
            rclpy.spin_once(self,timeout_sec=.005)
        entry['end'] = self.sim
        print(f'{name}: {self.sim-start:.2f} sim seconds',flush=True)

    def navigate(self,name,goal):
        """Follow a local waypoint using VO feedback only, never ground truth."""
        self.phase = name
        entry = {'name':name,'start':self.sim,'end':None,'linear':None,'angular':None,
                 'goal_vo_local_m':list(goal)}
        self.phases.append(entry)
        wall_start,last_send = time.monotonic(),0.
        while True:
            rclpy.spin_once(self,timeout_sec=.005)
            assert self.vo[-1]['valid'] and not self.info[-1]['lost'], 'VO lost; stopping route'
            assert self.sim-self.vo[-1]['stamp'] < .6, 'VO stale; stopping route'
            local = np.linalg.inv(self.controller_origin)@matrix(self.vo[-1]['pose'])
            dx,dy = goal[0]-local[0,3],goal[1]-local[1,3]
            distance = math.hypot(dx,dy)
            if distance < .025:
                break
            error = float(wrap(math.atan2(dy,dx)-angle(local)))
            linear = min(.12,.6*distance) if abs(error)<.15 else 0.
            angular = float(np.clip(1.4*error,-.24,.24))
            now = time.monotonic()
            if now-wall_start > 150 or self.sim-entry['start']>75:
                raise RuntimeError(f'Waypoint timeout: {name}, distance={distance}')
            if now-last_send >= .04:
                self.send(linear,angular)
                last_send = now
        self.send()
        entry['end'] = self.sim
        print(f'{name}: {entry["end"]-entry["start"]:.2f} sim seconds',flush=True)


def write_csv(path,rows):
    if not rows:
        return
    with path.open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def save_raw(node,output):
    for name,rows in [('vo',node.vo),('ground_truth',node.ground)]:
        flattened = []
        for row in rows:
            item = {k:v for k,v in row.items() if k!='pose'}
            item.update(zip(('x','y','z','qx','qy','qz','qw'),row['pose']))
            flattened.append(item)
        write_csv(output/f'{name}.csv',flattened)
    write_csv(output/'odom_info.csv',node.info)
    write_csv(output/'commands.csv',node.commands)
    write_csv(output/'image_stamps.csv',[{'stamp':t} for t in node.images])
    (output/'phases.json').write_text(json.dumps(node.phases,indent=2)+'\n')
    (output/'protocol.json').write_text(json.dumps({
        'profile':node.profile,'controller':'VO waypoint feedback' if node.profile=='long' else 'sim-time open loop',
        'ground_truth_in_controller':False,
        'nominal_path_length_m':33.6 if node.profile=='long' else 16.7*.06+10*.05+math.pi/2/.16*.05+12*.05,
        'room':'indoor_mapping','alignment':'initial pose only','use_sim_time':True,
    },indent=2)+'\n')


def load_raw(output):
    """Recompute metrics from recorded measurements without commanding the robot."""
    def rows(name):
        with (output/(name+'.csv')).open() as stream:
            return list(csv.DictReader(stream))
    node = SimpleNamespace()
    for name in ('vo','ground_truth'):
        values = []
        for row in rows(name):
            item = {'stamp':float(row['stamp']),'frame_id':row['frame_id'],
                    'child_frame_id':row['child_frame_id'],
                    'pose':[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')]}
            if name == 'vo':
                item.update(valid=row['valid']=='True',receipt_sim=float(row['receipt_sim']),
                            receipt_wall=float(row['receipt_wall']))
            values.append(item)
        setattr(node,'vo' if name=='vo' else 'ground',values)
    node.info = [{key:(value=='True' if key=='lost' else
                      int(value) if key in ('inliers','features') else float(value)) for key,value in row.items()}
                 for row in rows('odom_info')]
    node.images = [float(row['stamp']) for row in rows('image_stamps')]
    node.phases = json.loads((output/'phases.json').read_text())
    protocol = output/'protocol.json'
    node.profile = json.loads(protocol.read_text())['profile'] if protocol.exists() else 'short'
    return node


def evaluate(node,output):
    begin = node.phases[0]['start']
    end = node.phases[-1]['end']
    ground = sorted(node.ground,key=lambda x:x['stamp'])
    ground_stamps = [r['stamp'] for r in ground]
    samples = [r for r in node.vo if begin<=r['stamp']<=end]
    assert all(b['stamp']>a['stamp'] for a,b in zip(samples,samples[1:])), 'Repeated/backward VO timestamps'
    assert samples and all(r['frame_id']=='odom' and r['child_frame_id']=='base_footprint' for r in samples)
    assert all(r['frame_id']=='world' and r['child_frame_id']=='base_footprint' for r in ground)
    stamps,vo,true,latency = [],[],[],[]
    for sample in samples:
        index = bisect_right(ground_stamps,sample['stamp'])
        if not sample['valid'] or not 0<index<len(ground):
            continue
        a,b = ground[index-1],ground[index]
        assert b['stamp']-a['stamp'] < .1, 'Ground truth interpolation gap'
        fraction = (sample['stamp']-a['stamp'])/(b['stamp']-a['stamp'])
        stamps.append(sample['stamp'])
        vo.append(matrix(sample['pose']))
        true.append(matrix(interpolate(a['pose'],b['pose'],fraction)))
        latency.append((sample['receipt_sim']-sample['stamp'])*1000)
    assert len(stamps)>=30, 'Insufficient valid VO samples'
    stamps = np.asarray(stamps)
    true,vo = np.asarray(true),np.asarray(vo)
    alignment = true[0]@np.linalg.inv(vo[0])
    aligned = alignment@vo
    errors = np.linalg.norm(aligned[:,:3,3]-true[:,:3,3],axis=1)
    yaw_error = np.degrees(wrap(np.array([angle(t) for t in aligned])-np.array([angle(t) for t in true])))
    latency = np.asarray(latency)
    dense_gt = [r for r in ground if begin<=r['stamp']<=end]
    dense_xyz = np.array([r['pose'][:3] for r in dense_gt])
    dense_t = np.array([r['stamp'] for r in dense_gt])
    dense_distance = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(dense_xyz[:,:2],axis=0),axis=1))]
    ground_path = float(dense_distance[-1])
    distance_axis = np.interp(stamps,dense_t,dense_distance)
    segments,relative = [],{}
    for length in (1.,5.,10.):
        measurements = []
        for offset in np.arange(0.,distance_axis[-1]-length,1.):
            i,j = np.searchsorted(distance_axis,[offset,offset+length])
            if j>=len(stamps) or i==j:
                continue
            delta_gt = np.linalg.inv(true[i])@true[j]
            delta_vo = np.linalg.inv(vo[i])@vo[j]
            error = np.linalg.inv(delta_gt)@delta_vo
            travelled = float(distance_axis[j]-distance_axis[i])
            value = {'segment_nominal_m':length,'start_stamp':float(stamps[i]),'end_stamp':float(stamps[j]),
                     'ground_path_m':travelled,'translation_error_m':float(np.linalg.norm(error[:3,3])),
                     'yaw_error_deg':abs(math.degrees(angle(error)))}
            value['translation_error_percent'] = 100*value['translation_error_m']/travelled
            measurements.append(value);segments.append(value)
        if measurements:
            relative[str(int(length))+'m'] = {
                'segments':len(measurements),
                'mean_translation_percent':float(np.mean([v['translation_error_percent'] for v in measurements])),
                'p95_translation_percent':float(np.percentile([v['translation_error_percent'] for v in measurements],95)),
                'mean_yaw_deg':float(np.mean([v['yaw_error_deg'] for v in measurements]))}
    diagnostics = [r for r in node.info if begin<=r['stamp']<=end]
    lost_count = sum(r['lost'] for r in diagnostics)
    lost_events = sum(r['lost'] and (i==0 or not diagnostics[i-1]['lost']) for i,r in enumerate(diagnostics))
    phases = []
    for phase in node.phases:
        indexes = np.flatnonzero((stamps>=phase['start']) & (stamps<=phase['end']))
        if len(indexes)<2:
            continue
        first,last = indexes[0],indexes[-1]
        dv,dt = aligned[last,:3,3]-aligned[first,:3,3],true[last,:3,3]-true[first,:3,3]
        yv = float(np.degrees(wrap(angle(aligned[last])-angle(aligned[first]))))
        yt = float(np.degrees(wrap(angle(true[last])-angle(true[first]))))
        phases.append({'name':phase['name'],'vo_translation_m':float(np.linalg.norm(dv)),
                       'ground_translation_m':float(np.linalg.norm(dt)),
                       'translation_vector_error_m':float(np.linalg.norm(dv-dt)),
                       'vo_yaw_change_deg':yv,'ground_yaw_change_deg':yt,
                       'yaw_change_error_deg':float(abs(np.degrees(wrap(math.radians(yv-yt))))),
                       'direction_cosine':float(np.dot(dv,dt)/(np.linalg.norm(dv)*np.linalg.norm(dt)))
                           if min(np.linalg.norm(dv),np.linalg.norm(dt))>.02 else None})
    quarter = max(1,len(latency)//4)
    growth = float(np.median(latency[-quarter:])-np.median(latency[:quarter]))
    slope = float(np.polyfit(stamps-stamps[0],latency,1)[0])
    valid_ratio = sum(r['valid'] for r in samples)/len(samples)
    camera_frames = sum(begin<=t<=stamps[-1] for t in node.images)
    matched_fraction = len(stamps)/max(1,camera_frames)
    checks = {
        'valid_pose_ratio_at_least_98_percent':valid_ratio>=.98,
        'no_tracking_loss_after_warmup':lost_events==0,
        'latency_p95_under_250_sim_ms':float(np.percentile(latency,95))<=250,
        'latency_growth_under_100_sim_ms':growth<=100,
        'latency_slope_under_1_ms_per_sim_s':slope<=1,
        'at_least_90_percent_camera_frames_estimated':matched_fraction>=.90,
    }
    if node.profile == 'long':
        checks.update(ground_path_at_least_30_m=ground_path>=30,
                      relative_error_5m_mean_under_5_percent=relative.get('5m',{}).get('mean_translation_percent',math.inf)<=5)
    else:
        straight = next(p for p in phases if p['name']=='straight')
        turn = next(p for p in phases if p['name']=='turn_in_place')
        checks.update(translation_rmse_under_10_cm=float(np.sqrt(np.mean(errors**2)))<=.10,
                      translation_max_under_20_cm=float(errors.max())<=.20,
                      yaw_rmse_under_5_deg=float(np.sqrt(np.mean(yaw_error**2)))<=5,
                      yaw_max_under_10_deg=float(np.abs(yaw_error).max())<=10,
                      straight_follows_ground_direction=straight['direction_cosine'] is not None and straight['direction_cosine']>.95,
                      turn_body_translation_error_under_8_cm=turn['translation_vector_error_m']<=.08,
                      turn_yaw_error_under_5_deg=turn['yaw_change_error_deg']<=5)
    checks = {key:bool(value) for key,value in checks.items()}
    processing = [r['processing_wall_ms'] for r in diagnostics]
    report = {'status':'PASS' if all(checks.values()) else 'FAIL','checks':checks,'profile':node.profile,
              'alignment':'One SE(3) transform at first evaluated pose; no scale or full-trajectory fit',
              'initial_alignment_matrix':alignment.tolist(),
              'evaluated_frame':'base_footprint','ground_truth_use':'Recording and comparison only; never controller or VO input',
              'nominal_path_m':33.6 if node.profile=='long' else 16.7*.06+10*.05+math.pi/2/.16*.05+12*.05,
              'ground_path_planar_m':ground_path,
              'ground_path_3d_m':float(np.linalg.norm(np.diff(dense_xyz,axis=0),axis=1).sum()),
              'ground_bounds_xy_m':{'min':dense_xyz[:,:2].min(axis=0).tolist(),'max':dense_xyz[:,:2].max(axis=0).tolist()},
              'endpoint_error_m':float(errors[-1]),'endpoint_ground_distance_m':float(distance_axis[-1]),
              'endpoint_error_percent_of_ground_path':100*float(errors[-1])/float(distance_axis[-1]),
              'relative_pose_error_by_ground_distance':relative,
              'duration_sim_s':end-begin,'valid_vo_samples':len(stamps),'valid_pose_fraction':valid_ratio,
              'tracking_lost_samples':lost_count,'tracking_lost_events':lost_events,
              'translation_rmse_m':float(np.sqrt(np.mean(errors**2))),'translation_max_m':float(errors.max()),
              'yaw_rmse_deg':float(np.sqrt(np.mean(yaw_error**2))),'yaw_max_deg':float(np.abs(yaw_error).max()),
              'latency_sim_ms':{'median':float(np.median(latency)),'p95':float(np.percentile(latency,95)),
                                'max':float(latency.max()),'min':float(latency.min()),
                                'last_minus_first_quarter_median':growth,'slope_ms_per_sim_s':slope},
              'processing_wall_ms':{'median':float(np.median(processing)),'p95':float(np.percentile(processing,95))},
              'inliers':{'minimum':min(r['inliers'] for r in diagnostics),'median':float(np.median([r['inliers'] for r in diagnostics]))},
              'estimated_camera_frame_fraction':matched_fraction,'phases':phases}
    report['analysis_source_sha256'] = hashlib.sha256(SOURCE_BYTES).hexdigest()
    (output/'analysis_source.py').write_bytes(SOURCE_BYTES)
    (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    write_csv(output/'relative_pose_error.csv',segments)
    write_csv(output/'aligned_trajectory.csv',[{'stamp':float(t),'gt_x':g[0,3],'gt_y':g[1,3],
              'vo_x':v[0,3],'vo_y':v[1,3],'translation_error_m':e,'yaw_error_deg':y,'latency_sim_ms':lag}
              for t,g,v,e,y,lag in zip(stamps,true,aligned,errors,yaw_error,latency)])
    fig,axes = plt.subplots(2,2,figsize=(13,10))
    axes[0,0].plot(true[:,0,3],true[:,1,3],label='Ground truth')
    axes[0,0].plot(aligned[:,0,3],aligned[:,1,3],'--',label='RGB-D VO')
    axes[0,0].set(xlabel='X (m)',ylabel='Y (m)',aspect='equal',title='Body frame trajectory; initial-pose alignment only')
    axes[0,0].legend()
    elapsed = stamps-stamps[0]
    axes[0,1].plot(elapsed,errors*100,label='Position error (cm)')
    axes[0,1].plot(elapsed,yaw_error,label='Yaw error (deg)')
    axes[0,1].set(xlabel='Simulation time (s)',title='Trajectory error')
    axes[0,1].legend()
    times = np.array([r['stamp']-stamps[0] for r in diagnostics])
    axes[1,0].plot(times,[r['inliers'] for r in diagnostics],label='Inliers')
    axes[1,0].plot(times,[r['features'] for r in diagnostics],label='Features',alpha=.6)
    axes[1,0].set(xlabel='Simulation time (s)',title=f'Tracking: {lost_events} loss events')
    axes[1,0].legend()
    axes[1,1].plot(elapsed,latency,label='Receipt delay (simulation ms)')
    axes[1,1].plot(times,processing,label='Processing (wall ms)',alpha=.7)
    axes[1,1].set(xlabel='Simulation time (s)',title='Delay and processing; different clock units')
    axes[1,1].legend()
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle('VO motion acceptance: '+report['status'])
    fig.tight_layout()
    fig.savefig(output/'vo_motion.png',dpi=160)
    plt.close(fig)
    fig,axes = plt.subplots(1,2,figsize=(13,4.5))
    axes[0].plot(distance_axis,errors*100)
    axes[0].set(xlabel='Ground-truth cumulative planar path (m)',ylabel='Position error (cm)',
                title=f'Initial-pose alignment only; path {ground_path:.2f} m')
    for length in (1.,5.,10.):
        rows = [v for v in segments if v['segment_nominal_m']==length]
        if rows:
            axes[1].plot([np.interp(v['start_stamp'],stamps,distance_axis) for v in rows],
                         [v['translation_error_percent'] for v in rows],'.-',label=f'{length:g} m segments')
    axes[1].set(xlabel='Segment start distance (m)',ylabel='Relative translation error (%)',title='Overlapping distance-based RPE')
    axes[1].legend()
    for ax in axes:ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(output/'drift_by_distance.png',dpi=160);plt.close(fig)
    print(json.dumps(report,indent=2),flush=True)
    assert report['status']=='PASS','VO acceptance criteria failed; raw measurements retained'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path('/data/results/vo_motion'))
    parser.add_argument('--analyze-only',action='store_true',help='Read CSV only; no ROS node or motion')
    parser.add_argument('--profile',choices=['short','long'],default='short')
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'summary.json').unlink(missing_ok=True)
    if args.analyze_only:
        evaluate(load_raw(args.output),args.output)
        return
    rclpy.init()
    node = Experiment()
    node.profile = args.profile
    try:
        node.wait_ready()
        node.drive('warmup',3.)
        node.phases.clear()
        node.drive('stationary',4.)
        if args.profile == 'long':
            node.controller_origin = matrix(node.vo[-1]['pose'])
            node.navigate('approach_loop',(.8,0.))
            for lap in range(5):
                for index,goal in enumerate(((.8,.8),(-.8,.8),(-.8,-.8),(.8,-.8),(.8,0.))):
                    node.navigate(f'lap_{lap+1}_leg_{index+1}',goal)
                    node.drive(f'lap_{lap+1}_settle_{index+1}',.2)
                print(f'Lap {lap+1}/5 completed',flush=True)
            node.navigate('return_to_estimated_start',(0.,0.))
            node.drive('final_stationary',3.)
            save_raw(node,args.output)
            evaluate(node,args.output)
            return
        node.drive('straight',16.7,linear=.06)
        node.drive('settle_after_straight',1.)
        node.drive('turn_in_place',math.pi/2/.16,angular=.16)
        node.drive('settle_after_turn',1.)
        node.drive('mixed_forward',10.,linear=.05)
        node.drive('settle_before_arc',.8)
        node.drive('mixed_arc',math.pi/2/.16,linear=.05,angular=.16)
        node.drive('settle_after_arc',.8)
        node.drive('mixed_finish',12.,linear=.05)
        node.drive('final_stationary',3.)
        save_raw(node,args.output)
        evaluate(node,args.output)
    finally:
        for _ in range(5):
            node.send()
            rclpy.spin_once(node,timeout_sec=.02)
        save_raw(node,args.output)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
