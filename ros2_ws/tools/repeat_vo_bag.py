#!/usr/bin/env python3
"""Controlled full-bag repetitions with fresh VO, identical parameters and pixels.

Only images/CameraInfo are played. Static TF is preloaded once from the bag;
ground truth and the original VO are used offline, never published as inputs.
"""
import argparse
from bisect import bisect_right
from collections import defaultdict
from datetime import datetime,timezone
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import Image,CameraInfo
from tf2_msgs.msg import TFMessage
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

import evaluate_vo_motion as metrics

CAMERA = ['/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw',
          '/camera/color/camera_info','/camera/aligned_depth_to_color/camera_info']


def stop(process):
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL);process.wait()


def references(bag):
    reader=rosbag2_py.SequentialCompressionReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static','/ground_truth/odometry']))
    transforms,ground={},[]
    while reader.has_next():
        topic,data,_=reader.read_next()
        if topic=='/tf_static':
            for t in deserialize_message(data,TFMessage).transforms:
                transforms[(t.header.frame_id,t.child_frame_id)]=t
        else:
            m=deserialize_message(data,Odometry)
            ground.append({'stamp':metrics.stamp(m),'pose':metrics.pose(m),
                           'frame_id':m.header.frame_id,'child_frame_id':m.child_frame_id})
    del reader
    assert transforms and ground
    return list(transforms.values()),ground


class Observer(Node):
    def __init__(self,transforms,ground,phases):
        super().__init__('repeat_observer',parameter_overrides=[rclpy.Parameter('use_sim_time',value=True)])
        self.sim=None;self.vo=[];self.info=[];self.images=[];self.commands=[]
        self.ground=ground;self.phases=phases;self.profile='short'
        self.inputs=defaultdict(dict);self.ground_messages=0;self.dynamic_edges=set()
        self.static=StaticTransformBroadcaster(self);self.static.sendTransform(transforms)
        self.create_subscription(Clock,'/clock',lambda m:metrics.Experiment.clock(self,m),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/repeat/odom',lambda m:metrics.Experiment.vo_cb(self,m),50)
        self.create_subscription(OdomInfo,'/repeat/odom_info',lambda m:metrics.Experiment.info_cb(self,m),50)
        self.create_subscription(Odometry,'/ground_truth/odometry',self.unexpected_ground,10)
        self.create_subscription(TFMessage,'/tf',self.tf,30)
        for topic in CAMERA:
            kind=CameraInfo if topic.endswith('camera_info') else Image
            self.create_subscription(kind,topic,lambda m,t=topic:self.camera(t,m),30)

    def unexpected_ground(self,message):
        self.ground_messages+=1

    def tf(self,message):
        self.dynamic_edges.update((t.header.frame_id,t.child_frame_id) for t in message.transforms)

    def camera(self,topic,message):
        key=round(metrics.stamp(message)*1e9)
        if isinstance(message,Image):
            digest=hashlib.sha256(memoryview(message.data)).hexdigest()
        else:
            digest=hashlib.sha256(json.dumps([list(message.k),list(message.p),list(message.d),
                                               list(message.r),message.distortion_model]).encode()).hexdigest()
        self.inputs[topic][key]={'sha256':digest,'frame_id':message.header.frame_id,
                                 'width':message.width,'height':message.height}
        if topic==CAMERA[0]:self.images.append(metrics.stamp(message))

    def wait_vo_ready(self):
        client=self.create_client(GetParameters,'/repeat/rgbd_odometry/get_parameters')
        try:
            assert client.wait_for_service(timeout_sec=20),'VO parameters unavailable'
            f=client.call_async(GetParameters.Request(names=['use_sim_time','frame_id','odom_frame_id','publish_tf','approx_sync']))
            rclpy.spin_until_future_complete(self,f,timeout_sec=10)
            assert f.done()
            v=f.result().values
            assert v[0].bool_value and v[1].string_value=='base_footprint' and v[2].string_value=='odom'
            assert v[3].bool_value and not v[4].bool_value
            for _ in range(20):rclpy.spin_once(self,timeout_sec=.025)
            subscriptions=dict(self.get_subscriber_names_and_types_by_node('rgbd_odometry','/repeat'))
            assert set(CAMERA[:3])<=subscriptions.keys()
        finally:self.destroy_client(client)


def event_metrics(node):
    begin,end=node.phases[0]['start'],node.phases[-1]['end']
    ground=sorted(node.ground,key=lambda r:r['stamp']);times=[r['stamp'] for r in ground]
    stamps,poses,truth=[],[],[]
    for row in node.vo:
        if not row['valid'] or not begin<=row['stamp']<=end:continue
        index=bisect_right(times,row['stamp'])
        if not 0<index<len(ground):continue
        a,b=ground[index-1],ground[index]
        fraction=(row['stamp']-a['stamp'])/(b['stamp']-a['stamp'])
        stamps.append(row['stamp']);poses.append(metrics.matrix(row['pose']))
        truth.append(metrics.matrix(metrics.interpolate(a['pose'],b['pose'],fraction)))
    stamps=np.asarray(stamps);poses=np.asarray(poses);truth=np.asarray(truth)
    assert len(stamps)>100
    alignment=truth[0]@np.linalg.inv(poses[0]);aligned=alignment@poses
    residual=aligned[:,:3,3]-truth[:,:3,3]
    steps=np.diff(residual,axis=0);sizes=np.linalg.norm(steps,axis=1)
    events=[]
    for i,value in enumerate(sizes):
        if value>=.03:
            t=float(stamps[i+1])
            phase=next((p['name'] for p in node.phases if p['start']<=t<=p['end']),None)
            events.append({'sim_stamp':t,'plot_elapsed_s':t-begin,'spurious_step_m':float(value),
                           'delta_xyz_m':steps[i].tolist(),'dt_s':float(stamps[i+1]-stamps[i]),'phase':phase})
    def window(center):
        ids=np.flatnonzero(abs(stamps[1:]-center)<=.5)
        if not len(ids):return None
        i=int(ids[np.argmax(sizes[ids])])
        closest=int(np.argmin(abs(stamps[1:]-center)))
        return {'center_sim_stamp':center,'peak_sim_stamp':float(stamps[i+1]),
                'peak_plot_elapsed_s':float(stamps[i+1]-begin),'peak_step_m':float(sizes[i]),
                'delta_xyz_m':steps[i].tolist(),
                'nearest_center_vo_stamp':float(stamps[closest+1]),
                'has_exact_center_vo_stamp':bool(abs(stamps[closest+1]-center)<1e-6),
                'exact_center_step_m':float(sizes[closest]) if abs(stamps[closest+1]-center)<1e-6 else None}
    return {'events_over_3cm':events,'window_sim_46_5':window(46.5),
            'window_plot_46_5':window(begin+46.5),'max_spurious_step_m':float(sizes.max()),
            'vo_processed_stamps_ns':[round(r['stamp']*1e9) for r in node.vo],
            'input_sha256':hashlib.sha256(json.dumps(node.inputs,sort_keys=True).encode()).hexdigest() if hasattr(node,'inputs') else None,
            'input_counts':{topic:len(rows) for topic,rows in getattr(node,'inputs',{}).items()}},(stamps,aligned,truth,residual,steps,sizes)


def trial(index,args,output,transforms,ground,phases):
    directory=output/f'run_{index:02d}';directory.mkdir()
    env=os.environ.copy();env['ROS_DOMAIN_ID']=str(130+index)
    rclpy.init(domain_id=int(env['ROS_DOMAIN_ID']))
    node=Observer(transforms,ground,phases)
    config=output/'rgbd_odometry.yaml'
    binary=Path(get_package_prefix('rtabmap_odom'))/'lib/rtabmap_odom/rgbd_odometry'
    command=[str(binary),'--ros-args','-r','__node:=rgbd_odometry','-r','__ns:=/repeat',
             '--params-file',str(config),'-r','rgb/image:='+CAMERA[0],'-r','depth/image:='+CAMERA[1],
             '-r','rgb/camera_info:='+CAMERA[2],'-r','odom:=/repeat/odom','-r','odom_info:=/repeat/odom_info']
    vo=player=None
    try:
        with (directory/'vo.log').open('w') as vo_log,(directory/'player.log').open('w') as player_log:
            vo=subprocess.Popen(command,env=env,stdout=vo_log,stderr=subprocess.STDOUT,start_new_session=True)
            node.wait_vo_ready()
            player=subprocess.Popen(['ros2','bag','play',str(args.bag),'--clock','100','--rate','1',
                '--delay','2','--disable-keyboard-controls','--wait-for-all-acked','5000',
                '--topics',*CAMERA],env=env,stdout=player_log,stderr=subprocess.STDOUT,start_new_session=True)
            deadline=time.monotonic()+140
            while player.poll() is None:
                rclpy.spin_once(node,timeout_sec=.01)
                assert time.monotonic()<deadline,'Playback timed out'
                assert vo.poll() is None,'VO exited unexpectedly'
            assert player.returncode==0,'Player failed'
            drain=time.monotonic()+1
            while time.monotonic()<drain:rclpy.spin_once(node,timeout_sec=.02)
            assert node.ground_messages==0 and node.dynamic_edges=={('odom','base_footprint')}
            metrics.save_raw(node,directory)
            (directory/'input_frames.json').write_text(json.dumps(node.inputs,sort_keys=True)+'\n')
            with (directory/'analysis.log').open('w') as stream:
                import contextlib
                try:
                    with contextlib.redirect_stdout(stream):metrics.evaluate(node,directory)
                except AssertionError:
                    assert (directory/'summary.json').exists()  # Quality FAIL is a valid study outcome.
            report,arrays=event_metrics(node)
            report.update(run=index,quality_status=json.loads((directory/'summary.json').read_text())['status'],
                          dropped_frame_log_lines=sum('Dropping image/scan' in line for line in (directory/'vo.log').read_text().splitlines()))
            (directory/'events.json').write_text(json.dumps(report,indent=2)+'\n')
            print(f'Run {index}: '+json.dumps({k:report[k] for k in ['quality_status','max_spurious_step_m','window_sim_46_5','dropped_frame_log_lines']}),flush=True)
            return report,arrays
    finally:
        stop(player);stop(vo);node.destroy_node();rclpy.shutdown()


def compare(args,output,reports,arrays,ground,phases):
    original=metrics.load_raw(args.reference);original.ground=ground
    baseline,base=event_metrics(original)
    (output/'original_events.json').write_text(json.dumps(baseline,indent=2)+'\n')
    begin=phases[0]['start']
    fig,axes=plt.subplots(2,2,figsize=(15,10))
    for label,data,color in [('Original live',base,'#777777')]+[(f'Run {i+1}',a,None) for i,a in enumerate(arrays)]:
        t,aligned,true,residual,steps,sizes=data
        kwargs={'label':label,'alpha':.85,'linewidth':1.2}
        if color:kwargs['color']=color
        axes[0,0].plot(t-begin,np.linalg.norm(residual,axis=1)*100,**kwargs)
        axes[0,1].plot(t[1:]-begin,sizes*100,**kwargs)
        axes[1,0].plot(t-begin,residual[:,2]*100,**kwargs)
        mask=abs(t[1:]-46.5)<=1
        axes[1,1].plot(t[1:][mask],sizes[mask]*100,'.-',**kwargs)
    axes[0,0].set(title='Position error; initial-pose alignment only',ylabel='Error (cm)')
    axes[0,1].set(title='Spurious body step = VO step minus GT step',ylabel='Step error (cm)')
    axes[1,0].set(title='Vertical position residual',ylabel='Z error (cm)')
    axes[1,1].set(title='Focus: simulation header stamp 46.5 s',xlabel='Simulation stamp (s)',ylabel='Step error (cm)')
    for ax in (axes[0,0],axes[0,1],axes[1,0]):
        ax.set_xlabel(f'Elapsed from original evaluation start {begin:.3f} s')
        ax.axvline(46.5-begin,color='black',linestyle='--',alpha=.4)
    axes[1,1].axvline(46.5,color='black',linestyle='--',alpha=.4)
    for ax in axes.flat:ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=8)
    fig.suptitle('Five fresh-VO replays of the same FAIL bag; original live initialization differs')
    fig.tight_layout();fig.savefig(output/'replay_comparison.png',dpi=160);plt.close(fig)
    common=set.intersection(*(set(r['vo_processed_stamps_ns']) for r in reports))
    common=sorted(stamp for stamp in common if phases[0]['start']*1e9<=stamp<=phases[-1]['end']*1e9)
    positions=[]
    for data in arrays:
        stamps,aligned,*_=data
        lookup={round(t*1e9):pose[:3,3] for t,pose in zip(stamps,aligned)}
        positions.append(np.array([lookup[t] for t in common]))
    spread=np.linalg.norm(np.asarray(positions)-np.mean(positions,axis=0),axis=2)
    summary={'runs':len(reports),'config_sha256':hashlib.sha256((args.reference/'configuration/rgbd_odometry.yaml').read_bytes()).hexdigest(),
             'same_delivered_input_hashes':len({r['input_sha256'] for r in reports})==1,
             'same_vo_processed_stamp_sets':all(reports[0]['vo_processed_stamps_ns']==r['vo_processed_stamps_ns'] for r in reports[1:]),
             'common_evaluated_vo_frames':len(common),'max_position_distance_from_run_mean_m':float(spread.max()),
             'target_time_interpretation':{'sim_stamp':46.5,'elapsed_on_original_plot':46.5-begin,
                                         'if_plot_elapsed_is_46_5_sim_stamp':begin+46.5},
             'original_window':baseline['window_sim_46_5'],
             'replay_windows':[r['window_sim_46_5'] for r in reports],
             'run_quality_statuses':[r['quality_status'] for r in reports],
             'startup_caveat':'Bag begins after live VO preflight; fresh replays share startup with each other, not the unrecorded live VO history.',
             'causality_caveat':'Repeatable errors can be input/geometry/configuration/implementation related. Changed events can be scheduling, dropped frames or algorithm randomness; this study alone cannot assign cause.'}
    summary['max_pairwise_position_difference_m']=max(
        float(np.linalg.norm(a-b,axis=1).max()) for i,a in enumerate(positions) for b in positions[i+1:])
    summary['same_evaluation_vo_stamp_sets']=all(
        {t for t in r['vo_processed_stamps_ns'] if begin*1e9<=t<=phases[-1]['end']*1e9}==
        {t for t in reports[0]['vo_processed_stamps_ns'] if begin*1e9<=t<=phases[-1]['end']*1e9}
        for r in reports[1:])
    summary['drop_warning_stamps_by_run']=[
        [float(t) for t in re.findall(r'Dropping image/scan data with stamp ([0-9.]+)',
                                     (output/f'run_{i+1:02d}'/'vo.log').read_text())]
        for i in range(len(reports))]
    summary['coverage_by_run']=[]
    for i,r in enumerate(reports):
        directory=output/f'run_{i+1:02d}'
        inputs=json.loads((directory/'input_frames.json').read_text())
        expected=set.intersection(*(set(map(int,inputs[topic])) for topic in CAMERA[:3]))
        expected={t for t in expected if begin*1e9<=t<=phases[-1]['end']*1e9}
        observed=set(r['vo_processed_stamps_ns'])
        summary['coverage_by_run'].append({
            'input_stamps_without_vo_output_s':[t/1e9 for t in sorted(expected-observed)],
            'native_odometry_update_log_lines':(directory/'vo.log').read_text().count('Odom: quality=')})
    shared_events=set.intersection(*({round(e['sim_stamp']*1e9) for e in r['events_over_3cm']} for r in reports))
    repeated=[]
    for stamp in sorted(shared_events):
        values=[next(e for e in r['events_over_3cm'] if round(e['sim_stamp']*1e9)==stamp) for r in reports]
        repeated.append({'sim_stamp':stamp/1e9,'plot_elapsed_s':stamp/1e9-begin,
                         'step_m_min':min(e['spurious_step_m'] for e in values),
                         'step_m_max':max(e['spurious_step_m'] for e in values),'phase':values[0]['phase']})
    summary['largest_events_repeated_in_all_runs']=sorted(repeated,key=lambda e:e['step_m_max'],reverse=True)[:10]
    summary['windows_at_plot_elapsed_46_5']=[r['window_plot_46_5'] for r in reports]
    for key in ('window_sim_46_5','window_plot_46_5'):
        windows=[r[key] for r in reports]
        summary[key+'_aggregate']={
            'runs_with_peak_at_least_3cm':sum(w['peak_step_m']>=.03 for w in windows),
            'peak_times_range_s':[min(w['peak_sim_stamp'] for w in windows),max(w['peak_sim_stamp'] for w in windows)],
            'peak_amplitude_range_m':[min(w['peak_step_m'] for w in windows),max(w['peak_step_m'] for w in windows)]}
    summary['execution_source_sha256']=hashlib.sha256((output/'repeat_vo_bag_source.py').read_bytes()).hexdigest()
    summary['analysis_source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    (output/'analysis_repeat_source.py').write_bytes(Path(__file__).read_bytes())
    (output/'study_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag',type=Path,default=Path('/data/bags/vo_short_20261127T112133Z'))
    parser.add_argument('--reference',type=Path,default=Path('/data/results/vo_short_20261127T112133Z'))
    parser.add_argument('--runs',type=int,default=5)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--analyze-only',action='store_true')
    args=parser.parse_args()
    assert 5<=args.runs<=10
    output=args.output or Path('/data/results')/('vo_repeat_fail_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ'))
    if args.analyze_only:
        assert args.output is not None,'Provide the completed study directory'
        reports,arrays=[],[]
        for index in range(1,args.runs+1):
            directory=output/f'run_{index:02d}'
            node=metrics.load_raw(directory)
            values=json.loads((directory/'input_frames.json').read_text())
            node.inputs={topic:{int(stamp):row for stamp,row in frames.items()} for topic,frames in values.items()}
            report,array=event_metrics(node)
            report.update(run=index,quality_status=json.loads((directory/'summary.json').read_text())['status'])
            (directory/'events.json').write_text(json.dumps(report,indent=2)+'\n')
            reports.append(report);arrays.append(array)
        compare(args,output,reports,arrays,node.ground,node.phases)
        return
    output.mkdir(parents=True,exist_ok=False)
    print('Study:',output,flush=True)
    shutil.copy2(args.reference/'configuration/rgbd_odometry.yaml',output/'rgbd_odometry.yaml')
    shutil.copy2(Path(__file__),output/'repeat_vo_bag_source.py')
    transforms,ground=references(args.bag)
    phases=json.loads((args.reference/'phases.json').read_text())
    reports,arrays=[],[]
    for index in range(1,args.runs+1):
        report,array=trial(index,args,output,transforms,ground,phases)
        reports.append(report);arrays.append(array)
    compare(args,output,reports,arrays,ground,phases)


if __name__=='__main__':main()
