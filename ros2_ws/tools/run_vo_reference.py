#!/usr/bin/env python3
"""Run one isolated, recorded VO experiment in the existing container.

Explicit manual tool; operational bringup never invokes it. No live robot,
RTAB-Map, wheel feedback, ground-truth control or database is used.
"""
import argparse
from datetime import datetime,timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
import rclpy

TOPICS = ['/camera/color/image_raw','/camera/aligned_depth_to_color/image_raw',
          '/camera/color/camera_info','/camera/aligned_depth_to_color/camera_info',
          '/clock','/tf','/tf_static','/vo/odom','/vo/odom_info',
          '/ground_truth/odometry','/cmd_vel']


def stop(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=60)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid,signal.SIGKILL)
        process.wait()
        raise RuntimeError('Process did not shut down and flush cleanly')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',choices=['short','long'],default='short')
    args = parser.parse_args()
    workspace = Path(__file__).resolve().parents[1]
    identity = 'vo_'+args.profile+'_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    output,bag = Path('/data/results')/identity,Path('/data/bags')/identity
    output.mkdir(parents=True,exist_ok=False)
    assert not bag.exists()
    print('Results:',output,'\nBag:',bag,flush=True)
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(110+os.getpid()%10),IGN_PARTITION=identity)
    helper = workspace/'build/robot_bringup/tf_source_audit/check_tf_sources'
    if helper.exists():env['TF_SOURCE_AUDIT_EXECUTABLE']=str(helper)
    share = Path(get_package_share_directory('robot_slam'))
    snapshots = output/'configuration';snapshots.mkdir()
    for name in ('rgbd_odometry.yaml','rtabmap.yaml'):
        shutil.copy2(share/'config'/name,snapshots/name)
    for name in ('evaluate_vo_motion.py','run_vo_reference.py','check_sim_time_tf.py'):
        shutil.copy2(workspace/'tools'/name,snapshots/name)
    versions = subprocess.run(['dpkg-query','-W','-f=${Package}\t${Version}\n','ros-humble-rtabmap*',
                               'ros-humble-rosbag2*'],capture_output=True,text=True,check=True).stdout
    (snapshots/'package_versions.txt').write_text(versions)
    qos = output/'record_qos.yaml'
    qos.write_text('/tf_static:\n  reliability: reliable\n  durability: transient_local\n  history: keep_last\n  depth: 100\n')
    record = ['ros2','bag','record','--use-sim-time','--compression-mode','message',
              '--compression-format','zstd','--compression-threads','2',
              '--compression-queue-size','1000','--max-cache-size','67108864',
              '--max-bag-size','536870912','--qos-profile-overrides-path',str(qos),
              '--node-name','vo_reference_recorder','-o',str(bag),*TOPICS]
    manifest = {'identity':identity,'profile':args.profile,'bag_path':str(bag),
                'gui':False,'rviz':False,'ground_truth_input_to_vo':False,
                'ground_truth_input_to_controller':False,'record_command':record,
                'config_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in snapshots.iterdir()},
                'status':'RUNNING'}
    manifest_path = output/'run_manifest.json'
    manifest_path.write_text(json.dumps(manifest,indent=2)+'\n')
    launch = recorder = None
    try:
        with (output/'launch.log').open('w') as launch_log, (output/'record.log').open('w') as record_log:
            launch = subprocess.Popen(['ros2','launch','robot_bringup','sim_mapping.launch.py',
                'mode:=vo','gui:=false','rviz:=false'],env=env,stdout=launch_log,
                stderr=subprocess.STDOUT,start_new_session=True)
            with (output/'preflight.log').open('w') as log:
                subprocess.run([sys.executable,str(workspace/'tools/check_sim_time_tf.py'),
                    '--mode','vo','--ground-truth','--output',str(output/'tf_preflight.json')],
                    env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=120)
            recorder = subprocess.Popen(record,env=env,stdout=record_log,
                                        stderr=subprocess.STDOUT,start_new_session=True)
            # Confirm recorder discovery before any commanded motion. Clock is
            # already running, so transient-local TF is recorded after startup.
            rclpy.init(domain_id=int(env['ROS_DOMAIN_ID']))
            probe = rclpy.create_node('reference_recorder_readiness')
            try:
                deadline = time.monotonic()+20
                while time.monotonic()<deadline:
                    rclpy.spin_once(probe,timeout_sec=.05)
                    ready = all(any(i.node_name=='vo_reference_recorder'
                                    for i in probe.get_subscriptions_info_by_topic(topic))
                                for topic in TOPICS if topic != '/cmd_vel')
                    if ready:break
                assert ready and recorder.poll() is None,'Recorder subscriptions not ready'
            finally:
                probe.destroy_node();rclpy.shutdown()
            with (output/'experiment.log').open('w') as log:
                result = subprocess.run([sys.executable,'-u',str(workspace/'tools/evaluate_vo_motion.py'),
                    '--profile',args.profile,'--output',str(output)],env=env,
                    stdout=log,stderr=subprocess.STDOUT,timeout=1400 if args.profile=='long' else 300)
            stop(recorder)
            assert recorder.returncode in (0,-signal.SIGINT),'Recorder failed to flush'
            info = subprocess.run(['ros2','bag','info',str(bag)],env=env,capture_output=True,text=True,check=True)
            (output/'bag_info.txt').write_text(info.stdout)
            manifest['experiment_exit_code']=result.returncode
            manifest['recorder_exit_code']=recorder.returncode
            manifest['status']=json.loads((output/'summary.json').read_text())['status'] if (output/'summary.json').exists() else 'FAIL'
            manifest['bag_metadata_exists']=(bag/'metadata.yaml').exists()
            print('Experiment:',manifest['status'],flush=True)
            print((output/'experiment.log').read_text()[-2400:],flush=True)
    except Exception as error:
        manifest.update(status='FAIL',error=repr(error))
        raise
    finally:
        try:
            stop(recorder)
        finally:
            stop(launch)
            manifest_path.write_text(json.dumps(manifest,indent=2)+'\n')
    raise SystemExit(0 if manifest['status']=='PASS' else 1)


if __name__ == '__main__':
    main()
