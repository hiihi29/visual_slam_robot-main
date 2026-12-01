#!/usr/bin/env python3
"""Inspect installed Humble RTAB-Map nodes without Gazebo or live sensor input.

Starts each node separately in a private namespace/domain, reads parameter
services and DDS endpoints, then stops it. TF output is disabled and the SLAM
database is temporary. Does not create mapping launch/configuration files.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.node import Node


def command(args):
    return subprocess.run(args,check=True,capture_output=True,text=True,timeout=40).stdout


def call(node, service_type, path, request):
    client = node.create_client(service_type,path)
    try:
        assert client.wait_for_service(timeout_sec=30), f'Service unavailable: {path}'
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node,future,timeout_sec=15)
        assert future.done() and future.result() is not None, f'Service timed out: {path}'
        return future.result()
    finally:
        node.destroy_client(client)


def parameter(value):
    fields = {1:('bool','bool_value'),2:('integer','integer_value'),3:('double','double_value'),
              4:('string','string_value'),5:('byte_array','byte_array_value'),
              6:('bool_array','bool_array_value'),7:('integer_array','integer_array_value'),
              8:('double_array','double_array_value'),9:('string_array','string_array_value')}
    if value.type not in fields:
        return {'type':'not_set','value':None}
    kind,field = fields[value.type]
    result = getattr(value,field)
    if value.type >= 5:
        result = list(result)
    return {'type':kind,'value':result}


def inspect(node, package, executable, output, temporary):
    namespace = '/rtabmap_preparation'
    base = namespace+'/'+executable
    camera_remaps = {
        'rgb/image':namespace+'/camera/color/image_raw',
        'depth/image':namespace+'/camera/aligned_depth_to_color/image_raw',
        'rgb/camera_info':namespace+'/camera/color/camera_info'}
    remaps = {**camera_remaps,'odom':namespace+'/vo/odom',
              'odom_info':namespace+'/vo/odom_info'}
    args = [str(Path(get_package_prefix(package))/'lib'/package/executable),
            '--ros-args','--log-level','warn','-r','__ns:='+namespace,
            '-r','__node:='+executable,'-p','use_sim_time:=true','-p','publish_tf:=false',
            '-p','frame_id:=base_footprint']
    if executable == 'rtabmap':
        args.extend(['-p','database_path:='+str(temporary/'probe.db'),
                     '-p','subscribe_depth:=true'])
    else:
        args.extend(['-p','odom_frame_id:=odom'])
    for source,target in remaps.items():
        args.extend(['-r',source+':='+target])
    with (output/f'{executable}.log').open('w') as log:
        process = subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT)
        try:
            names = sorted(call(node,ListParameters,base+'/list_parameters',
                                ListParameters.Request(depth=0)).result.names)
            values = call(node,GetParameters,base+'/get_parameters',
                          GetParameters.Request(names=names)).values
            parameters = {name:parameter(value) for name,value in zip(names,values)}
            for key in ('frame_id','publish_tf','use_sim_time','odom_frame_id'):
                assert key in parameters, f'{executable}: missing {key}'
            assert parameters['frame_id']['value'] == 'base_footprint'
            assert parameters['publish_tf']['value'] is False
            assert parameters['use_sim_time']['value'] is True
            # Allow discovery to catch up after parameter services become ready.
            deadline = time.monotonic()+10
            while time.monotonic() < deadline:
                subscriptions = dict(node.get_subscriber_names_and_types_by_node(executable,namespace))
                publishers = dict(node.get_publisher_names_and_types_by_node(executable,namespace))
                if all(target in subscriptions for target in camera_remaps.values()):
                    break
                rclpy.spin_once(node,timeout_sec=.1)
            for target in camera_remaps.values():
                assert target in subscriptions, f'{executable}: remap not subscribed: {target}'
            odom = namespace+'/vo/odom'
            assert odom in (publishers if executable == 'rgbd_odometry' else subscriptions)
            assert process.poll() is None, f'{executable} exited prematurely'
            snapshot = {'package':package,'executable':executable,
                        'probe_overrides':{'use_sim_time':True,'frame_id':'base_footprint',
                                           'publish_tf':False,'isolated_camera_topics':True},
                        'parameters':parameters,'subscriptions':subscriptions,'publishers':publishers,
                        'verified_remaps':remaps}
            (output/f'{executable}.parameters.json').write_text(json.dumps(snapshot,indent=2)+'\n')
            print(f'{package}/{executable}: {len(parameters)} parameters; camera and odom remaps PASS',flush=True)
            return snapshot
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path('/data/results/rtabmap_environment'))
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'environment_check.json').unlink(missing_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(190+os.getpid()%20)
    versions = command(['dpkg-query','-W','-f=${Package}\t${Version}\n','ros-humble-rtabmap*'])
    (args.output/'package_versions.txt').write_text(versions)
    share = Path(get_package_share_directory('rtabmap_launch'))
    launch = share/'launch/rtabmap.launch.py'
    (args.output/'installed_rtabmap.launch.py').write_text(launch.read_text())
    launch_args = command(['ros2','launch','rtabmap_launch','rtabmap.launch.py','--show-args'])
    (args.output/'launch_arguments.txt').write_text(launch_args)
    rclpy.init()
    node = Node('rtabmap_environment_inspector')
    try:
        with tempfile.TemporaryDirectory(prefix='rtabmap_inspect_') as temporary:
            odom = inspect(node,'rtabmap_odom','rgbd_odometry',args.output,Path(temporary))
            slam = inspect(node,'rtabmap_slam','rtabmap',args.output,Path(temporary))
        report = {'status':'PASS','checked_at_utc':datetime.now(timezone.utc).isoformat(),
                  'ros_distro':os.environ.get('ROS_DISTRO'),'package_versions':versions.splitlines(),
                  'parameter_counts':{'rgbd_odometry':len(odom['parameters']),'rtabmap':len(slam['parameters'])},
                  'installed_launch_sha256':hashlib.sha256(launch.read_bytes()).hexdigest(),
                  'isolated_probe_only':True,'live_camera_used':False,'vo_tracking_tested':False,
                  'mapping_tested':False,'launch_arguments_file':'launch_arguments.txt'}
        (args.output/'environment_check.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
