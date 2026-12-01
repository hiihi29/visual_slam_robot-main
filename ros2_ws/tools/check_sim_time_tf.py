#!/usr/bin/env python3
"""Read-only simulation audit: clocks, frame names and one publisher per TF edge.

No motion commands. Used by launch tests or manually against a running simulation.
Use --ground-truth / --no-odom-tf to match explicit launch options under test.
"""
import argparse
from bisect import bisect_left
from collections import defaultdict
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage


def ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def tf_writer_sources(node):
    workspace = Path(__file__).resolve().parents[1]
    source = workspace/'tools/tf_source_audit'
    build = workspace/'build/tf_source_audit'
    # Build diagnostics, not a runtime dependency or a node in bringup.
    executable = os.environ.get('TF_SOURCE_AUDIT_EXECUTABLE')
    if not executable:
        for command in (['cmake', '-S', str(source), '-B', str(build)],
                        ['cmake', '--build', str(build), '--parallel', '2']):
            result = subprocess.run(command, capture_output=True, text=True, timeout=90)
            if result.returncode:
                raise RuntimeError(result.stdout+'\n'+result.stderr)
        executable = str(build/'check_tf_sources')
    with subprocess.Popen([executable], stdout=subprocess.PIPE,
                          stderr=subprocess.PIPE, text=True) as process:
        deadline = time.monotonic()+15
        # Keep consuming images/clock while the C++ probe observes RMW GIDs.
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
        if process.poll() is None:
            process.kill()
            raise TimeoutError('TF GID probe timed out')
        stdout, stderr = process.communicate()
        assert process.returncode == 0, stderr
    payload = stdout.split('TF_AUDIT_BEGIN\n', 1)[1].split('TF_AUDIT_END', 1)[0]
    sources = defaultdict(dict)
    for line in payload.splitlines():
        parent, child, identity, name = line.split('\t')
        sources[(parent, child)][identity] = name
    return sources


class Audit(Node):
    def __init__(self):
        super().__init__('sim_time_tf_audit', parameter_overrides=[rclpy.Parameter('use_sim_time', value=True)])
        self.clock_samples = []
        self.headers = defaultdict(list)
        self.camera = defaultdict(dict)
        self.seen_edges = set()
        self.dynamic_edges = set()
        self.wheel = self.ground = None
        static_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', lambda m: self.tf(m, '/tf'), qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self.tf(m, '/tf_static'), static_qos)
        for name, topic, message_type in [
                ('rgb', '/camera/color/image_raw', Image),
                ('depth', '/camera/aligned_depth_to_color/image_raw', Image),
                ('color_info', '/camera/color/camera_info', CameraInfo),
                ('depth_info', '/camera/aligned_depth_to_color/camera_info', CameraInfo)]:
            self.create_subscription(message_type, topic, lambda m, n=name: self.camera_cb(n, m), 30)
        self.create_subscription(Odometry, '/wheel/odometry', self.wheel_cb, 10)
        # Subscribing can create a graph topic even with no data publisher.
        # We check publisher count, not merely presence in ros2 topic list.
        self.create_subscription(Odometry, '/ground_truth/odometry', self.ground_cb, 10)

    def clock(self, message):
        self.clock_samples.append(ns(message.clock))

    def header(self, name, message):
        self.headers[name].append((ns(message.header.stamp), message.header.frame_id))

    def camera_cb(self, name, message):
        self.header(name, message)
        metadata = {'frame_id': message.header.frame_id,
                    'width': message.width, 'height': message.height}
        if isinstance(message, Image):
            metadata.update(encoding=message.encoding, step=message.step)
        else:
            metadata.update(k=list(message.k), p=list(message.p), r=list(message.r),
                            d=list(message.d), distortion_model=message.distortion_model,
                            binning=[message.binning_x, message.binning_y],
                            roi=[message.roi.x_offset, message.roi.y_offset,
                                 message.roi.width, message.roi.height, message.roi.do_rectify])
        self.camera[name][ns(message.header.stamp)] = metadata

    def camera_contract(self):
        names = ('rgb', 'depth', 'color_info', 'depth_info')
        for name in names:
            samples = self.headers[name]
            assert len(samples) >= 8, f'{name}: fewer than eight frames'
            stamps = [stamp for stamp, _ in samples]
            assert all(b > a for a, b in zip(stamps, stamps[1:])), f'{name}: repeated/backward timestamps'
            assert {frame for _, frame in samples} == {'camera_color_optical_frame'}, f'{name}: wrong optical frame'
        # Exclude only discovery/start and final partial frames. Missing frames
        # inside the common observation interval remain visible and fail the test.
        start = max(min(self.camera[name]) for name in names)
        stop = min(max(self.camera[name]) for name in names)
        stamps = {name: {t for t in self.camera[name] if start <= t <= stop} for name in names}
        common = set.intersection(*stamps.values())

        def nearest_skews(source, target):
            times = sorted(stamps[target])
            assert times and stamps[source], f'{source}/{target}: no overlapping observation interval'
            differences = []
            for stamp in sorted(stamps[source]):
                index = bisect_left(times, stamp)
                candidates = times[max(0, index-1):index+1]
                differences.append(min(abs(stamp-t) for t in candidates))
            return differences

        skews = nearest_skews('rgb', 'depth')
        color_info_skew = max(nearest_skews('rgb', 'color_info'))
        depth_info_skew = max(nearest_skews('depth', 'depth_info'))
        assert max(skews) == 0, f'RGB/depth timestamp skew: {max(skews)} ns'
        assert color_info_skew == 0, f'Color image/CameraInfo skew: {color_info_skew} ns'
        assert depth_info_skew == 0, f'Depth image/CameraInfo skew: {depth_info_skew} ns'
        assert len(common) >= 8, 'Fewer than eight exactly synchronized RGB/depth/CameraInfo sets'
        unmatched = {name: len(values-common) for name, values in stamps.items()}
        assert not any(unmatched.values()), f'Unmatched camera stamps inside observation interval: {unmatched}'
        for stamp in sorted(common):
            rgb, depth, color_info, depth_info = [self.camera[name][stamp] for name in names]
            dimensions = {(item['width'], item['height']) for item in (rgb, depth, color_info, depth_info)}
            assert len(dimensions) == 1 and min(next(iter(dimensions))) > 0, 'Image/CameraInfo dimensions differ'
            assert rgb['encoding'] == 'rgb8' and depth['encoding'] == '32FC1', 'Unexpected RGB/depth encoding'
            assert rgb['step'] >= rgb['width']*3 and depth['step'] >= depth['width']*4
            assert color_info == depth_info, 'Aligned depth calibration differs from color calibration'
            assert color_info['k'][0] > 0 and color_info['k'][4] > 0 and color_info['p'][0] > 0
        example = self.camera['color_info'][max(common)]
        return {'matched_rgbd_frames': len(common), 'observation_duration_sec': (stop-start)/1e9,
                'rgb_depth_max_skew_ns': max(skews), 'rgb_depth_mean_skew_ns': sum(skews)/len(skews),
                'color_image_info_max_skew_ns': color_info_skew,
                'depth_image_info_max_skew_ns': depth_info_skew,
                'unmatched_frames_in_common_interval': unmatched,
                'received_frames': {name: len(self.headers[name]) for name in names},
                'frame_id': example['frame_id'], 'width': example['width'], 'height': example['height'],
                'color_and_aligned_depth_calibration_equal': True, 'k': example['k'], 'p': example['p']}

    def wheel_cb(self, message):
        self.wheel = message
        self.header('wheel', message)

    def ground_cb(self, message):
        self.ground = message
        self.header('ground_truth', message)

    def tf(self, message, topic):
        for transform in message.transforms:
            edge = (transform.header.frame_id, transform.child_frame_id)
            self.seen_edges.add(edge)
            if topic == '/tf':
                self.dynamic_edges.add(edge)
                self.header('tf', transform)

    def parameters(self, names):
        clients, pending = [], {}
        for name in names:
            client = self.create_client(GetParameters, f'/{name}/get_parameters')
            clients.append(client)
            assert client.wait_for_service(timeout_sec=3), f'{name}: parameter service unavailable'
            pending[name] = client.call_async(GetParameters.Request(names=['use_sim_time']))
        end = time.monotonic()+8
        while not all(future.done() for future in pending.values()) and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)
        result = {}
        for name, future in pending.items():
            assert future.done(), f'{name}: get_parameters timed out'
            values = future.result().values
            assert values and values[0].type == 1 and values[0].bool_value, f'{name}: use_sim_time is not true'
            result[name] = True
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-truth', action='store_true')
    parser.add_argument('--no-odom-tf', action='store_true')
    parser.add_argument('--expect-rviz', action='store_true')
    parser.add_argument('--output', type=Path, default=Path('/data/results/tf/time_tf_audit.json'))
    args = parser.parse_args()
    rclpy.init()
    node = Audit()
    try:
        start = time.monotonic()
        deadline = start+40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            ready = (len(node.clock_samples) > 20 and
                     all(len(node.headers[name]) >= 8 for name in ('rgb','depth','color_info','depth_info')) and
                     node.wheel is not None and
                     len(node.seen_edges) >= 18 and (node.ground is not None or not args.ground_truth))
            if ready and time.monotonic()-start >= 5:
                break
        assert ready, 'Insufficient clock/image/TF data; check the running launch'
        names = node.get_node_names()
        expected = ['robot_state_publisher', 'gazebo_bridge', 'camera_bridge']
        if not args.no_odom_tf:
            expected.append('diff_drive_tf_bridge')
        else:
            assert 'diff_drive_tf_bridge' not in names
        if args.ground_truth:
            expected.append('ground_truth_bridge')
        else:
            assert 'ground_truth_bridge' not in names
        if args.expect_rviz:
            expected.append('rviz')
        for name in expected:
            assert names.count(name) == 1, f'Missing or duplicate node {name}'
        use_sim_time = node.parameters(expected)
        assert len(node.get_publishers_info_by_topic('/clock')) == 1
        assert len(node.get_publishers_info_by_topic('/joint_states')) == 1
        assert node.get_publishers_info_by_topic('/joint_states')[0].node_name == 'gazebo_bridge'
        assert len(node.get_publishers_info_by_topic('/ground_truth/odometry')) == int(args.ground_truth)
        assert node.wheel.header.frame_id == 'odom' and node.wheel.child_frame_id == 'base_footprint'
        if args.ground_truth:
            assert node.ground.header.frame_id == 'world'
        writer_sources = tf_writer_sources(node)
        end = time.monotonic()+.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        edges = {}
        assert set(writer_sources) == node.seen_edges, 'Python and RMW TF snapshots differ'
        for edge, source_ids in writer_sources.items():
            sources = set(source_ids.values())
            assert len(source_ids) == 1, f'Duplicate TF authority for {edge}: {sources}'
            assert all('/' not in frame and frame not in ('world', 'map') for frame in edge), f'Unexpected TF frame {edge}'
            expected_source = 'diff_drive_tf_bridge' if edge == ('odom', 'base_footprint') else 'robot_state_publisher'
            assert sources == {expected_source}, f'{edge} came from {sources}'
            edges[' -> '.join(edge)] = next(iter(sources))
        dynamic_edges = node.dynamic_edges
        expected_dynamic = {('base_link','left_wheel_link'), ('base_link','right_wheel_link')}
        if not args.no_odom_tf:
            expected_dynamic.add(('odom','base_footprint'))
        assert dynamic_edges == expected_dynamic, f'Unexpected dynamic TF edges: {dynamic_edges}'
        assert len(node.clock_samples) > 1 and node.clock_samples[-1] > node.clock_samples[0]
        latest_clock = node.clock_samples[-1]
        for name in ('rgb', 'depth', 'color_info', 'depth_info', 'wheel', 'tf'):
            assert node.headers[name]
            stamps = [value for value, _ in node.headers[name]]
            assert min(stamps) >= 0 and max(stamps) <= latest_clock+200_000_000, f'{name}: not simulation timestamps'
            assert latest_clock-max(stamps) < 2_000_000_000, f'{name}: stale data'
        report = {'status':'PASS', 'ground_truth_enabled':args.ground_truth,
                  'diff_drive_tf_enabled':not args.no_odom_tf, 'use_sim_time':use_sim_time,
                  'wheel_frames':[node.wheel.header.frame_id,node.wheel.child_frame_id],
                  'tf_authorities':edges, 'dynamic_tf_edges':sorted(' -> '.join(e) for e in dynamic_edges),
                  'tf_publisher_gids': {' -> '.join(edge): list(sources) for edge,sources in writer_sources.items()},
                  'camera_sync': node.camera_contract(),
                  'ground_truth_in_tf':False, 'clock_advanced_ns':node.clock_samples[-1]-node.clock_samples[0],
                  'header_frames':{name:sorted({frame for _,frame in values}) for name,values in node.headers.items()}}
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
