#!/usr/bin/env python3
"""Manual RGB-D acceptance check. Requires ground_truth:=true, fresh spawn,
default target and no teleop. Ground truth is used for evaluation only.

Checks registration, calibration, optical TF and exact simulation timestamps;
then drives forward 0.10 m and checks the measured target distance decreases.
This script is never started by bringup. It always sends zero Twist on exit.
"""
from collections import OrderedDict, deque
import argparse
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener


def stamp(message):
    return message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def matrix(transform):
    result = np.eye(4)
    result[:3, :3] = rotation(transform.rotation)
    result[:3, 3] = [transform.translation.x, transform.translation.y, transform.translation.z]
    return result


class Probe(Node):
    def __init__(self):
        super().__init__('rgbd_acceptance_check', parameter_overrides=[rclpy.Parameter('use_sim_time', value=True)])
        self.data = {name: OrderedDict() for name in ('rgb', 'depth', 'info', 'depth_info')}
        self.pairs = deque(maxlen=24)
        self.sim_time = None
        self.ground = None
        self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/odometry', self.ground_cb, 10)
        for name, topic, kind in [
            ('rgb', '/camera/color/image_raw', Image),
            ('depth', '/camera/aligned_depth_to_color/image_raw', Image),
            ('info', '/camera/color/camera_info', CameraInfo),
            ('depth_info', '/camera/aligned_depth_to_color/camera_info', CameraInfo),
        ]:
            self.create_subscription(kind, topic, lambda m, n=name: self.image_cb(n, m), qos_profile_sensor_data)
        self.command = self.create_publisher(Twist, '/cmd_vel', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def clock(self, message):
        self.sim_time = message.clock.sec+message.clock.nanosec*1e-9

    def ground_cb(self, message):
        self.ground = message

    def image_cb(self, name, message):
        key = stamp(message)
        values = self.data[name]
        values[key] = message
        while len(values) > 24:
            values.popitem(last=False)
        if all(key in values for values in self.data.values()):
            self.pairs.append(tuple(self.data[n][key] for n in ('rgb', 'depth', 'info', 'depth_info')))
            for values in self.data.values():
                del values[key]

    def wait_for(self, predicate, seconds=120):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.05)
            if predicate():
                return
        raise RuntimeError(f'Timed out waiting for RGB-D; matched pairs={len(self.pairs)}, '
                           f'unmatched counts={[(k,len(v)) for k,v in self.data.items()]}')

    def drive(self, seconds, speed=0.):
        start = self.sim_time
        end = time.monotonic()+120
        command = Twist()
        command.linear.x = speed
        last_publish = 0.
        while self.sim_time-start < seconds:
            now = time.monotonic()
            if now > end:
                raise RuntimeError('Simulation clock stalled or rendering too slow')
            if now-last_publish > .04:
                self.command.publish(command)
                last_publish = now
            rclpy.spin_once(self, timeout_sec=.01)

    def fresh_pair(self):
        minimum = int(self.sim_time*1e9)
        self.wait_for(lambda: self.pairs and stamp(self.pairs[-1][0]) > minimum)
        return self.pairs[-1]


def arrays(pair):
    rgb, depth, info, depth_info = pair
    assert rgb.encoding == 'rgb8', rgb.encoding
    assert depth.encoding == '32FC1', depth.encoding
    assert (rgb.width, rgb.height) == (depth.width, depth.height) == (info.width, info.height) == (depth_info.width, depth_info.height)
    assert all(m.header.frame_id == 'camera_color_optical_frame' for m in pair)
    assert len({stamp(m) for m in pair}) == 1, 'RGB, depth and calibration stamps differ'
    np.testing.assert_allclose(info.k, depth_info.k, atol=1e-9)
    np.testing.assert_allclose(info.p, depth_info.p, atol=1e-9)
    assert info.k[0] > 0 and info.k[4] > 0
    rgb_array = np.frombuffer(rgb.data, dtype=np.uint8).reshape(rgb.height, rgb.step)[:, :rgb.width*3].reshape(rgb.height, rgb.width, 3)
    dtype = '>f4' if depth.is_bigendian else '<f4'
    depth_array = np.frombuffer(depth.data, dtype=dtype).reshape(depth.height, depth.step//4)[:, :depth.width]
    return rgb_array.copy(), depth_array.copy(), np.array(info.k).reshape(3, 3)


def inspect_target(pair, output, label):
    rgb, depth, calibration = arrays(pair)
    np.savez_compressed(output/f'{label}.npz', rgb=rgb, depth_m=depth, k=calibration)
    red, green, blue = (rgb[:, :, k].astype(float) for k in range(3))
    border = ((red > 75) & (blue > 65) & (green < red*.60) & (green < blue*.60)).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(border, 8)
    assert count > 1, 'Magenta target border is not visible'
    component = 1+int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, width, height, area = map(int, stats[component])
    assert area > 200 and width > 60 and height > 60, f'Target border too small: {stats[component]}'
    z = depth[labels == component]
    z = z[np.isfinite(z) & (z > .15)]
    assert len(z) > area*.8, 'Insufficient valid depth on target border'
    median = float(np.median(z))
    mask = (np.isfinite(depth) & (np.abs(depth-median) < .015)).astype(np.uint8)
    _, depth_labels, depth_stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    index = depth_labels[y+height//2, x+width//2]
    assert index != 0, 'Depth does not cover target center'
    dx, dy, dw, dh, _ = map(int, depth_stats[index])
    errors = [abs(x-dx), abs(y-dy), abs(x+width-dx-dw), abs(y+height-dy-dh)]
    contrast = float(cv2.cvtColor(rgb[y:y+height, x:x+width], cv2.COLOR_RGB2GRAY).std())
    assert contrast > 25, f'Pattern has insufficient contrast: {contrast}'
    assert max(errors) <= 3, f'RGB/depth object edges differ by {errors} pixels'
    return {'rgb': rgb, 'depth': depth, 'k': calibration, 'mask': depth_labels == index,
            'stats': {'distance_m': median, 'rgb_bbox_px': [x, y, width, height],
                      'depth_bbox_px': [dx, dy, dw, dh], 'edge_error_px': errors,
                      'pattern_contrast': contrast, 'stamp_ns': stamp(pair[0])}}


def save_plot(output, before, after):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 3, figsize=(14, 7))
    for row, (label, sample) in enumerate([('Before', before), ('After approaching', after)]):
        axes[row, 0].imshow(sample['rgb'])
        axes[row, 0].set_title(label+' — RGB')
        image = axes[row, 1].imshow(sample['depth'], vmin=.15, vmax=3., cmap='viridis')
        axes[row, 1].set_title(f"Aligned depth — {sample['stats']['distance_m']:.3f} m")
        axes[row, 2].imshow(sample['rgb'])
        axes[row, 2].contour(sample['mask'], [.5], colors=['cyan'], linewidths=1.)
        axes[row, 2].set_title('Depth edge over RGB')
        for ax in axes[row]:
            ax.axis('off')
    fig.colorbar(image, ax=axes[:, 1], fraction=.025, label='Depth (m)')
    fig.savefig(output/'rgbd_alignment.png', dpi=150, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('/data/results/rgbd'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    probe = Probe()
    wall_start = time.monotonic()
    try:
        probe.wait_for(lambda: len(probe.pairs) >= 8 and probe.sim_time is not None)
        if not probe.get_publishers_info_by_topic('/ground_truth/odometry'):
            raise RuntimeError('This evaluation requires sim.launch.py ground_truth:=true; '
                               'normal operation intentionally disables ground truth')
        probe.wait_for(lambda: probe.ground is not None, seconds=10)
        print('Received 8 exact RGB/depth/calibration pairs', flush=True)
        assert probe.get_node_names().count('robot_state_publisher') == 1
        assert len(probe.get_publishers_info_by_topic('/cmd_vel')) == 1, 'Close teleop before this check'
        assert not [name for name, types in probe.get_topic_names_and_types() if 'sensor_msgs/msg/Imu' in types]
        initial_pose = probe.ground.pose.pose
        assert abs(initial_pose.position.x) < .05 and abs(initial_pose.position.y) < .05, 'Use fresh default spawn for target check'
        tf = matrix(probe.buffer.lookup_transform('base_footprint', 'camera_color_optical_frame', Time()).transform)
        np.testing.assert_allclose(tf[:3, :3], [[0,0,1],[-1,0,0],[0,-1,0]], atol=1e-7)
        np.testing.assert_allclose(tf[:3, 3], [.2207, .0325, .16330085], atol=2e-6)
        pairs = list(probe.pairs)
        stamps = [stamp(p[0]) for p in pairs]
        assert all(b > a for a,b in zip(stamps, stamps[1:]))
        for pair in pairs:
            arrays(pair)
        sim_rate = (len(stamps)-1)*1e9/(stamps[-1]-stamps[0])
        print(f'Matched RGB-D delivery rate in simulation time: {sim_rate:.2f} Hz', flush=True)
        assert 8 < sim_rate < 11, f'Expected near 10 Hz in sim time, got {sim_rate}'
        assert 0 <= stamps[-1]*1e-9 <= probe.sim_time+.2
        probe.drive(1.)
        before = inspect_target(probe.fresh_pair(), args.output, 'before')
        expected_depth = 1.18-tf[0, 3]
        assert abs(before['stats']['distance_m']-expected_depth) < .02
        before_x = probe.ground.pose.pose.position.x
        print('Baseline:', before['stats'], flush=True)
        probe.drive(2., speed=.05)
        probe.drive(.8)
        after = inspect_target(probe.fresh_pair(), args.output, 'after')
        travel = probe.ground.pose.pose.position.x-before_x
        reduction = before['stats']['distance_m']-after['stats']['distance_m']
        assert .075 < travel < .13, f'Physical forward travel was {travel} m'
        assert .07 < reduction < .14, f'Distance did not decrease as expected: {reduction} m'
        assert abs(reduction-travel) < .015
        save_plot(args.output, before, after)
        report = {'status': 'PASS', 'resolution': [pairs[-1][0].width, pairs[-1][0].height],
                  'optical_frame': 'camera_color_optical_frame', 'exact_timestamp_match': True,
                  'matched_pairs_checked': len(pairs), 'simulation_rate_hz': sim_rate,
                  'before': before['stats'], 'after': after['stats'],
                  'robot_forward_m': travel, 'depth_reduction_m': reduction,
                  'optical_origin_in_base_footprint_m': tf[:3, 3].tolist(),
                  'imu_topics': [], 'wall_time_seconds': time.monotonic()-wall_start}
        (args.output/'camera_check.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2), flush=True)
    finally:
        for _ in range(10):
            probe.command.publish(Twist())
            rclpy.spin_once(probe, timeout_sec=.02)
            time.sleep(.02)
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
