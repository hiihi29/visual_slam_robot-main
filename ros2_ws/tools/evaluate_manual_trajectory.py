#!/usr/bin/env python3
"""Evaluate synchronized body poses from one manual simulation recording."""
import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import rosbag2_py
import yaml
from geometry_msgs.msg import Twist, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rtabmap_msgs.msg import Info, OdomInfo
from sensor_msgs.msg import CameraInfo, Imu
from tf2_msgs.msg import TFMessage

from evaluate_vo_motion import interpolate, matrix, pose

NANOSECONDS = 1_000_000_000
RPE_INTERVAL_NS = NANOSECONDS
MAX_ESTIMATE_GAP_NS = 300_000_000


def timestamp(header):
    return header.stamp.sec * NANOSECONDS + header.stamp.nanosec


def transform_pose(transform):
    p, q = transform.translation, transform.rotation
    return [p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def valid_odom(message, values):
    covariance = message.pose.covariance
    return (np.isfinite(values).all() and abs(np.dot(values[3:], values[3:]) - 1) < .05
            and all(0 <= covariance[i] < 9999 for i in (0, 7, 14, 21, 28, 35)))


class PoseSeries:
    def __init__(self, poses):
        self.poses = poses
        self.stamps = sorted(poses)

    def at(self, stamp, max_gap):
        if stamp in self.poses:
            return self.poses[stamp]
        index = bisect_left(self.stamps, stamp)
        if not 0 < index < len(self.stamps):
            return None
        before, after = self.stamps[index - 1:index + 1]
        if after - before > max_gap:
            return None
        return interpolate(self.poses[before], self.poses[after], (stamp - before) / (after - before))


def read_bag(bag, estimate_topic, visual_fusion=False):
    types = {estimate_topic: Odometry, '/vo/odom_info': OdomInfo, '/ground_truth/odometry': Odometry,
             '/wheel/odometry': Odometry, '/tf': TFMessage, '/cmd_vel': Twist, '/rtabmap/info': Info}
    sensor_stamps = {}
    if estimate_topic == '/odometry/filtered':
        sensor_stamps = {'/camera/color/camera_info': [], '/imu/data': []}
        types.update({'/camera/color/camera_info': CameraInfo, '/imu/data': Imu})
    if visual_fusion:
        sensor_stamps['/vo/twist'] = []
        types['/vo/twist'] = TwistWithCovarianceStamped
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    compressed = metadata.get('compression_format')
    reader = rosbag2_py.SequentialCompressionReader() if compressed else rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    local, wheel, truth, map_to_odom, odom_info = {}, {}, {}, {}, {}
    motion, closures = [], []
    while reader.has_next():
        topic, data, receipt_ns = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if topic in sensor_stamps:
            sensor_stamps[topic].append(timestamp(msg.header))
        elif topic == '/tf':
            for transform in msg.transforms:
                if (transform.header.frame_id, transform.child_frame_id) == ('map', 'odom'):
                    map_to_odom[timestamp(transform.header)] = transform_pose(transform.transform)
        elif topic == '/cmd_vel':
            if abs(msg.linear.x) > 1e-6 or abs(msg.angular.z) > 1e-6:
                motion.append(receipt_ns)
        elif topic == '/rtabmap/info':
            if msg.loop_closure_id > 0:
                closures.append(timestamp(msg.header))
        elif topic == '/vo/odom_info':
            odom_info[timestamp(msg.header)] = (msg.lost, msg.time_estimation * 1000)
        elif topic == '/ground_truth/odometry':
            if (msg.header.frame_id, msg.child_frame_id) == ('world', 'base_footprint'):
                truth[timestamp(msg.header)] = pose(msg)
        elif (msg.header.frame_id, msg.child_frame_id) == ('odom', 'base_footprint'):
            values = pose(msg)
            if topic == '/wheel/odometry':
                if valid_odom(msg, values):
                    wheel[timestamp(msg.header)] = values
            else:
                local[timestamp(msg.header)] = values if valid_odom(msg, values) else None
    return local, PoseSeries(wheel), PoseSeries(truth), PoseSeries(map_to_odom), odom_info, motion, closures, sensor_stamps


def rmse(values):
    return float(np.sqrt(np.mean(np.square(values))))


def metrics(times, estimate, ground, aligned):
    ate = np.linalg.norm(aligned[:, :3, 3] - ground[:, :3, 3], axis=1)
    distance_errors, angle_errors, intervals = [], [], []
    # Nearest available endpoint to t+1 s, within half a nominal camera period.
    # Use only contiguous portions so a large tracking gap is not bridged.
    boundaries = np.flatnonzero(np.diff(times) > MAX_ESTIMATE_GAP_NS) + 1
    for segment in np.split(np.arange(len(times)), boundaries):
        if not len(segment):
            continue
        for index in segment:
            target = times[index] + RPE_INTERVAL_NS
            nearest = np.searchsorted(times, target)
            candidates = [j for j in (nearest - 1, nearest)
                          if index < j <= segment[-1] and abs(times[j] - target) <= 50_000_000]
            if not candidates:
                continue
            end = min(candidates, key=lambda j: abs(times[j] - target))
            delta_gt = np.linalg.inv(ground[index]) @ ground[end]
            delta_estimate = np.linalg.inv(estimate[index]) @ estimate[end]
            error = np.linalg.inv(delta_gt) @ delta_estimate
            distance_errors.append(np.linalg.norm(error[:3, 3]))
            angle_errors.append(np.degrees(Rotation.from_matrix(error[:3, :3]).magnitude()))
            intervals.append((times[end] - times[index]) / NANOSECONDS)
    return {'ate_rmse_m': rmse(ate), 'endpoint_error_m': float(ate[-1]),
            'ate_p95_m': float(np.percentile(ate, 95)),
            'rpe': {'target_delta_s': 1.0, 'pairs': len(intervals),
                    'actual_delta_s_min_max': [min(intervals), max(intervals)] if intervals else None,
                    'translation_rmse_m': rmse(distance_errors) if intervals else None,
                    'rotation_rmse_deg': rmse(angle_errors) if intervals else None}}, ate


def align_first(estimate, truth):
    return (truth[0] @ np.linalg.inv(estimate[0])) @ estimate


def evaluate(bag, output, mode='mapping'):
    visual_fusion = mode == 'mapping_vo_wheel_imu'
    wheel_imu = mode != 'mapping'
    local_name = 'vo_wheel_imu_ekf' if visual_fusion else 'wheel_imu_ekf' if wheel_imu else 'vo'
    local_label = 'VO + Wheel + IMU EKF' if visual_fusion else 'Wheel + IMU EKF' if wheel_imu else 'RGB-D VO'
    estimate_topic = '/odometry/filtered' if wheel_imu else '/vo/odom'
    local, wheel, truth, correction, info, motion, closures, sensor_stamps = read_bag(bag, estimate_topic, visual_fusion)
    if not motion:
        raise RuntimeError('No nonzero keyboard motion was recorded')
    begin = min(motion) - 500_000_000
    end = max(motion) + 2 * NANOSECONDS
    matches = []
    wheel_matches = []
    local_window_count = 0
    missing = 0
    for stamp, values in sorted(local.items()):
        if not begin <= stamp <= end:
            continue
        local_window_count += 1
        if values is None or info.get(stamp, (False, 0))[0]:
            continue
        gt = truth.at(stamp, max_gap=100_000_000)
        map_to_odom = correction.at(stamp, max_gap=MAX_ESTIMATE_GAP_NS)
        wheel_pose = wheel.at(stamp, max_gap=100_000_000) if wheel_imu else None
        if gt is None or map_to_odom is None or (wheel_imu and wheel_pose is None):
            missing += 1
            continue
        local_pose = matrix(values)
        matches.append((stamp, local_pose, matrix(map_to_odom) @ local_pose, matrix(gt)))
        if wheel_imu:
            wheel_matches.append(matrix(wheel_pose))
    if len(matches) < 2:
        raise RuntimeError('Insufficient common local odometry, map TF, wheel baseline or ground truth samples')
    times = np.array([stamp for stamp, *_ in matches], dtype=np.int64)
    estimate_local, estimate_map, ground = (np.stack(x) for x in zip(*(row[1:] for row in matches)))
    local_aligned, map_aligned = align_first(estimate_local, ground), align_first(estimate_map, ground)
    local_metrics, local_ate = metrics(times, estimate_local, ground, local_aligned)
    map_metrics, map_ate = metrics(times, estimate_map, ground, map_aligned)
    tracking = [value for stamp, value in info.items() if begin <= stamp <= end]
    report = {'measurement_frame': 'base_footprint', 'alignment': 'SE(3) at first common pose, no scale fit',
              'map_trajectory': 'online map->odom at each local estimate stamp, interpolated without extrapolation',
              'local_estimate_topic': estimate_topic,
              'requested_window_sim_s': [begin / NANOSECONDS, end / NANOSECONDS],
              'matched_window_sim_s': (times[[0, -1]] / NANOSECONDS).tolist(),
              'common_pose_samples': len(times), f'{local_name}_pose_messages_in_window': local_window_count,
              'common_pose_fraction': len(times) / local_window_count,
              ('valid_local_excluded_for_missing_reference' if wheel_imu
               else 'valid_vo_excluded_for_missing_gt_or_map_tf'): missing,
              'ground_truth_path_on_matched_planar_samples_m': float(np.linalg.norm(
                  np.diff(ground[:, :2, 3], axis=0), axis=1).sum()),
              'accepted_loop_closure_messages_in_window': sum(begin <= stamp <= end for stamp in closures),
              'odom_info_samples': len(tracking), 'odom_info_lost_samples': sum(lost for lost, _ in tracking),
              local_name: local_metrics, 'rtabmap_online': map_metrics}
    trajectories = [(local_aligned, local_ate, local_name, local_label),
                    (map_aligned, map_ate, 'map', 'RTAB-Map online')]
    if wheel_imu:
        raw_wheel = np.stack(wheel_matches)
        aligned_wheel = align_first(raw_wheel, ground)
        report['wheel_odometry'], wheel_ate = metrics(times, raw_wheel, ground, aligned_wheel)
        trajectories.insert(0, (aligned_wheel, wheel_ate, 'wheel', 'Wheel odometry'))
        report['sensor_rates'] = {}
        for topic, stamps in sensor_stamps.items():
            observed = sorted({stamp for stamp in stamps if begin <= stamp <= end})
            intervals = np.diff(observed) / NANOSECONDS
            report['sensor_rates'][topic] = {
                'sample_count': len(observed),
                'mean_hz_sim': float(1 / np.mean(intervals)) if len(intervals) else None,
                'p95_interval_ms_sim': float(np.percentile(intervals, 95) * 1000) if len(intervals) else None,
            }
    output.mkdir(parents=True, exist_ok=True)
    (output / 'trajectory_metrics.json').write_text(json.dumps(report, indent=2) + '\n')
    with (output / 'trajectory_samples.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        header = ['stamp_s', 'gt_x', 'gt_y', 'gt_z']
        for _, _, name, _ in trajectories:
            header.extend([f'{name}_{axis}' for axis in ('x', 'y', 'z')])
        header.extend(f'{name}_ate_m' for _, _, name, _ in trajectories)
        writer.writerow(header)
        for index, stamp in enumerate(times):
            row = [stamp / NANOSECONDS, *ground[index, :3, 3]]
            for poses, _, _, _ in trajectories:
                row.extend(poses[index, :3, 3])
            row.extend(errors[index] for _, errors, _, _ in trajectories)
            writer.writerow(row)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, (trajectory, error) = plt.subplots(1, 2, figsize=(12, 5), layout='constrained')
    trajectory.plot(ground[:, 0, 3], ground[:, 1, 3], label='Ground truth')
    elapsed = (times - times[0]) / NANOSECONDS
    for poses, errors, _, label in trajectories:
        trajectory.plot(poses[:, 0, 3], poses[:, 1, 3], label=label)
        error.plot(elapsed, errors * 100, label=label)
    trajectory.set(aspect='equal', xlabel='World X (m)', ylabel='World Y (m)', title='Body trajectory')
    error.set(xlabel='Elapsed simulation time (s)', ylabel='Position error (cm)', title='First-pose alignment')
    for axis in (trajectory, error):
        axis.legend()
        axis.grid(alpha=.2)
    fig.savefig(output / 'trajectory_accuracy.png', dpi=160)
    plt.close(fig)
    print(json.dumps(report, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('mapping', 'mapping_wheel_imu', 'mapping_vo_wheel_imu'), default='mapping')
    args = parser.parse_args()
    evaluate(args.bag, args.output, args.mode)


if __name__ == '__main__':
    main()
