#!/usr/bin/env python3
"""Record a keyboard mapping session and evaluate ATE/RPE after a STOP marker."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time
import sys
import uuid

from ament_index_python.packages import get_package_share_path

from run_vo_reference import stop

TOPICS = ('/clock', '/tf', '/tf_static', '/ground_truth/odometry',
          '/vo/odom', '/vo/odom_info', '/rtabmap/info', '/cmd_vel')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('mapping', 'mapping_wheel_imu', 'mapping_vo_wheel_imu'), default='mapping')
    parser.add_argument('--camera-rate', type=float)
    parser.add_argument('--rtabmap-profile', choices=('baseline', 'indoor_2d'), default='baseline')
    parser.add_argument('--ekf-config', type=Path)
    parser.add_argument('--scripted', action='store_true',
                        help='Run the fixed square route in an isolated Gazebo session.')
    args = parser.parse_args()
    fused = args.mode != 'mapping'
    visual_fusion = args.mode == 'mapping_vo_wheel_imu'
    if args.camera_rate is None:
        args.camera_rate = 15. if fused else 10.
    if not math.isfinite(args.camera_rate) or args.camera_rate <= 0:
        parser.error('--camera-rate must be finite and positive')
    if args.ekf_config and not fused:
        parser.error('--ekf-config requires an EKF mode')
    if args.ekf_config and not args.ekf_config.is_file():
        parser.error('--ekf-config must be an existing file')
    out = args.output
    bag = Path('/data/bags') / out.name
    database = Path('/data/maps') / (out.name + '.db')
    for path in (out, bag, database):
        if path.exists():
            parser.error(f'{path} already exists. Choose a new session name.')
    out.mkdir(parents=True, exist_ok=False)
    bag.parent.mkdir(parents=True, exist_ok=True)
    database.parent.mkdir(parents=True, exist_ok=True)
    qos = out / 'record_qos.yaml'
    qos.write_text('/tf_static:\n  reliability: reliable\n  durability: transient_local\n'
                   '  history: keep_last\n  depth: 10\n')
    state = {'bag': str(bag), 'database': str(database), 'status': 'STARTING',
             'mode': args.mode, 'camera_rate_hz': args.camera_rate,
             'rtabmap_profile': args.rtabmap_profile}
    slam_config = get_package_share_path('robot_slam') / 'config'
    config_names = ['rtabmap.yaml']
    if args.rtabmap_profile == 'indoor_2d':
        config_names.append('rtabmap_indoor_2d.yaml')
    for name in config_names:
        (out / name).write_bytes((slam_config / name).read_bytes())
    if fused:
        config_file = 'vo_wheel_imu_ekf.yaml' if visual_fusion else 'wheel_imu_ekf.yaml'
        config = args.ekf_config or (get_package_share_path('robot_bringup') / 'config' / config_file)
        snapshot = out / 'wheel_imu_ekf.yaml'
        snapshot.write_bytes(config.read_bytes())
        state['ekf_config'] = str(snapshot.resolve())

    def write_state(status):
        state['status'] = status
        temp = out / 'session.tmp'
        temp.write_text(json.dumps(state, indent=2) + '\n')
        temp.replace(out / 'session.json')

    write_state('STARTING')
    topics = TOPICS
    if fused:
        if visual_fusion:
            topics += ('/vo/twist',)
        else:
            topics = tuple(topic for topic in TOPICS if not topic.startswith('/vo/'))
        topics += ('/wheel/odometry', '/odometry/filtered', '/imu/data',
                   '/camera/color/camera_info')
    record = ['ros2', 'bag', 'record', '--use-sim-time', '-o', str(bag),
              '--qos-profile-overrides-path', str(qos),
              '--node-name', 'manual_trajectory_recorder', *topics]
    launch = ['ros2', 'launch', 'robot_bringup', 'sim_mapping.launch.py',
              f'mode:={args.mode}', 'teleop:=true', 'ground_truth:=true',
              f'camera_rate:={args.camera_rate}', f'rtabmap_profile:={args.rtabmap_profile}',
              'database_path:=' + str(database)]
    if fused:
        launch.append('ekf_config:=' + state['ekf_config'])
    env = os.environ.copy()
    if args.scripted:
        env.update(ROS_DOMAIN_ID=str(100 + os.getpid() % 70), IGN_PARTITION='slam_eval_' + uuid.uuid4().hex)
        launch.extend(['teleop:=false', 'gui:=false', 'rviz:=false'])
    recorder = simulator = driver = None
    try:
        with (out / 'record.log').open('w') as rec_log, (out / 'launch.log').open('w') as launch_log:
            try:
                recorder = subprocess.Popen(record, stdout=rec_log, stderr=subprocess.STDOUT,
                                            start_new_session=True, env=env)
                deadline = time.monotonic() + 20
                while 'Listening for topics' not in (out / 'record.log').read_text():
                    if recorder.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError('Recorder did not start. See record.log')
                    time.sleep(.2)
                simulator = subprocess.Popen(launch, stdout=launch_log, stderr=subprocess.STDOUT,
                                             start_new_session=True, env=env)
                write_state('RUNNING')
                if args.scripted:
                    odom = '/odometry/filtered' if fused else '/vo/odom'
                    with (out / 'route.log').open('w') as route_log:
                        driver = subprocess.Popen(
                            [sys.executable, str(Path(__file__).with_name('drive_comparison_route.py')), odom],
                            stdout=route_log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
                finished = out / 'STOP'
                while not finished.exists() and (driver is None or driver.poll() is None):
                    if recorder.poll() is not None:
                        raise RuntimeError('Recorder exited during the session')
                    if simulator.poll() is not None:
                        raise RuntimeError(f'Simulation exited early. See {out / "launch.log"}')
                    time.sleep(.25)
                if driver is not None and driver.poll() not in (None, 0):
                    raise RuntimeError(f'Comparison route failed. See {out / "route.log"}')
            finally:
                write_state('FINALIZING')
                try:
                    stop(driver)
                finally:
                    try:
                        stop(simulator)
                    finally:
                        stop(recorder)
        with (out / 'analysis.log').open('w') as log:
            subprocess.run(['python3', str(Path(__file__).with_name('evaluate_manual_trajectory.py')),
                            str(bag), str(out), '--mode', args.mode], check=True, stdout=log, stderr=subprocess.STDOUT)
        from evaluate_saved_map import evaluate as evaluate_map
        world = get_package_share_path('robot_gazebo') / 'worlds/indoor_mapping.sdf'
        evaluate_map(database, out, world=world)
        write_state('COMPLETE')
    except Exception as exc:
        state['error'] = str(exc)
        write_state('ERROR')
        raise


if __name__ == '__main__':
    main()
