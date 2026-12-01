"""Real Gazebo/DDS regression: default mode and optional evaluation odometry.

Runs only through colcon test; no driving, GUI, RViz or additional container.
"""
import json
import os
from pathlib import Path
import sys
import unittest
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
from launch_testing.actions import ReadyToTest
import launch_testing.asserts


@launch_testing.parametrize('ground_truth', [False, True])
def generate_test_description(ground_truth):
    workspace = Path(__file__).resolve().parents[3]
    mode = 'ground_truth' if ground_truth else 'default'
    report_path = workspace.parent / 'data/results/tf' / f'launch_{mode}.json'
    # A failed rerun must never leave an old PASS report behind.
    report_path.unlink(missing_ok=True)
    args = ['--ground-truth'] if ground_truth else []
    auditor = ExecuteProcess(
        cmd=[sys.executable, '-u', str(workspace/'tools/check_sim_time_tf.py'),
             '--output', str(report_path), *args], output='screen')
    drive = Path(get_package_share_directory('robot_gazebo'))/'launch/drive.launch.py'
    # Default case deliberately omits ground_truth and publish_odom_tf overrides.
    launch_args = {'gui': 'false', 'rviz': 'false'}
    if ground_truth:
        launch_args['ground_truth'] = 'true'
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(160 + os.getpid() % 20)),
        SetEnvironmentVariable('IGN_PARTITION', 'tf_test_' + uuid.uuid4().hex),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(drive)),
                                 launch_arguments=launch_args.items()),
        auditor,
        ReadyToTest(),
    ]), {'auditor': auditor, 'report_path': report_path,
         'ground_truth_enabled': ground_truth}


class TestSimulationContract(unittest.TestCase):
    def test_tf_clock_and_camera(self, proc_info, auditor, report_path, ground_truth_enabled):
        proc_info.assertWaitForShutdown(process=auditor, timeout=80)
        launch_testing.asserts.assertExitCodes(proc_info, process=auditor)
        report = json.loads(report_path.read_text())
        self.assertEqual(report['status'], 'PASS')
        self.assertEqual(report['ground_truth_enabled'], ground_truth_enabled)
        self.assertTrue(report['diff_drive_tf_enabled'])
        self.assertFalse(report['ground_truth_in_tf'])
        self.assertGreaterEqual(report['camera_sync']['matched_rgbd_frames'], 8)


@launch_testing.post_shutdown_test()
class TestAuditorExit(unittest.TestCase):
    def test_success(self, proc_info, auditor):
        launch_testing.asserts.assertExitCodes(proc_info, process=auditor)
