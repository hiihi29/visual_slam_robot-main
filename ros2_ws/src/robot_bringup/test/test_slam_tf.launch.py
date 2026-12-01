"""Stationary integration checks; no automatic driving in operational launches."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
from launch_testing.actions import ReadyToTest
import launch_testing.asserts


@launch_testing.parametrize('mode,ground_truth', [('vo', True), ('mapping', False), ('mapping', True)])
def generate_test_description(mode, ground_truth):
    workspace = Path(__file__).resolve().parents[3]
    report = workspace.parent/'data/results/tf'/f'launch_{mode}{"_ground_truth" if ground_truth else ""}.json'
    report.unlink(missing_ok=True)
    temporary_database = tempfile.TemporaryDirectory(prefix='slam_tf_contract_')
    args = ['--ground-truth'] if ground_truth else []
    auditor = ExecuteProcess(cmd=[sys.executable,'-u',str(workspace/'tools/check_sim_time_tf.py'),
                                  '--mode',mode,'--output',str(report),*args],output='screen')
    launch = Path(get_package_share_directory('robot_bringup'))/'launch/sim_mapping.launch.py'
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(80+os.getpid()%10)),
        SetEnvironmentVariable('IGN_PARTITION','slam_tf_'+uuid.uuid4().hex),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),launch_arguments={
            'mode':mode,'ground_truth':str(ground_truth).lower(),'gui':'false','rviz':'false',
            'database_path':str(Path(temporary_database.name)/'mapping.db'),
        }.items()), auditor, ReadyToTest(),
    ]), {'auditor':auditor,'report':report,'mode':mode,'ground_truth':ground_truth,
         'temporary_database':temporary_database}


class TestAlgorithmTF(unittest.TestCase):
    def test_contract(self,proc_info,auditor,report,mode,ground_truth):
        proc_info.assertWaitForShutdown(process=auditor,timeout=115)
        launch_testing.asserts.assertExitCodes(proc_info,process=auditor)
        result = json.loads(report.read_text())
        self.assertEqual(result['status'],'PASS')
        self.assertEqual(result['mode'],mode)
        self.assertEqual(result['ground_truth_enabled'],ground_truth)
        self.assertFalse(result['diff_drive_tf_enabled'])
        self.assertFalse(result['algorithms']['wheel_or_ground_truth_used_as_input'])
        self.assertGreaterEqual(result['camera_to_body_tf']['queried_image_stamps'],8)
        self.assertEqual(result['tf_authorities']['odom -> base_footprint'],'rgbd_odometry')
        if mode == 'mapping':
            self.assertEqual(result['tf_authorities']['map -> odom'],'rtabmap')


@launch_testing.post_shutdown_test()
class TestCleanShutdown(unittest.TestCase):
    def test_auditor(self,proc_info,auditor,temporary_database):
        try:
            launch_testing.asserts.assertExitCodes(proc_info,process=auditor)
        finally:
            temporary_database.cleanup()
