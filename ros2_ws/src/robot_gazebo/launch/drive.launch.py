"""Physics and RGB-D, composed by robot_bringup; no evaluation scripts."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    share = Path(get_package_share_directory('robot_gazebo'))
    description_share = Path(get_package_share_directory('robot_description'))
    command = ['xacro ', str(share/'urdf/robot_sim.urdf.xacro')]
    for name in ('rgbd', 'imu', 'ground_truth', 'camera_width', 'camera_height', 'camera_rate', 'camera_hfov', 'camera_pitch'):
        command.extend([' ', name, ':=', LaunchConfiguration(name)])
    description = ParameterValue(Command(command), value_type=str)
    resources = os.pathsep.join(filter(None, [str(description_share.parent), str(share/'models'),
        str(share/'worlds'), os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')]))
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    args = ['ign', 'gazebo', '-r', '-v', '3']
    args += ['--gui-config', str(share/'config/gazebo_gui.config')] if gui else ['-s']
    args += [LaunchConfiguration('world')]
    gazebo = ExecuteProcess(cmd=args, output='screen')
    return [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resources),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resources),
        gazebo,
        RegisterEventHandler(OnProcessExit(target_action=gazebo, on_exit=[Shutdown(reason='Gazebo exited')])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gazebo_bridge',
             parameters=[{'config_file': str(share/'config/bridge.yaml'), 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
             parameters=[{'config_file': str(share/'config/camera_bridge.yaml'), 'use_sim_time': True,
                          'override_frame_id': 'camera_color_optical_frame'}],
             condition=IfCondition(LaunchConfiguration('rgbd')), output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='imu_bridge',
             parameters=[{'config_file': str(share/'config/imu_bridge.yaml'), 'use_sim_time': True,
                          'override_frame_id': 'camera_gyro_frame'}],
             condition=IfCondition(LaunchConfiguration('imu')), output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='diff_drive_tf_bridge',
             parameters=[{'config_file': str(share/'config/diff_drive_tf_bridge.yaml'), 'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('publish_odom_tf')), output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ground_truth_bridge',
             parameters=[{'config_file': str(share/'config/ground_truth_bridge.yaml'), 'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('ground_truth')), output='screen'),
        Node(package='ros_gz_sim', executable='create', name='spawn_robot',
             arguments=['-topic', '/robot_description', '-name', 'visual_slam_robot', '-allow_renaming', 'false',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.003',
                        '-Y', LaunchConfiguration('yaw')], parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share/'rviz/drive.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('robot_gazebo'))
    defaults = {'world': str(share/'worlds/indoor_slam.sdf'), 'gui': 'true', 'rviz': 'true',
                'publish_odom_tf': 'true', 'ground_truth': 'false',
                'x': '0.0', 'y': '0.0', 'yaw': '0.0', 'rgbd': 'true', 'imu': 'true',
                'camera_width': '640', 'camera_height': '480', 'camera_rate': '10.0',
                'camera_hfov': '1.2112585', 'camera_pitch': '0.0'}
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()],
        OpaqueFunction(function=start),
    ])
