"""Compose the mapping room with VO, optional RTAB-Map and one RViz instance."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('robot_bringup')
    slam = FindPackageShare('robot_slam')
    mode = LaunchConfiguration('mode')
    wheel_imu = PythonExpression(["'", mode, "' == 'mapping_wheel_imu'"])
    visual_fusion = PythonExpression(["'", mode, "' == 'mapping_vo_wheel_imu'"])
    fused = PythonExpression(["(", wheel_imu, " or ", visual_fusion, ")"])
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['vo', 'mapping', 'mapping_wheel_imu', 'mapping_vo_wheel_imu']),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true',
                              description='Enable D435i IMU. Always on in the EKF modes.'),
        DeclareLaunchArgument('rtabmap_profile', default_value='baseline',
                              choices=['baseline', 'indoor_2d']),
        DeclareLaunchArgument('camera_pitch', default_value='0.0'),
        DeclareLaunchArgument('camera_rate', default_value=PythonExpression([
            "'15.0' if ", fused, " else '10.0'"])),
        DeclareLaunchArgument('ekf_config', default_value=PathJoinSubstitution([
            bringup, 'config', PythonExpression([
                "'vo_wheel_imu_ekf.yaml' if ", visual_fusion, " else 'wheel_imu_ekf.yaml'"])]),
            description='robot_localization YAML for the selected EKF mode.'),
        DeclareLaunchArgument('teleop', default_value='false'),
        DeclareLaunchArgument('ground_truth', default_value=PythonExpression([
            "'true' if '", LaunchConfiguration('mode'), "' == 'vo' else 'false'"])),
        DeclareLaunchArgument('database_path', default_value=PythonExpression([
            "'/data/maps/vo_wheel_imu_mapping.db' if ", visual_fusion,
            " else '/data/maps/wheel_imu_mapping.db' if ", wheel_imu,
            " else '/data/maps/first_mapping.db'"])),
        Node(package='robot_bringup', executable='condition_inertial_odometry.py',
             parameters=[{'use_sim_time': True,
                          'include_vo': ParameterValue(visual_fusion, value_type=bool)}],
             condition=IfCondition(fused), output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='wheel_imu_ekf',
             parameters=[LaunchConfiguration('ekf_config')],
             condition=IfCondition(fused), output='screen'),
        # Scope child overrides so rviz:=false here does not disable our own RViz.
        GroupAction(actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'sim.launch.py'])), launch_arguments={
                'scene': 'mapping', 'rgbd': 'true', 'publish_odom_tf': 'false', 'rviz': 'false',
                'gui': LaunchConfiguration('gui'), 'teleop': LaunchConfiguration('teleop'),
                'imu': PythonExpression(["'true' if ", fused,
                                         " else '", LaunchConfiguration('imu'), "'"]),
                'camera_pitch': LaunchConfiguration('camera_pitch'),
                'camera_rate': LaunchConfiguration('camera_rate'),
                'ground_truth': LaunchConfiguration('ground_truth'),
            }.items())]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([slam, 'launch', 'vo_slam.launch.py'])), launch_arguments={
                'mode': LaunchConfiguration('mode'), 'use_sim_time': 'true',
                'database_path': LaunchConfiguration('database_path'),
                'rtabmap_profile': LaunchConfiguration('rtabmap_profile'),
            }.items()),
        Node(package='rviz2', executable='rviz2', name='rviz',
             arguments=['-d', PathJoinSubstitution([slam, 'rviz', PythonExpression([
                 "'vo.rviz' if '", LaunchConfiguration('mode'), "' == 'vo' else 'mapping.rviz'"])])],
             remappings=[('/vo/odom', PythonExpression([
                 "'/odometry/filtered' if ", fused, " else '/vo/odom'"]))],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz')),
             output='screen'),
    ])
