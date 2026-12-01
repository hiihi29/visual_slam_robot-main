"""One normal simulation entry point. No check/test script runs here."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo = FindPackageShare('robot_gazebo')
    bringup = FindPackageShare('robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='camera_test', choices=['camera_test', 'mapping'],
                              description='Camera acceptance world or room prepared for RGB-D VO.'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([
            gazebo, 'worlds', PythonExpression([
                "'indoor_mapping.sdf' if '", LaunchConfiguration('scene'),
                "' == 'mapping' else 'indoor_slam.sdf'"])])),
        DeclareLaunchArgument('teleop', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo, 'launch', 'drive.launch.py'])),
            launch_arguments={'world': LaunchConfiguration('world')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup, 'launch', 'teleop.launch.py'])),
            condition=IfCondition(LaunchConfiguration('teleop'))),
    ])
