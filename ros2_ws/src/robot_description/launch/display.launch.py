"""Display the measured robot and wheel sliders; no simulator or odometry TF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('robot_description')
    parameters = {
        'wheel_radius': '0.0325', 'wheel_width': '0.027', 'wheel_track': '0.273',
        'caster_radius': '0.015', 'chassis_mass': '4.0', 'wheel_mass': '0.12',
        'caster_mass': '0.08', 'mount_mass': '0.06', 'camera_mass': '0.075',
        'publish_camera_optical_frames': 'true',
        'camera_pitch': '0.0',
    }
    xacro_command = ['xacro ', PathJoinSubstitution([share, 'urdf', 'robot.urdf.xacro'])]
    for name in parameters:
        xacro_command.extend([' ', name, ':=', LaunchConfiguration(name)])
    description = {'robot_description': ParameterValue(Command(xacro_command), value_type=str)}
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in parameters.items()],
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[description], condition=IfCondition(gui), output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[description], condition=UnlessCondition(gui), output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'robot.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
