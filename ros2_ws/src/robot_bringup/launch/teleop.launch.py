from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    stop = ExecuteProcess(cmd=['timeout', '3s', 'ros2', 'topic', 'pub', '--once',
                              '/cmd_vel', 'geometry_msgs/msg/Twist', '{}'], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('teleop_config', default_value=PathJoinSubstitution(
            [FindPackageShare('robot_bringup'), 'config', 'teleop.yaml'])),
        ExecuteProcess(cmd=['xterm', '-ut', '-T', 'Robot Teleop', '-fa', 'Monospace', '-fs', '11',
            '-geometry', '90x28', '-e', 'ros2', 'run', 'teleop_twist_keyboard', 'teleop_twist_keyboard',
            '--ros-args', '--params-file', LaunchConfiguration('teleop_config')],
            output='screen', on_exit=[stop]),
    ])
