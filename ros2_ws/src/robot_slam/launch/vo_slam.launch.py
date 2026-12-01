"""RGB-D algorithms only. No sensor startup, motion, or automatic evaluation."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('robot_slam'))
    camera = [('rgb/image', '/camera/color/image_raw'),
              ('depth/image', '/camera/aligned_depth_to_color/image_raw'),
              ('rgb/camera_info', '/camera/color/camera_info')]
    odometry = [('odom', '/vo/odom'), ('odom_info', '/vo/odom_info')]
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    mode = LaunchConfiguration('mode')
    wheel_imu = PythonExpression(["'", mode, "' == 'mapping_wheel_imu'"])
    visual_fusion = PythonExpression(["'", mode, "' == 'mapping_vo_wheel_imu'"])
    fused = PythonExpression(["(", wheel_imu, " or ", visual_fusion, ")"])
    tuned = PythonExpression(["'", LaunchConfiguration('rtabmap_profile'), "' == 'indoor_2d'"])
    mapping_config = PathJoinSubstitution([str(share/'config'), PythonExpression([
        "'rtabmap_indoor_2d.yaml' if ", tuned, " else 'rtabmap.yaml'"])])
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping', choices=['vo', 'mapping', 'mapping_wheel_imu', 'mapping_vo_wheel_imu']),
        DeclareLaunchArgument('rtabmap_profile', default_value='baseline',
                              choices=['baseline', 'indoor_2d']),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('database_path', default_value='/data/maps/first_mapping.db'),
        Node(package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry', namespace='vo',
             parameters=[str(share/'config/rgbd_odometry.yaml'), clock,
                         {'publish_tf': ParameterValue(PythonExpression([
                             'not ', visual_fusion]), value_type=bool),
                          'odom_frame_id': ParameterValue(PythonExpression([
                              "'vo_odom' if ", visual_fusion, " else 'odom'"]), value_type=str)}],
             remappings=camera+odometry, condition=UnlessCondition(wheel_imu), output='screen'),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap', namespace='rtabmap',
             sigterm_timeout='20', sigkill_timeout='30',
             parameters=[str(share/'config/rtabmap.yaml'), mapping_config, clock,
                         {'database_path': ParameterValue(LaunchConfiguration('database_path'), value_type=str),
                          # EKF has its own update rate. Query odom TF at the
                          # image stamp while keeping exact sync for RGB-D.
                          'odom_frame_id': ParameterValue(PythonExpression([
                              "'odom' if ", fused, " else ''"]), value_type=str),
                          'subscribe_odom_info': ParameterValue(PythonExpression([
                              'not ', fused]), value_type=bool)}],
             remappings=camera+odometry,
             condition=UnlessCondition(PythonExpression(["'", mode, "' == 'vo'"])),
             output='screen'),
    ])
