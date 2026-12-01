from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import math

import pytest
import xacro
import yaml

PACKAGE = Path(__file__).resolve().parents[1]


def urdf(**mappings):
    return xacro.process_file(str(PACKAGE/'urdf/robot_sim.urdf.xacro'), mappings=mappings).toxml()


def test_rgbd_at_nominal_color_center_without_imu():
    root = ET.fromstring(urdf(imu='false'))
    sensors = root.findall('.//sensor')
    assert len(sensors) == 1 and sensors[0].get('type') == 'rgbd_camera'
    sensor = sensors[0]
    assert sensor.findtext('pose') == '0.0082 0.0325 0 0 0 0'
    assert sensor.findtext('camera/optical_frame_id') == 'camera_color_optical_frame'
    assert sensor.findtext('camera/image/width') == '640'
    assert sensor.findtext('camera/image/height') == '480'
    assert float(sensor.findtext('update_rate')) == 10.
    assert sensor.findtext('topic') == '/d435i/rgbd'
    assert not ET.fromstring(urdf(rgbd='false', imu='false')).findall('.//sensor')


def test_sensor_survives_sdf_conversion_with_mount_pose(tmp_path):
    path = tmp_path/'robot.urdf'
    path.write_text(urdf())
    result = subprocess.run(['ign', 'sdf', '-p', str(path)], check=True, capture_output=True, text=True)
    model = ET.fromstring(result.stdout).find('model')
    sensor = model.find("link[@name='camera_body_link']/sensor[@name='d435i_rgbd']")
    assert sensor is not None and sensor.get('type') == 'rgbd_camera'
    assert [float(x) for x in sensor.findtext('pose').split()] == pytest.approx([.0082, .0325, 0, 0, 0, 0])
    imu = model.find("link[@name='camera_body_link']/sensor[@name='d435i_imu']")
    assert imu is not None and imu.get('type') == 'imu'
    expected_pose = [-.00354, .01198, .0051, 0, 0, 0]
    assert [float(x) for x in imu.findtext('pose').split()] == pytest.approx(expected_pose)
    assert float(imu.findtext('update_rate')) == 100.
    assert imu.findtext('topic') == '/d435i/imu'
    assert float(imu.findtext('imu/angular_velocity/z/noise/stddev')) == .002
    assert len(model.findall('.//sensor')) == 2
    caster = next(c for c in model.findall("link[@name='caster_link']/collision")
                  if c.find('geometry/sphere') is not None)
    assert float(caster.findtext('surface/friction/ode/mu')) == .001


def test_d435i_imu_can_run_without_rgbd():
    root = ET.fromstring(urdf(rgbd='false'))
    sensors = root.findall('.//sensor')
    assert [sensor.get('name') for sensor in sensors] == ['d435i_imu']
    gyro = root.find("joint[@name='camera_gyro_joint']")
    assert gyro.find('parent').get('link') == 'camera_link'
    bridge, = yaml.safe_load((PACKAGE/'config/imu_bridge.yaml').read_text())
    assert bridge['gz_topic_name'] == sensors[0].findtext('topic')
    assert bridge['ros_topic_name'] == '/imu/data_raw'
    assert bridge['direction'] == 'GZ_TO_ROS'
    for world in ('indoor_slam.sdf', 'indoor_mapping.sdf'):
        model = ET.parse(PACKAGE/'worlds'/world)
        assert model.find("world/plugin[@name='ignition::gazebo::systems::Imu']") is not None


def test_camera_bridge_is_one_way_with_aligned_calibration():
    bridge = yaml.safe_load((PACKAGE/'config/camera_bridge.yaml').read_text())
    assert len(bridge) == 4
    assert len({x['ros_topic_name'] for x in bridge}) == 4
    assert all(x['direction'] == 'GZ_TO_ROS' for x in bridge)
    assert {x['gz_topic_name'] for x in bridge if x['ros_type_name'].endswith('CameraInfo')} == {'/d435i/rgbd/camera_info'}
    assert not any('imu' in x['ros_topic_name'] for x in bridge)


def test_mount_pitch_and_optical_rotation():
    root = ET.fromstring(urdf(camera_pitch='0.1'))
    mount = root.find("joint[@name='camera_body_joint']/origin")
    assert [float(x) for x in mount.get('rpy').split()] == [0, .1, 0]
    gyro = root.find("joint[@name='camera_gyro_joint']")
    assert gyro.find('parent').get('link') == 'camera_link'
    optical = root.find("joint[@name='camera_color_optical_joint']/origin")
    assert [float(x) for x in optical.get('rpy').split()] == pytest.approx([-math.pi/2, 0, -math.pi/2])
    world = ET.parse(PACKAGE/'worlds/indoor_slam.sdf').getroot()
    assert world.find("world/plugin[@name='ignition::gazebo::systems::Sensors']/render_engine").text == 'ogre2'
    target = ET.parse(PACKAGE/'models/rgbd_target/model.sdf').getroot()
    assert len(target.findall('.//visual')) == 66


def test_tf_source_is_only_diff_drive_with_unprefixed_frames():
    root = ET.fromstring(urdf())
    plugins = root.findall('gazebo/plugin')
    drive = next(p for p in plugins if p.get('name').endswith('::DiffDrive'))
    assert drive.findtext('frame_id') == 'odom'
    assert drive.findtext('child_frame_id') == 'base_footprint'
    assert drive.findtext('tf_topic') == '/model/visual_slam_robot/odom_tf'
    assert not any(p.get('name').endswith('::PosePublisher') for p in plugins)
    config = yaml.safe_load((PACKAGE/'config/diff_drive_tf_bridge.yaml').read_text())
    assert len(config) == 1
    assert config[0]['gz_topic_name'] == drive.findtext('tf_topic')
    assert config[0]['ros_topic_name'] == '/tf'
    assert config[0]['direction'] == 'GZ_TO_ROS'


def test_ground_truth_is_opt_in_and_has_no_ros_tf_route():
    default = ET.fromstring(urdf())
    assert not any(p.get('name').endswith('::OdometryPublisher') for p in default.findall('gazebo/plugin'))
    evaluation = ET.fromstring(urdf(ground_truth='true'))
    gt = next(p for p in evaluation.findall('gazebo/plugin') if p.get('name').endswith('::OdometryPublisher'))
    assert gt.findtext('odom_frame') == 'world'
    for filename in ('bridge.yaml', 'camera_bridge.yaml', 'diff_drive_tf_bridge.yaml'):
        config = yaml.safe_load((PACKAGE/'config'/filename).read_text())
        assert not any(x['gz_topic_name'] in (gt.findtext('tf_topic'), gt.findtext('odom_topic')) for x in config)
    config = yaml.safe_load((PACKAGE/'config/ground_truth_bridge.yaml').read_text())
    assert len(config) == 1
    assert config[0]['ros_type_name'] == 'nav_msgs/msg/Odometry'
    assert config[0]['gz_topic_name'] == gt.findtext('odom_topic')
