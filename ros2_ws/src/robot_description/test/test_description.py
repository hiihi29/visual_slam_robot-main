"""Geometry and frame contracts needed before using the model in SLAM/simulation."""
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro

PACKAGE = Path(__file__).resolve().parents[1]


def model(**mappings):
    return ET.fromstring(xacro.process_file(
        str(PACKAGE/'urdf/robot.urdf.xacro'), mappings=mappings).toxml())


def numbers(value):
    return np.array([float(x) for x in value.split()])


def origin_transform(element):
    matrix = np.eye(4)
    if element is None:
        return matrix
    matrix[:3, 3] = numbers(element.get('xyz', '0 0 0'))
    r, p, y = numbers(element.get('rpy', '0 0 0'))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    matrix[:3, :3] = rz @ ry @ rx
    return matrix


def transforms(robot):
    result = {'base_footprint': np.eye(4)}
    remaining = list(robot.findall('joint'))
    while remaining:
        before = len(remaining)
        for joint in remaining[:]:
            parent = joint.find('parent').get('link')
            if parent in result:
                result[joint.find('child').get('link')] = result[parent] @ origin_transform(joint.find('origin'))
                remaining.remove(joint)
        assert len(remaining) < before, 'Cycle or disconnected TF tree'
    return result


def test_tree_and_optical_conventions():
    robot = model()
    links = [x.get('name') for x in robot.findall('link')]
    joints = robot.findall('joint')
    assert len(set(links)) == len(links)
    assert len(joints) == len(links)-1
    assert len({j.find('child').get('link') for j in joints}) == len(joints)
    tf = transforms(robot)
    assert set(tf) == set(links)
    for sensor in ('depth', 'color', 'infra1', 'infra2', 'accel', 'gyro'):
        rotation = tf[f'camera_{sensor}_optical_frame'][:3, :3]
        np.testing.assert_allclose(rotation[:, 2], [1, 0, 0], atol=1e-12)
        np.testing.assert_allclose(rotation[:, 0], [0, -1, 0], atol=1e-12)
        np.testing.assert_allclose(rotation[:, 1], [0, 0, -1], atol=1e-12)
    assert tf['camera_depth_frame'][0, 3] > 0


def test_nominal_sensor_tf_can_be_disabled_for_real_driver():
    robot = model(publish_camera_optical_frames='false')
    assert robot.find("link[@name='camera_link']") is not None
    assert not [link for link in robot.findall('link') if link.get('name').endswith('_optical_frame')]


@pytest.mark.parametrize('radius,track', [('0.0325', '0.273'), ('0.040', '0.300')])
def test_drive_axes_and_ground_contact(radius, track):
    robot = model(wheel_radius=radius, wheel_track=track)
    tf = transforms(robot)
    moving = [j for j in robot.findall('joint') if j.get('type') != 'fixed']
    assert {j.get('name') for j in moving} == {'left_wheel_joint', 'right_wheel_joint'}
    for side, sign in [('left', 1), ('right', -1)]:
        joint = robot.find(f"joint[@name='{side}_wheel_joint']")
        np.testing.assert_allclose(numbers(joint.find('axis').get('xyz')), [0, 1, 0])
        np.testing.assert_allclose(tf[f'{side}_wheel_link'][:3, 3],
                                   [0, sign*float(track)/2, float(radius)])
        # Ground-contact velocity = omega x radius. +Y rotation needs +X chassis velocity.
        np.testing.assert_allclose(np.cross([0, 1, 0], [0, 0, -float(radius)]), [-float(radius), 0, 0])
    caster = robot.find("link[@name='caster_link']/collision/geometry/sphere")
    assert tf['caster_link'][2, 3]-float(caster.get('radius')) == pytest.approx(0)


def test_physical_links_have_valid_inertia_and_simple_collision():
    robot = model()
    for link in robot.findall('link'):
        if link.find('visual') is None:
            continue
        inertial = link.find('inertial')
        assert float(inertial.find('mass').get('value')) > 0
        i = inertial.find('inertia')
        tensor = np.array([[float(i.get('ixx')), float(i.get('ixy')), float(i.get('ixz'))],
                           [float(i.get('ixy')), float(i.get('iyy')), float(i.get('iyz'))],
                           [float(i.get('ixz')), float(i.get('iyz')), float(i.get('izz'))]])
        eigenvalues = np.linalg.eigvalsh(tensor)
        assert np.all(eigenvalues > 0)
        assert eigenvalues[-1] <= sum(eigenvalues[:2]) + 1e-12
        assert link.findall('collision')
        for collision in link.findall('collision'):
            geometry = collision.find('geometry')
            assert geometry.find('mesh') is None
            shape = list(geometry)[0]
            for value in shape.attrib.values():
                assert np.all(numbers(value) > 0)


def test_meshes_preserve_assembly_size_in_metres():
    robot = model()
    tf = transforms(robot)
    all_points = []
    for link in robot.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            path = PACKAGE/mesh.get('filename').split('package://robot_description/')[1]
            data = path.read_bytes()
            assert len(data) == 84+50*struct.unpack_from('<I', data, 80)[0]
            dtype = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
            points = np.frombuffer(data, dtype=dtype, offset=84)['vertices'].reshape(-1, 3)
            points = points*numbers(mesh.get('scale', '1 1 1'))
            transform = tf[link.get('name')] @ origin_transform(visual.find('origin'))
            all_points.append(points @ transform[:3, :3].T + transform[:3, 3])
    all_points = np.vstack(all_points)
    np.testing.assert_allclose(np.ptp(all_points, axis=0), [.3899539, .3876602, .1758017], atol=2e-6)
    assert np.min(all_points[:, 2]) == pytest.approx(0, abs=2e-6)
