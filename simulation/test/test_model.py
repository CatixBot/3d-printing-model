"""Regression checks against the STL seats and CAD zero assembly."""

from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro


SHARE = Path(get_package_share_directory('catixbot_description'))
MODEL = ET.fromstring(xacro.process_file(str(SHARE / 'urdf/catixbot.xacro')).toxml())
LINKS = {link.get('name'): link for link in MODEL.findall('link')}
JOINTS = {joint.get('name'): joint for joint in MODEL.findall('joint')}
# CAD coordinates of the circular seats, in metres; the sign is the CAD Z axis.
SEATS = {
    'rear_right_hip_joint': (-0.0825, 0.04005, 1), 'front_right_hip_joint': (0.0825, 0.04005, 1),
    'front_left_hip_joint': (0.0825, -0.04005, -1), 'rear_left_hip_joint': (-0.0825, -0.04005, -1),
    'front_left_knee_joint': (0.0335, -0.04005, 1), 'rear_left_knee_joint': (-0.0335, -0.04005, 1),
    'rear_right_knee_joint': (-0.0335, 0.04005, -1), 'front_right_knee_joint': (0.0335, 0.04005, -1),
}
CAD_TO_ROS = np.array([[1., 0., 0.], [0., 0., -1.], [0., 1., 0.]])


def vector(text):
    return np.fromstring(text, sep=' ')


def rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * skew + (1 - np.cos(angle)) * (skew @ skew)


def origin(element):
    result = np.eye(4)
    pose = element.find('origin')
    if pose is not None:
        result[:3, 3] = vector(pose.get('xyz', '0 0 0'))
        roll, pitch, yaw = vector(pose.get('rpy', '0 0 0'))
        result[:3, :3] = (rotation([0, 0, 1], yaw) @
                          rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll))
    return result


def frames(angles=None):
    angles = angles or {}
    result = {'base_link': np.eye(4)}
    pending = list(JOINTS.values())
    while pending:
        ready = [j for j in pending if j.find('parent').get('link') in result]
        assert ready, 'Disconnected or cyclic joint tree'
        for joint in ready:
            parent, child = [joint.find(tag).get('link') for tag in ('parent', 'child')]
            assert child not in result, 'Link has multiple parents'
            motion = np.eye(4)
            if joint.get('type') != 'fixed':
                motion[:3, :3] = rotation(vector(joint.find('axis').get('xyz')),
                                          angles.get(joint.get('name'), 0))
            result[child] = result[parent] @ origin(joint) @ motion
            pending.remove(joint)
    assert set(result) == set(LINKS)
    return result


def vertices(link):
    mesh = link.find('visual/geometry/mesh')
    path = SHARE / mesh.get('filename').split('package://catixbot_description/')[1]
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + 50 * count
    triangles = np.ndarray(count, dtype=[('normal', '<f4', (3,)),
                                        ('points', '<f4', (3, 3)), ('attribute', '<u2')],
                           buffer=data, offset=84)
    assert mesh.get('scale') == '0.001 0.001 0.001'
    return np.unique(triangles['points'].reshape(-1, 3), axis=0).astype(float) * .001


def test_zero_assembly_and_physical_inertias():
    zero = frames()
    assert len(LINKS) == 18 and len(JOINTS) == 17
    assert LINKS['base_link'].find('inertial') is None
    mass = 0
    for name, link in LINKS.items():
        if name == 'base_link':
            continue
        # All STLs already contain assembly coordinates; the zero pose must
        # preserve them exactly, apart from the shared +Y-up to +Z-up rotation.
        expected = np.eye(4)
        expected[:3, :3] = CAD_TO_ROS
        for tag in ('visual', 'collision'):
            np.testing.assert_allclose(zero[name] @ origin(link.find(tag)), expected, atol=1e-10)
        points = vertices(link)
        assert np.isfinite(points).all()
        assert np.max(np.ptp(points, axis=0)) < .3
        inertial = link.find('inertial')
        com = origin(link.find('visual'))[:3, 3] * -1 + origin(inertial)[:3, 3]
        assert np.all(com >= points.min(axis=0) - 1e-5)
        assert np.all(com <= points.max(axis=0) + 1e-5)
        link_mass = float(inertial.find('mass').get('value'))
        assert link_mass > 0
        mass += link_mass
        i = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        tensor = np.array([[i['ixx'], i['ixy'], i['ixz']],
                           [i['ixy'], i['iyy'], i['iyz']],
                           [i['ixz'], i['iyz'], i['izz']]])
        eigenvalues = np.linalg.eigvalsh(tensor)
        assert eigenvalues.min() > 0, name
        assert eigenvalues[0] + eigenvalues[1] >= eigenvalues[2] - 1e-12, name
    # Preserve the exported total; this is not a measurement of the robot.
    assert np.isclose(mass, 1.783948135846457, atol=1e-12, rtol=0)


@pytest.mark.parametrize('name', SEATS)
def test_axes_limits_and_circular_seats(name):
    x, z, sign = SEATS[name]
    joint = JOINTS[name]
    assert joint.get('type') == 'revolute'
    assert {j.get('name') for j in JOINTS.values() if j.get('type') != 'fixed'} == set(SEATS)
    child = joint.find('child').get('link')
    frame = frames()[child]
    np.testing.assert_allclose(frame[:3, 3], CAD_TO_ROS @ [x, -.0255, z], atol=1e-10)
    np.testing.assert_allclose(frame[:3, :3] @ vector(joint.find('axis').get('xyz')),
                               [0, -sign, 0], atol=1e-10)
    limit = {k: float(v) for k, v in joint.find('limit').attrib.items()}
    assert limit == {'lower': -.05, 'upper': .05, 'effort': .5, 'velocity': .1}
    # The joint line must pass through the actual 5 mm circular seat in the STL.
    points = vertices(LINKS[child])
    radii = np.linalg.norm(points[:, :2] - [x, -.0255], axis=1)
    assert np.count_nonzero(np.isclose(radii, .005 if name in list(SEATS)[:4] else .0052,
                                       atol=2e-7, rtol=0)) >= 25


@pytest.mark.parametrize('name', SEATS)
@pytest.mark.parametrize('angle', [-.05, .05])
def test_signed_motion_about_geometric_pivot(name, angle):
    zero, moved = frames(), frames({name: angle})
    root = JOINTS[name].find('child').get('link')
    descendants = {root}
    for _ in LINKS:
        for joint in JOINTS.values():
            if joint.find('parent').get('link') in descendants:
                descendants.add(joint.find('child').get('link'))
    x, z, sign = SEATS[name]
    pivot = CAD_TO_ROS @ [x, -.0255, z]
    turn = rotation([0, -sign, 0], angle)
    np.testing.assert_allclose(moved[root][:3, 3], pivot, atol=1e-10)
    for child, link in LINKS.items():
        if link.find('visual') is None:
            continue
        points = vertices(link)[::20]
        homogeneous = np.column_stack((points, np.ones(len(points))))
        before = (zero[child] @ origin(link.find('visual')) @ homogeneous.T).T[:, :3]
        after = (moved[child] @ origin(link.find('visual')) @ homogeneous.T).T[:, :3]
        expected = (turn @ (before - pivot).T).T + pivot if child in descendants else before
        np.testing.assert_allclose(after, expected, atol=1e-10)
