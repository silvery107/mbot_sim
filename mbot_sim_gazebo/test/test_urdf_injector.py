"""URDF injector on the real mbot_description xacro output."""

from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from mbot_sim_gazebo.urdf_injector import (
    BASE_RADIUS, inject, InjectOptions, true_geometry, WHEEL_RADIUS)
import numpy as np
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
VARIANTS = [
    {},
    {'camera': True},
    {'visual': 'mesh', 'seed': 7},
    {'camera': True, 'visual': 'mesh', 'geometry_error': 0.0},
]


def parse(xml):
    return ET.fromstring(xml)


def links(robot):
    return {link.get('name'): link for link in robot.findall('link')}


def joints(robot):
    return {joint.get('name'): joint for joint in robot.findall('joint')}


def floats(text):
    return [float(v) for v in text.split()]


def gazebo(robot, reference=None):
    blocks = [g for g in robot.findall('gazebo') if g.get('reference') == reference]
    assert len(blocks) == 1, f'expected one <gazebo> block for {reference}'
    return blocks[0]


def plugin(robot, name):
    found = gazebo(robot).findall(f"plugin[@name='gz::sim::systems::{name}']")
    assert len(found) == 1
    return found[0]


@pytest.mark.parametrize('options', VARIANTS)
def test_original_links_and_joints_are_preserved(mbot_urdf, options):
    original, injected = parse(mbot_urdf), parse(inject(mbot_urdf, **options))
    assert injected.get('name') == original.get('name') == 'mbot'
    assert set(links(original)) <= set(links(injected))
    new_joints = joints(injected)
    for name, joint in joints(original).items():
        assert name in new_joints
        new = new_joints[name]
        assert new.get('type') == joint.get('type')
        assert new.find('parent').get('link') == joint.find('parent').get('link')
        assert new.find('child').get('link') == joint.find('child').get('link')
        assert new.find('origin').get('rpy') == joint.find('origin').get('rpy')
        if joint.find('axis') is not None:
            assert new.find('axis').get('xyz') == joint.find('axis').get('xyz')
        if name not in ('left_wheel_joint', 'right_wheel_joint'):
            assert new.find('origin').get('xyz') == joint.find('origin').get('xyz')


@pytest.mark.parametrize('options', VARIANTS)
def test_links_with_geometry_have_valid_inertials(mbot_urdf, options):
    robot = parse(inject(mbot_urdf, **options))
    total = 0.0
    for name, link in links(robot).items():
        inertial = link.find('inertial')
        has_geometry = link.find('visual') is not None or link.find('collision') is not None
        if has_geometry:
            assert inertial is not None, f'{name} has geometry but no inertial'
        if inertial is None:
            continue
        mass = float(inertial.find('mass').get('value'))
        assert mass > 0.0
        total += mass
        i = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
        matrix = np.array([[i['ixx'], i['ixy'], i['ixz']],
                           [i['ixy'], i['iyy'], i['iyz']],
                           [i['ixz'], i['iyz'], i['izz']]])
        eigenvalues = np.linalg.eigvalsh(matrix)
        assert eigenvalues.min() > 0.0, f'{name} inertia is not positive definite'
        a, b, c = sorted(eigenvalues)
        assert a + b >= c * (1 - 1e-9), f'{name} violates the triangle inequality'
    assert total == pytest.approx(1.11, abs=0.01)   # chassis 1.0, wheels 2 x 0.05, caster 0.01


def test_corrected_collisions(mbot_urdf):
    robot = parse(inject(mbot_urdf, seed=3))
    geometry = true_geometry(3, 0.01)
    base = links(robot)['base_link']
    (collision,) = base.findall('collision')
    assert floats(collision.find('geometry/box').get('size')) == [0.195, 0.13, 0.08]
    assert floats(collision.find('origin').get('xyz')) == [-0.0325, 0.0, 0.01]
    for side, radius in (('left', geometry.left_wheel_radius),
                         ('right', geometry.right_wheel_radius)):
        (collision,) = links(robot)[f'{side}_wheel_link'].findall('collision')
        sphere = collision.find('geometry/sphere')
        assert float(sphere.get('radius')) == pytest.approx(radius, abs=1e-6)
        assert floats(collision.find('origin').get('xyz')) == [0.0, 0.0, 0.0]


def test_caster(mbot_urdf):
    robot = parse(inject(mbot_urdf))
    caster = links(robot)['caster_link']
    assert float(caster.find('collision/geometry/sphere').get('radius')) == 0.012
    assert float(caster.find('inertial/mass').get('value')) == 0.01
    joint = joints(robot)['caster_joint']
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'base_link'
    assert floats(joint.find('origin').get('xyz')) == [-0.11, 0.0, -0.03]
    friction = gazebo(robot, 'caster_link')
    assert float(friction.find('mu1').text) == float(friction.find('mu2').text) == 0.0
    assert gazebo(robot, 'caster_joint').find('preserveFixedJoint').text == 'true'
    for wheel in ('left_wheel_link', 'right_wheel_link'):
        friction = gazebo(robot, wheel)
        assert float(friction.find('mu1').text) == float(friction.find('mu2').text) == 1.0


def test_wheel_joints(mbot_urdf):
    robot = parse(inject(mbot_urdf, seed=5))
    geometry = true_geometry(5, 0.01)
    for name, sign in (('left_wheel_joint', 1.0), ('right_wheel_joint', -1.0)):
        joint = joints(robot)[name]
        assert joint.get('type') == 'continuous'
        x, y, z = floats(joint.find('origin').get('xyz'))
        assert (x, z) == (0.0, 0.0)
        assert y == pytest.approx(sign * geometry.base_radius, abs=1e-6)
        assert joint.find('limit').attrib == {'effort': '10', 'velocity': '40'}
        assert 0.0 < float(joint.find('dynamics').get('damping')) <= 0.01


def test_geometry_perturbation():
    assert true_geometry(4, 0.01) == true_geometry(4, 0.01)
    assert true_geometry(4, 0.01) != true_geometry(5, 0.01)
    nominal = true_geometry(4, 0.0)
    assert (nominal.left_wheel_radius, nominal.right_wheel_radius, nominal.base_radius) == (
        WHEEL_RADIUS, WHEEL_RADIUS, BASE_RADIUS)
    for seed in range(200):
        g = true_geometry(seed, 0.01)
        for value, reference in ((g.left_wheel_radius, WHEEL_RADIUS),
                                 (g.right_wheel_radius, WHEEL_RADIUS),
                                 (g.base_radius, BASE_RADIUS)):
            assert abs(value / reference - 1.0) <= 0.01


def test_systems_use_nominal_geometry(mbot_urdf):
    robot = parse(inject(mbot_urdf, seed=11, geometry_error=0.02))
    diff_drive = plugin(robot, 'DiffDrive')
    assert diff_drive.get('filename') == 'gz-sim-diff-drive-system'
    expected = {
        'left_joint': 'left_wheel_joint',
        'right_joint': 'right_wheel_joint',
        'topic': '/model/mbot/cmd_vel',
        'odom_topic': '/model/mbot/diff_drive/odometry',
        'tf_topic': '/model/mbot/diff_drive/tf',
        'frame_id': 'odom',
        'child_frame_id': 'base_footprint',
    }
    for key, value in expected.items():
        assert diff_drive.find(key).text == value
    assert float(diff_drive.find('wheel_separation').text) == pytest.approx(2 * BASE_RADIUS)
    assert float(diff_drive.find('wheel_radius').text) == pytest.approx(WHEEL_RADIUS)

    joint_states = plugin(robot, 'JointStatePublisher')
    assert joint_states.get('filename') == 'gz-sim-joint-state-publisher-system'
    assert [e.text for e in joint_states.findall('joint_name')] == [
        'left_wheel_joint', 'right_wheel_joint']
    assert joint_states.find('update_rate').text == '200'

    odometry = plugin(robot, 'OdometryPublisher')
    assert odometry.get('filename') == 'gz-sim-odometry-publisher-system'
    assert {e.tag: e.text for e in odometry} == {
        'odom_frame': 'odom',
        'robot_base_frame': 'base_footprint',
        'odom_publish_frequency': '200',
        'odom_topic': '/model/mbot/odometry',
        'dimensions': '2',
    }


def test_imu_sensor(mbot_urdf):
    robot = parse(inject(mbot_urdf))
    (sensor,) = gazebo(robot, 'base_link').findall('sensor')
    assert (sensor.get('name'), sensor.get('type')) == ('imu', 'imu')
    assert {e.tag: e.text for e in sensor} == {
        'always_on': 'true',
        'update_rate': '100',
        'topic': '/model/mbot/imu',
        'gz_frame_id': 'base_link',
    }


def test_no_camera_by_default(mbot_urdf):
    robot = parse(inject(mbot_urdf))
    assert 'camera_gz' not in links(robot)
    assert 'camera_joint_gz' not in joints(robot)
    assert not [s for s in robot.iter('sensor') if s.get('type') == 'camera']


def test_camera_sensor(mbot_urdf):
    robot = parse(inject(mbot_urdf, camera=True))
    camera_joint = joints(robot)['camera_joint']
    joint = joints(robot)['camera_joint_gz']
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == camera_joint.find('parent').get('link')
    assert joint.find('child').get('link') == 'camera_gz'
    camera_xyz = floats(camera_joint.find('origin').get('xyz'))
    assert floats(joint.find('origin').get('xyz')) == camera_xyz
    assert floats(joint.find('origin').get('rpy')) == [0.0, 0.0, 0.0]
    assert gazebo(robot, 'camera_joint_gz').find('preserveFixedJoint').text == 'true'

    (sensor,) = gazebo(robot, 'camera_gz').findall('sensor')
    assert (sensor.get('name'), sensor.get('type')) == ('camera', 'camera')
    assert sensor.find('always_on').text == 'true'
    assert sensor.find('update_rate').text == '10'
    assert sensor.find('topic').text == '/camera/image_raw'
    assert sensor.find('gz_frame_id').text == 'camera'
    camera = sensor.find('camera')
    assert camera.find('camera_info_topic').text == '/camera/camera_info'
    assert camera.find('optical_frame_id').text == 'camera'
    assert float(camera.find('horizontal_fov').text) == pytest.approx(1.085)
    assert [camera.find(f'image/{k}').text for k in ('width', 'height', 'format')] == [
        '640', '480', 'R8G8B8']
    # No multisampling: in software rendering it multiplies the cost of each frame.
    assert camera.find('image/anti_aliasing').text == '0'
    assert [float(camera.find(f'clip/{k}').text) for k in ('near', 'far')] == [0.01, 10.0]
    assert camera.find('noise/type').text == 'gaussian'
    assert float(camera.find('noise/stddev').text) == pytest.approx(0.007)

    wide = parse(inject(mbot_urdf, camera=True, camera_hfov=1.3))
    assert float(next(wide.iter('horizontal_fov')).text) == pytest.approx(1.3)


def test_visual_modes(mbot_urdf):
    def meshes(robot, link):
        return [m.get('filename') for m in links(robot)[link].iter('mesh')]

    simple = parse(inject(mbot_urdf, visual='simple'))
    mesh = parse(inject(mbot_urdf, visual='mesh'))
    assert meshes(simple, 'base_link') == []
    assert simple.find("link[@name='base_link']/visual/geometry/box") is not None
    meshes_dir = 'package://mbot_description/meshes'
    assert meshes(mesh, 'base_link') == [f'{meshes_dir}/mbot-classic-simplied.dae']
    for robot in (simple, mesh):
        assert meshes(robot, 'left_wheel_link') == [f'{meshes_dir}/wheel_l.stl']


def test_mesh_visual_uses_the_simplified_chassis(mbot_urdf):
    """The Gazebo window draws a lighter copy of the chassis mesh, the wheels stay."""
    robot = parse(inject(mbot_urdf, visual='mesh', chassis_mesh='/tmp/w/meshes/chassis.dae'))
    base = [m.get('filename') for m in links(robot)['base_link'].iter('mesh')]
    assert base == ['file:///tmp/w/meshes/chassis.dae']
    wheel = [m.get('filename') for m in links(robot)['left_wheel_link'].iter('mesh')]
    assert wheel == ['package://mbot_description/meshes/wheel_l.stl']


@pytest.mark.parametrize('visual', ['simple', 'mesh'])
def test_the_wheels_are_black(mbot_urdf, visual):
    """mbot_description calls the wheels black but colours them 0.2 grey."""
    robot = parse(inject(mbot_urdf, visual=visual))
    for name in ('left_wheel_link', 'right_wheel_link'):
        colors = [floats(c.get('rgba')) for c in links(robot)[name].iter('color')]
        assert len(colors) == 1 and max(colors[0][:3]) <= 0.1, name


def test_option_forms_agree(mbot_urdf):
    expected = inject(mbot_urdf, InjectOptions(seed=3, camera=True))
    assert inject(mbot_urdf, {'seed': 3, 'camera': True}) == expected
    assert inject(mbot_urdf, seed=3, camera=True) == expected
    assert inject(mbot_urdf, InjectOptions(seed=9), seed=3, camera=True) == expected
    assert inject(mbot_urdf, seed=3) != expected


@pytest.mark.parametrize('kwargs,error', [
    ({'visual': 'fancy'}, ValueError),
    ({'geometry_error': -0.1}, ValueError),
    ({'camera_hfov': 4.0}, ValueError),
    ({'colour': 'red'}, TypeError),
])
def test_invalid_options(mbot_urdf, kwargs, error):
    with pytest.raises(error):
        inject(mbot_urdf, **kwargs)


def test_missing_or_clashing_names_are_reported(mbot_urdf):
    with pytest.raises(ValueError, match='no link'):
        inject('<robot name="r"><link name="base_link"/></robot>')
    with pytest.raises(ValueError, match='expected a <robot>'):
        inject('<model/>')
    clashing = mbot_urdf.replace('</robot>', '<link name="caster_link"/></robot>')
    with pytest.raises(ValueError, match='caster_link'):
        inject(clashing)


@pytest.mark.parametrize('options', VARIANTS)
def test_check_urdf_accepts_the_result(mbot_urdf, check_urdf, tmp_path, options):
    path = tmp_path / 'mbot.urdf'
    path.write_text(inject(mbot_urdf, **options))
    result = subprocess.run([*check_urdf, str(path)], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Successfully Parsed XML' in result.stdout
    assert 'root Link: base_footprint' in result.stdout


def test_make_sim_urdf_cli(mbot_urdf, tmp_path, script_env):
    source, output = tmp_path / 'in.urdf', tmp_path / 'out.urdf'
    source.write_text(mbot_urdf)
    result = subprocess.run(
        [sys.executable, str(PACKAGE_ROOT / 'scripts' / 'make_sim_urdf'), str(source),
         '-o', str(output), '--seed', '2', '--camera'],
        capture_output=True, text=True, env=script_env, timeout=120)
    assert result.returncode == 0, result.stderr
    assert output.read_text() == inject(mbot_urdf, seed=2, camera=True)

    result = subprocess.run(
        [sys.executable, str(PACKAGE_ROOT / 'scripts' / 'make_sim_urdf'), '-'],
        input=mbot_urdf, capture_output=True, text=True, env=script_env, timeout=120)
    assert result.returncode == 0, result.stderr
    assert result.stdout == inject(mbot_urdf)

    result = subprocess.run(
        [sys.executable, str(PACKAGE_ROOT / 'scripts' / 'make_sim_urdf'),
         str(tmp_path / 'no.urdf')],
        capture_output=True, text=True, env=script_env, timeout=120)
    assert result.returncode == 1 and 'error' in result.stderr
