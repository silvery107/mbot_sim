import math
from pathlib import Path
from types import SimpleNamespace as NS

from mbot_sim_tools.checks import check_recording, FAIL, format_table, PASS, passed, WARN
from mbot_sim_tools.extract_contract import build_contract, dump_contract
from mbot_sim_tools.recording import (IMU, LASER_SCAN, ODOMETRY, PublisherInfo, Recording,
                                      TF_MESSAGE)
import pytest
import yaml

CONTRACT = Path(__file__).resolve().parents[1] / 'contract' / 'maze1_contract.yaml'
T0 = 1.7e9


def _stamp(t):
    sec = math.floor(t)
    return NS(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def _header(t, frame):
    return NS(stamp=_stamp(t), frame_id=frame)


def _odom(t, frame, cov):
    return NS(header=_header(t, frame), child_frame_id='base_footprint',
              pose=NS(covariance=[cov] * 36), twist=NS(covariance=[0.0] * 36))


def _imu(t, accel_z):
    zeros = [0.0] * 9
    return NS(header=_header(t, 'base_link'), linear_acceleration=NS(z=accel_z),
              orientation_covariance=zeros, angular_velocity_covariance=zeros,
              linear_acceleration_covariance=zeros)


def _scan(t, n, scan_time):
    return NS(header=_header(t, 'lidar_link'), angle_min=-math.pi, angle_max=math.pi,
              angle_increment=2 * math.pi / (n - 1), range_min=0.05, range_max=12.0,
              scan_time=scan_time, time_increment=scan_time / (n - 1),
              ranges=[1.0] * (n - 80) + [math.inf] * 80, intensities=[47.0] * n)


def _tf(t, edges):
    return NS(transforms=[
        NS(header=_header(t, parent), child_frame_id=child,
           transform=NS(translation=NS(x=xyz[0], y=xyz[1], z=xyz[2]),
                        rotation=NS(x=q[0], y=q[1], z=q[2], w=q[3])))
        for parent, child, xyz, q in edges])


def _yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


IDENTITY = (0.0, 0.0, 0.0, 1.0)
CAMERA_Q = (-0.499999841, 0.499601837, -0.499999841, 0.500398163)


def sim_recording(duration=10.0, odom_hz=25.0, imu_hz=100.0, scan_period=0.0975, lag=0.1,
                  wheel_hz=10.0, odom_frame='odom', odom_cov=0.0, accel_z=-9.8, num_beams=1080,
                  scan_time=0.0975, scan_reliability='reliable', lidar_yaw=3.14,
                  extra_odom_publisher=False, second_odom_tf=False, extra_edges=()):
    """Return a Recording of what the sim publishes with the DESIGN.md defaults."""
    rec = Recording()
    rec.publishers = {
        '/odom': [PublisherInfo('/mbot_control_node', ODOMETRY, 'reliable', 'volatile')],
        '/imu': [PublisherInfo('/mbot_control_node', IMU, 'best_effort', 'volatile')],
        '/scan': [PublisherInfo('/sllidar_node', LASER_SCAN, scan_reliability, 'volatile')],
        '/tf': [PublisherInfo('/mbot_control_node', TF_MESSAGE, 'reliable', 'volatile'),
                PublisherInfo('/robot_state_publisher', TF_MESSAGE, 'reliable', 'volatile')],
        '/tf_static': [PublisherInfo('/robot_state_publisher', TF_MESSAGE, 'reliable',
                                     'transient_local')],
    }
    if extra_odom_publisher:
        rec.publishers['/odom'].append(
            PublisherInfo('/ros_gz_bridge', ODOMETRY, 'reliable', 'volatile'))

    rec.add('/tf_static', TF_MESSAGE, _tf(T0, [
        ('base_footprint', 'base_link', (0.0, 0.0, 0.042), IDENTITY),
        ('base_link', 'camera', (0.05751, 0.0, 0.02936), CAMERA_Q),
        ('base_link', 'lidar_link', (0.0, 0.0, 0.14179), _yaw_q(lidar_yaw))]), T0)
    for k in range(int(duration * odom_hz)):
        t = T0 + k / odom_hz
        rec.add('/odom', ODOMETRY, _odom(t, odom_frame, odom_cov), t + 0.001)
        rec.add('/tf', TF_MESSAGE, _tf(t, [('odom', 'base_footprint', (0, 0, 0), IDENTITY)]),
                t + 0.001)
        if second_odom_tf:  # e.g. the Gazebo DiffDrive TF bridged by mistake
            late = _tf(t - 0.03, [('odom', 'base_footprint', (0, 0, 0), IDENTITY)])
            rec.add('/tf', TF_MESSAGE, late, t + 0.002)
    for k in range(int(duration * imu_hz)):
        t = T0 + k / imu_hz
        rec.add('/imu', IMU, _imu(t, accel_z), t + 0.001)
    for k in range(int(duration / scan_period)):
        t = T0 + k * scan_period
        rec.add('/scan', LASER_SCAN, _scan(t, num_beams, scan_time), t + lag)
    for k in range(int(duration * wheel_hz)):
        t = T0 + k / wheel_hz
        edges = [('base_link', 'left_wheel_link', (0, 0.085, 0), IDENTITY),
                 ('base_link', 'right_wheel_link', (0, -0.085, 0), IDENTITY)]
        edges += [(p, c, (0, 0, 0), IDENTITY) for p, c in extra_edges]
        rec.add('/tf', TF_MESSAGE, _tf(t, edges), t + 0.001)
    return rec


@pytest.fixture(scope='module')
def contract():
    return yaml.safe_load(CONTRACT.read_text())


def _status(checks, name):
    return next(c.status for c in checks if c.name == name)


def test_committed_contract_accepts_nominal_sim(contract):
    checks = check_recording(contract, sim_recording())
    assert [c for c in checks if c.status != PASS] == []
    assert 'CONTRACT PASS' in format_table(checks)


def test_extracted_contract_round_trip():
    reference = sim_recording(odom_hz=23.6, imu_hz=94.5)
    contract = yaml.safe_load(dump_contract(build_contract(reference, {'bag': 'synthetic'})))
    assert contract['topics']['/odom']['rate_hz']['nominal'] == pytest.approx(23.6, rel=1e-3)
    assert contract['topics']['/scan']['scan']['no_return_value'] == math.inf
    assert [d['child'] for d in contract['tf']['dynamic']] == [
        'left_wheel_link', 'right_wheel_link', 'base_footprint']
    assert passed(check_recording(contract, reference))


@pytest.mark.parametrize('failing_check, overrides', [
    ('/odom frame_id', {'odom_frame': 'world'}),
    ('/odom covariance', {'odom_cov': 0.1}),
    ('/odom rate [Hz]', {'odom_hz': 15.0}),
    ('/odom publishers', {'extra_odom_publisher': True}),
    ('/scan QoS', {'scan_reliability': 'best_effort'}),
    ('/scan num_ranges', {'num_beams': 720}),
    ('/scan scan_time median', {'scan_time': 0.0}),
    ('/scan receive_lag_s median', {'lag': 0.0}),
    ('/scan rate [Hz]', {'scan_period': 0.125}),
    ('/imu accel z median [m/s^2]', {'accel_z': 9.8}),
    ('tf odom -> base_footprint single publisher', {'second_odom_tf': True}),
    ('tf_static base_link -> lidar_link', {'lidar_yaw': 0.0}),
    ('tf tree', {'extra_edges': [('world', 'base_footprint')]}),
])
def test_contract_violations_fail(contract, failing_check, overrides):
    checks = check_recording(contract, sim_recording(**overrides))
    assert _status(checks, failing_check) == FAIL
    assert not passed(checks)


def test_extra_edge_is_a_warning(contract):
    checks = check_recording(contract, sim_recording(extra_edges=[('odom', 'gz_base')]))
    assert _status(checks, 'tf extra dynamic edges') == WARN
    assert passed(checks)


def test_missing_topic_fails(contract):
    rec = sim_recording()
    del rec.publishers['/scan']
    rec.recv.pop('/scan')
    rec.scans.clear()
    checks = check_recording(contract, rec)
    assert _status(checks, '/scan type') == FAIL
    assert _status(checks, '/scan messages') == FAIL
    assert not any(c.name == '/scan rate [Hz]' for c in checks)
