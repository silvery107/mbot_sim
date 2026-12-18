from mbot_sim_tools.doctor import (
    camera_findings, CAMERA_STAGES, check_ros_env, INFO, OK, parse_glxinfo, parse_rtf,
    published_topics, rate_topics, renderer_finding, WARN)
from mbot_sim_tools.recording import PublisherInfo, Recording
from mbot_sim_tools.stats import rate_stats
import numpy as np
import pytest

STATS = """header {
  stamp { sec: 12 nsec: 3000000 }
  data { key: "world" value: "maze1" }
}
sim_time { sec: 12 nsec: 3000000 }
real_time { sec: 12 nsec: 52000000 }
iterations: 12003
real_time_factor: 0.98765
step_size { nsec: 1000000 }
"""


def test_parse_rtf():
    assert parse_rtf(STATS) == pytest.approx(0.98765)
    assert parse_rtf('real_time_factor: 1e-01') == pytest.approx(0.1)
    assert parse_rtf('') is None


def test_parse_glxinfo():
    text = ('name of display: :0\ndirect rendering: Yes\n'
            'OpenGL renderer string: llvmpipe (LLVM 15.0.7, 256 bits)\n')
    assert parse_glxinfo(text) == 'llvmpipe (LLVM 15.0.7, 256 bits)'
    assert parse_glxinfo('Error: unable to open display') is None


def _levels(env):
    return [f.level for f in check_ros_env(env)]


def test_ros_env_container_defaults_are_ok():
    env = {'ROS_DISTRO': 'jazzy', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
    assert _levels(env) == [OK, OK, OK]


def test_ros_env_shared_network_warns():
    assert _levels({'ROS_DISTRO': 'jazzy'}) == [OK, WARN, WARN]
    assert _levels({'ROS_DISTRO': 'jazzy', 'ROS_DOMAIN_ID': '42'}) == [OK, WARN, OK]


def test_ros_env_other_settings():
    assert _levels({'ROS_DISTRO': 'humble', 'ROS_LOCALHOST_ONLY': '1'}) == [WARN, OK, OK]
    assert _levels({'ROS_DISTRO': 'jazzy', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                    'ROS_DOMAIN_ID': 'abc'}) == [OK, OK, WARN]
    assert _levels({}) == [WARN, WARN, WARN]


def _rate(hz, seconds=5.0):
    return rate_stats(np.arange(0.0, seconds, 1.0 / hz))


def test_camera_stages_in_order():
    """Camera driver, rectification, AprilTag detection: where frames get lost."""
    assert [topic for topic, _type, _hz in CAMERA_STAGES] == [
        '/camera/image_raw', '/image_rect', '/detections']


def test_camera_stage_rates():
    rates = {'/camera/image_raw': _rate(10), '/image_rect': _rate(4), '/detections': None}
    graph = {'/camera/image_raw', '/image_rect'}
    findings = camera_findings(rates, graph, 5.0)
    assert [f.level for f in findings] == [OK, WARN, INFO]
    assert '/image_rect at 4' in findings[1].message
    assert 'sim_apriltag' in findings[2].message


def test_camera_stage_without_messages_warns():
    rates = {'/camera/image_raw': None, '/image_rect': None, '/detections': None}
    findings = camera_findings(rates, {'/camera/image_raw'}, 5.0)
    assert findings[0].level == WARN and 'no /camera/image_raw messages' in findings[0].message


def test_no_camera_is_one_note():
    findings = camera_findings({}, {'/scan', '/odom'}, 5.0)
    assert [f.level for f in findings] == [INFO]
    assert 'camera:=true' in findings[0].message


def test_rate_topics_take_camera_stages_raw():
    """Only arrival times are needed: deserializing 0.9 MB images loses frames in Python."""
    topics = rate_topics()
    assert {'/scan', '/odom'} <= set(topics)
    for topic, _type, _hz in CAMERA_STAGES:
        assert topics[topic]['raw'] is True
        # Best effort over UDP drops a whole image when one fragment is lost.
        assert topics[topic]['reliability'] == 'reliable'
    assert not topics['/scan'].get('raw') and not topics['/odom'].get('raw')


def test_software_rendering_is_a_note_not_a_warning():
    """Software rendering holds real time on 8 cores with both windows and the camera."""
    finding = renderer_finding('llvmpipe (LLVM 20.1.2, 256 bits)')
    assert finding.level == INFO and 'CPU' in finding.message
    assert renderer_finding('NVIDIA GeForce RTX 4090/PCIe/SSE2').level == OK
    assert renderer_finding(None).level == INFO


def test_own_subscriptions_do_not_make_a_camera():
    """The doctor's own subscriptions put the camera topics in the graph: only publishers count."""
    rec = Recording()
    rec.graph_topics = {'/scan', '/odom', '/camera/image_raw', '/image_rect', '/detections'}
    rec.publishers = {
        '/scan': [PublisherInfo('/sllidar_node', 'sensor_msgs/msg/LaserScan', 'reliable',
                                'volatile')],
        '/camera/image_raw': [], '/image_rect': [], '/detections': []}
    assert published_topics(rec) == {'/scan'}
    findings = camera_findings({}, published_topics(rec), 5.0)
    assert [f.level for f in findings] == [INFO]


def test_camera_stage_threshold():
    """Busy machines pass 8.2 to 8.6 Hz through rectification. A broken stage is far lower."""
    published = {topic for topic, _type, _hz in CAMERA_STAGES}
    rates = {'/camera/image_raw': _rate(9.6), '/image_rect': _rate(8.3), '/detections': _rate(5)}
    assert [f.level for f in camera_findings(rates, published, 5.0)] == [OK, OK, WARN]
