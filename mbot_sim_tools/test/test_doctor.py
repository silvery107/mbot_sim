from mbot_sim_tools.doctor import check_ros_env, OK, parse_glxinfo, parse_rtf, WARN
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
