"""Pure helpers of mbot_sim_bench: Gazebo clock parsing, CPU accounting, scenarios."""

from mbot_sim_tools.bench import (
    Clock, cpu_usage, group_of, parse_clock, parse_step, physics_request, proc_ticks,
    rtf_between, SCENARIOS, summarize_groups)
import pytest

# `gz topic -e -t /world/<w>/stats` prints nested messages over several lines.
STATS_MULTILINE = """sim_time {
  sec: 50
  nsec: 231000000
}
real_time {
  sec: 51
  nsec: 776173020
}
iterations: 50231
real_time_factor: 0.999996000016
step_size {
  nsec: 5000000
}
"""

STATS_ONE_LINE = """sim_time { sec: 12 nsec: 3000000 }
real_time { sec: 12 nsec: 52000000 }
step_size { nsec: 1000000 }
"""


def test_parse_clock_multiline():
    clock = parse_clock(STATS_MULTILINE)
    assert clock.sim == pytest.approx(50.231)
    assert clock.real == pytest.approx(51.776173020)


def test_parse_clock_one_line_and_missing():
    assert parse_clock(STATS_ONE_LINE) == Clock(sim=pytest.approx(12.003),
                                                real=pytest.approx(12.052))
    assert parse_clock('') is None
    assert parse_clock('real_time_factor: 1.0') is None


def test_parse_clock_without_nsec():
    """Protobuf text format leaves out fields that are zero."""
    clock = parse_clock('sim_time {\n  sec: 7\n}\nreal_time {\n  sec: 8\n  nsec: 5\n}\n')
    assert clock.sim == pytest.approx(7.0) and clock.real == pytest.approx(8.000000005)


def test_parse_step():
    assert parse_step(STATS_MULTILINE) == pytest.approx(0.005)
    assert parse_step(STATS_ONE_LINE) == pytest.approx(0.001)
    assert parse_step('') is None


def test_rtf_between():
    a, b = Clock(sim=10.0, real=20.0), Clock(sim=30.0, real=22.0)
    assert rtf_between(a, b) == pytest.approx(10.0)
    assert rtf_between(a, Clock(sim=11.0, real=20.0)) is None


def test_proc_ticks_handles_spaces_in_the_name():
    # pid (comm) state ppid pgrp session tty tpgid flags minflt cminflt majflt cmajflt utime stime
    line = '4242 (gz sim (x)) S 1 2 3 0 -1 4194560 10 0 0 0 150 25 0 0 20 0 9 0 100'
    assert proc_ticks(line) == 175


def test_cpu_usage_in_percent_of_one_core():
    before = {'1': (100, 'gz sim -s -r world.sdf'), '2': (50, 'rviz2'), '3': (0, 'gone')}
    after = {'1': (300, 'gz sim -s -r world.sdf'), '2': (60, 'rviz2'), '4': (999, 'new')}
    rows = cpu_usage(before, after, seconds=2.0, hz=100)
    assert rows == [(100.0, '1', 'gz sim -s -r world.sdf'), (5.0, '2', 'rviz2')]


@pytest.mark.parametrize('cmd, group', [
    ('gz sim -s -r /tmp/mbot_sim/maze1/world.sdf', 'gazebo server'),
    ('gz sim -g --gui-config /tmp/mbot_sim/maze1/gui.config', 'gazebo window'),
    ('/opt/ros/jazzy/lib/rviz2/rviz2 -d sim.rviz --ros-args', 'rviz'),
    ('/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge --ros-args', 'sim drivers'),
    ('/opt/mbot_ws/install/lib/mbot_sim_emulators/lidar_emulator --ros-args', 'sim drivers'),
    ('/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node --ros-args', 'course stack'),
    ('/opt/ros/jazzy/lib/nav2_controller/controller_server --ros-args', 'course stack'),
    ('/usr/bin/python3 /opt/mbot_ws/install/lib/mbot_navigation/'
     'bruteforce_frontier_explorer.py', 'course stack'),
    ('/opt/ros/jazzy/lib/apriltag_ros/apriltag_node --ros-args', 'course stack'),
    ('/usr/bin/python3 /usr/bin/ros2 launch mbot_sim_gazebo sim_bringup.launch.py', 'other'),
])
def test_group_of(cmd, group):
    assert group_of(cmd) == group


def test_summarize_groups():
    rows = [(150.0, '1', 'gz sim -s -r w.sdf'), (40.0, '2', 'rviz2 -d x'),
            (10.0, '3', 'gz sim -g --gui-config g'), (5.0, '4', 'rviz2 -d y')]
    assert summarize_groups(rows) == [('gazebo server', 150.0), ('rviz', 45.0),
                                      ('gazebo window', 10.0)]


def test_physics_request():
    assert physics_request(0.005, 1000) == 'max_step_size: 0.005 real_time_factor: 1000'
    assert physics_request(0.001, 1.0) == 'max_step_size: 0.001 real_time_factor: 1'


def test_scenarios():
    """The headless scenario checks capacity with the lock off, the full one real time."""
    assert SCENARIOS['headless'].unlock and SCENARIOS['headless'].min_rtf == 10.0
    assert not SCENARIOS['full'].unlock and SCENARIOS['full'].min_rtf == 0.999
