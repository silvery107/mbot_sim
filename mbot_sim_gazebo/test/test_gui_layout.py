"""Window layout of the Gazebo and RViz windows started by sim_bringup."""

import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from mbot_sim_gazebo.gui_layout import (
    Area, bounds_in_frame, DEFAULT_MONITOR, gazebo_camera_pose, parse_xrandr,
    rviz_window_state, split_monitor, wall_bounds, write_gazebo_gui_config,
    write_rviz_config)
from mbot_sim_gazebo.world_builder import write_pgm
import numpy as np
import pytest
import yaml

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
RVIZ_DIR = PACKAGE_ROOT / 'rviz'

XRANDR_TWO_MONITORS = """\
Screen 0: minimum 8 x 8, current 7424 x 4096, maximum 32767 x 32767
HDMI-0 disconnected (normal left inverted right x axis y axis)
DP-0 connected 2304x4096+0+0 left (normal left inverted right x axis y axis) 597mm x 336mm
   2560x1440    144.00*+ 165.00
DP-2 connected primary 5120x2880+2304+359 (normal left inverted right x axis y axis) 700mm x 400mm
   5120x2880     60.00*+
"""


def test_xrandr_primary_monitor():
    assert parse_xrandr(XRANDR_TWO_MONITORS) == Area(2304, 359, 5120, 2880)


def test_xrandr_first_connected_without_primary():
    text = XRANDR_TWO_MONITORS.replace('connected primary', 'connected')
    assert parse_xrandr(text) == Area(0, 0, 2304, 4096)


def test_xrandr_screen_only_and_garbage():
    assert parse_xrandr('Screen 0: minimum 1 x 1, current 1920 x 1080, maximum 8192') == \
        Area(0, 0, 1920, 1080)
    assert parse_xrandr('') is None


def test_split_monitor_halves_below_top_bar():
    left, right = split_monitor(Area(100, 50, 1921, 1080))
    assert left.x == 100 and right.x == left.x + left.width
    assert left.width + right.width == 1921
    assert left.y == right.y > 50 and left.height == right.height
    assert left.y + left.height < 50 + 1080


@pytest.fixture
def box_map(tmp_path):
    """Walls between x 1..3 m and y -1..1 m in a 5 x 4 m map at 0.05 m."""
    res = 0.05
    grid = np.full((80, 100), 254, dtype=np.uint8)    # rows from the top of the map
    origin = (-1.0, -2.0)
    for x in np.arange(1.0, 3.0, res / 2):
        for y in (-1.0, 0.95):
            grid[79 - int((y - origin[1]) / res), int((x - origin[0]) / res)] = 0
    write_pgm(tmp_path / 'gt.pgm', grid)
    (tmp_path / 'gt.yaml').write_text(yaml.safe_dump({
        'image': 'gt.pgm', 'resolution': res, 'origin': [*origin, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25}))
    return tmp_path / 'gt.yaml'


def test_wall_bounds(box_map):
    xmin, ymin, xmax, ymax = wall_bounds(box_map)
    assert all(isinstance(v, float) for v in (xmin, ymin, xmax, ymax))
    assert xmin == pytest.approx(1.0, abs=0.06) and xmax == pytest.approx(3.0, abs=0.06)
    assert ymin == pytest.approx(-1.0, abs=0.06) and ymax == pytest.approx(1.0, abs=0.06)


def test_bounds_in_frame():
    assert bounds_in_frame((1, 2, 3, 4), (0, 0, 0)) == pytest.approx((1, 2, 3, 4))
    # A frame turned by 90 degrees: world +y is frame +x.
    assert bounds_in_frame((1, 2, 3, 4), (1, 2, math.pi / 2)) == \
        pytest.approx((0, -2, 2, 0), abs=1e-9)


def test_gazebo_camera_looks_at_centre_from_south():
    """The camera stands south of the centre and looks north and down at it."""
    x, y, z, roll, pitch, yaw = gazebo_camera_pose((0, 0, 2, 2))
    assert x == pytest.approx(1) and y < 1 and z > 0
    assert yaw == pytest.approx(math.pi / 2) and 0 < pitch < math.pi / 2
    # The optical axis meets the ground at the world centre.
    assert y + z / math.tan(pitch) == pytest.approx(1, abs=1e-6)


def test_gazebo_gui_config(tmp_path):
    out = write_gazebo_gui_config(PACKAGE_ROOT / 'config' / 'gui.config.in',
                                  tmp_path / 'gui.config', Area(10, 20, 800, 600),
                                  (1, 2, 3, 0, 0.9, 1.5708))
    text = Path(out).read_text()
    assert '$' not in text
    # gz-gui reads a sequence of top-level elements, wrap them to parse.
    root = ET.fromstring('<root>' + text.split('?>', 1)[1] + '</root>')
    window = root.find('window')
    assert [window.find(k).text for k in ('position_x', 'position_y', 'width', 'height')] == \
        ['10', '20', '800', '600']
    assert window.find('dialog_on_exit').text == 'false'
    plugins = [p.get('filename') for p in root.findall('plugin')]
    assert 'MinimalScene' in plugins and 'EntityTree' not in plugins
    scene = next(p for p in root.findall('plugin') if p.get('filename') == 'MinimalScene')
    assert scene.find('camera_pose').text.split()[:3] == ['1.000', '2.000', '3.000']


def _parse_docks(state_hex):
    """Dock areas of a Qt 5 QMainWindow state: {area: (width, [panel names])}."""
    b = bytes.fromhex(state_hex)
    i = 0

    def take(fmt):
        nonlocal i
        v = struct.unpack_from(fmt, b, i)
        i += struct.calcsize(fmt)
        return v

    assert take('>ii') == (0xff, 0)
    assert take('>B') == (0xfd,)
    docks = {}
    for _ in range(take('>i')[0]):
        area, width, _height = take('>iii')
        assert take('>B') == (0xfc,)
        _orientation, count = take('>Bi')
        names = []
        for _ in range(count):
            assert take('>B') == (0xfb,)
            (n,) = take('>I')
            names.append(b[i:i + n].decode('utf-16-be'))
            i += n
            flags, *_ = take('>Biiii')
            assert flags == 1
        docks[area] = (width, names)
    return docks


def test_rviz_window_state():
    assert _parse_docks(rviz_window_state(1000, 800, None, 0)) == {}
    assert _parse_docks(rviz_window_state(1000, 800, 'Camera', 450)) == {0: (450, ['Camera'])}


@pytest.mark.parametrize('name', ['sim.rviz', 'sim_navigation.rviz'])
def test_rviz_config_view_fits_bounds(tmp_path, name):
    window = Area(960, 40, 960, 1000)
    out = write_rviz_config(RVIZ_DIR / name, tmp_path / name, window, (0, -2, 2, 0))
    config = yaml.safe_load(Path(out).read_text())
    assert config['Panels'] == []
    geometry = config['Window Geometry']
    assert (geometry['X'], geometry['Y'], geometry['Width'], geometry['Height']) == \
        (960, 40, 960, 1000)
    assert _parse_docks(geometry['QMainWindow State']) == {}
    view = config['Visualization Manager']['Views']['Current']
    assert (view['X'], view['Y']) == (1.0, -1.0)
    assert view['Class'] == 'rviz_default_plugins/TopDownOrtho'
    # The 2 m box fills most of the 960 px view, with a margin.
    assert 300 < view['Scale'] < 960 / 2


def test_rviz_camera_config_docks_camera_on_the_left(tmp_path):
    window = Area(0, 0, 1000, 900)
    out = write_rviz_config(RVIZ_DIR / 'sim_camera.rviz', tmp_path / 'c.rviz', window,
                            (0, 0, 2, 2))
    config = yaml.safe_load(Path(out).read_text())
    docks = _parse_docks(config['Window Geometry']['QMainWindow State'])
    assert list(docks) == [0] and docks[0][1] == ['Camera'] and 300 < docks[0][0] < 600
    # The view is fitted to the part of the window right of the camera image.
    assert config['Visualization Manager']['Views']['Current']['Scale'] < \
        (1000 - docks[0][0]) / 2


def test_rviz_navigation_config():
    config = yaml.safe_load((RVIZ_DIR / 'sim_navigation.rviz').read_text())
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    displays = {d['Name']: d for d in manager['Displays']}
    assert displays['ParticleCloud']['Topic']['Reliability Policy'] == 'Best Effort'
    assert displays['ParticleCloud']['Topic']['Value'] == '/particle_cloud'
    assert displays['Map']['Topic']['Durability Policy'] == 'Transient Local'
    assert displays['Plan']['Topic']['Value'] == '/plan'
    pose_tool = next(t for t in manager['Tools']
                     if t['Class'] == 'rviz_default_plugins/SetInitialPose')
    assert pose_tool['Covariance x'] < 0.05


def test_default_monitor_is_full_hd():
    assert DEFAULT_MONITOR == Area(0, 0, 1920, 1080)


@pytest.mark.parametrize('name, frame, has_pose_tool', [
    ('sim_camera.rviz', 'odom', False),
    ('sim_camera_map.rviz', 'map', True),
])
def test_rviz_camera_layouts(name, frame, has_pose_tool):
    """The demo layouts: same displays, odom (works before any map) or map frame."""
    manager = yaml.safe_load((RVIZ_DIR / name).read_text())['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == frame
    displays = {d['Name']: d for d in manager['Displays']}
    assert {'Map', 'LaserScan', 'RobotModel', 'ParticleCloud', 'Plan', 'Tags', 'Camera'} <= \
        set(displays)
    camera = displays['Camera']
    assert camera['Class'] == 'rviz_default_plugins/Camera'
    # Only the tag detections are drawn over the camera image, in front of it.
    assert camera['Visibility']['Tags'] is True and camera['Visibility']['Map'] is False
    assert camera['Image Rendering'] == 'background'
    assert displays['Tags']['Class'] == 'rviz_default_plugins/MarkerArray'
    assert displays['Tags']['Topic']['Value'] == '/sim/tag_markers'
    tools = [t['Class'] for t in manager['Tools']]
    assert ('rviz_default_plugins/SetInitialPose' in tools) == has_pose_tool
    assert 'rviz_default_plugins/SetGoal' in tools


def test_union_bounds_and_fixed_frame():
    from mbot_sim_gazebo.gui_layout import fixed_frame, union_bounds
    assert union_bounds((0, 0, 1, 1), (-0.5, 0.2, 0.8, 2)) == (-0.5, 0, 1, 2)
    assert fixed_frame(RVIZ_DIR / 'sim_camera.rviz') == 'odom'
    assert fixed_frame(RVIZ_DIR / 'sim_camera_map.rviz') == 'map'


@pytest.mark.parametrize('name', sorted(p.name for p in RVIZ_DIR.glob('*.rviz')))
def test_rviz_frame_rate(name):
    """The layouts redraw RViz at 15 FPS: enough to watch, half the CPU of the default 30."""
    manager = yaml.safe_load((RVIZ_DIR / name).read_text())['Visualization Manager']
    assert manager['Global Options']['Frame Rate'] == 15
