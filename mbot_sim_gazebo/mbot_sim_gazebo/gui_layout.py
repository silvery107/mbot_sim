"""
Window layout for the Gazebo and RViz windows that sim_bringup starts.

The two windows split the primary monitor: Gazebo on the left half, RViz on the
right half. The Gazebo camera and the RViz top-down view are fitted to the walls
of the world, so the whole maze and the robot are in view when the windows open.
RViz shows only its 3D view (plus the camera image in camera worlds). The
Displays panel can be added back from the Panels menu.
"""

from dataclasses import dataclass
import math
from pathlib import Path
import re
from string import Template
import struct
import subprocess

from mbot_sim_gazebo.world_builder import read_pgm
import yaml


@dataclass(frozen=True)
class Area:
    x: int
    y: int
    width: int
    height: int


DEFAULT_MONITOR = Area(0, 0, 1920, 1080)

# Share of the monitor height left free above a window (desktop top bar) and
# below it (window title bar).
TOP_MARGIN = 0.04
BOTTOM_MARGIN = 0.05

# Camera worlds: share of the RViz window width given to the camera image, docked
# on the left, where RViz also puts a new Camera panel when another layout is
# opened at run time (File > Open Config).
CAMERA_PANEL_SHARE = 0.45

# Gazebo camera: pitch below the horizon and distance per metre of world size.
GZ_CAMERA_PITCH = 1.1
GZ_CAMERA_DISTANCE = 0.72
GZ_CAMERA_DISTANCE_MIN = 1.0

_XRANDR_OUTPUT = re.compile(r'^\S+ connected (primary )?(\d+)x(\d+)\+(\d+)\+(\d+)')
_XRANDR_SCREEN = re.compile(r'current (\d+) x (\d+)')


def parse_xrandr(text: str) -> Area | None:
    """Primary monitor (else the first connected one, else the screen) from xrandr."""
    outputs = []
    for line in text.splitlines():
        m = _XRANDR_OUTPUT.match(line)
        if m:
            area = Area(int(m[4]), int(m[5]), int(m[2]), int(m[3]))
            if m[1]:
                return area
            outputs.append(area)
    if outputs:
        return outputs[0]
    m = _XRANDR_SCREEN.search(text)
    return Area(0, 0, int(m[1]), int(m[2])) if m else None


def monitor_area() -> Area:
    """Return the primary monitor of $DISPLAY, or a 1920 x 1080 default."""
    try:
        text = subprocess.run(['xrandr', '--query'], capture_output=True, text=True,
                              timeout=3, check=False).stdout
    except (OSError, subprocess.TimeoutExpired):
        return DEFAULT_MONITOR
    return parse_xrandr(text) or DEFAULT_MONITOR


def split_monitor(monitor: Area) -> tuple[Area, Area]:
    """Left and right halves of the monitor, below the top bar."""
    top = round(monitor.height * TOP_MARGIN)
    height = monitor.height - top - round(monitor.height * BOTTOM_MARGIN)
    half = monitor.width // 2
    return (Area(monitor.x, monitor.y + top, half, height),
            Area(monitor.x + half, monitor.y + top, monitor.width - half, height))


def wall_bounds(ground_truth_yaml: str | Path) -> tuple[float, float, float, float]:
    """World-frame box (xmin, ymin, xmax, ymax) around the occupied map cells."""
    path = Path(ground_truth_yaml)
    meta = yaml.safe_load(path.read_text())
    image = read_pgm(path.parent / meta['image'])
    res = float(meta['resolution'])
    ox, oy, oyaw = (float(v) for v in meta['origin'])
    rows, cols = (image < 128).nonzero()
    if not len(rows):
        rows, cols = [0, image.shape[0] - 1], [0, image.shape[1] - 1]
    # Image rows run from the top of the map, map y from the bottom.
    us = [min(cols), max(cols) + 1]
    vs = [image.shape[0] - max(rows) - 1, image.shape[0] - min(rows)]
    c, s = math.cos(oyaw), math.sin(oyaw)
    xs, ys = [], []
    for u in us:
        for v in vs:
            xs.append(ox + (u * c - v * s) * res)
            ys.append(oy + (u * s + v * c) * res)
    return float(min(xs)), float(min(ys)), float(max(xs)), float(max(ys))


def bounds_in_frame(bounds, frame_pose) -> tuple[float, float, float, float]:
    """Box around the world-frame bounds, expressed in a frame at frame_pose (x, y, yaw)."""
    fx, fy, fyaw = frame_pose
    c, s = math.cos(fyaw), math.sin(fyaw)
    xs, ys = [], []
    for x in (bounds[0], bounds[2]):
        for y in (bounds[1], bounds[3]):
            dx, dy = x - fx, y - fy
            xs.append(c * dx + s * dy)
            ys.append(-s * dx + c * dy)
    return min(xs), min(ys), max(xs), max(ys)


def union_bounds(a, b) -> tuple[float, float, float, float]:
    """Box around two boxes (xmin, ymin, xmax, ymax)."""
    return min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3])


def fixed_frame(config_path: str | Path) -> str:
    """Return the fixed frame of an RViz config."""
    config = yaml.safe_load(Path(config_path).read_text())
    return config['Visualization Manager']['Global Options']['Fixed Frame']


def gazebo_camera_pose(bounds) -> tuple[float, ...]:
    """Camera south of the world, looking north and down at its centre."""
    xmin, ymin, xmax, ymax = bounds
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    size = max(xmax - xmin, ymax - ymin)
    d = max(GZ_CAMERA_DISTANCE_MIN, GZ_CAMERA_DISTANCE * size + 0.4)
    p = GZ_CAMERA_PITCH
    return (cx, cy - d * math.cos(p), d * math.sin(p), 0.0, p, math.pi / 2)


def write_gazebo_gui_config(template: str | Path, out_path: str | Path, window: Area,
                            camera_pose) -> str:
    text = Template(Path(template).read_text()).substitute(
        x=window.x, y=window.y, width=window.width, height=window.height,
        camera_pose=' '.join(f'{v:.3f}' for v in camera_pose))
    Path(out_path).write_text(text)
    return str(out_path)


def _qstring(name: str) -> bytes:
    data = name.encode('utf-16-be')
    return struct.pack('>I', len(data)) + data


def _dock_area(index: int, width: int, height: int, panel: str) -> bytes:
    """One dock area holding one visible docked panel (Qt 5 QMainWindow state)."""
    return (struct.pack('>iii', index, width, height)
            + b'\xfc' + bytes([2]) + struct.pack('>i', 1)
            + b'\xfb' + _qstring(panel) + bytes([1]) + struct.pack('>iiii', 0, height, 0, 0))


def rviz_window_state(width: int, height: int, panel: str | None, panel_width: int) -> str:
    """Build a QMainWindow state with no docked panel, or one in the left dock."""
    areas = [_dock_area(0, panel_width, height, panel)] if panel else []
    central = width - (panel_width if panel else 0)
    state = (struct.pack('>ii', 0xff, 0) + b'\xfd' + struct.pack('>i', len(areas))
             + b''.join(areas) + struct.pack('>ii', central, height)
             + struct.pack('>iiii', 4, 4, 8, 8)
             # One tool bar named "Tools", as RViz saves it.
             + bytes.fromhex('fc0000000100000002000000010000000a0054006f006f006c0073010000'
                             '0000ffffffff0000000000000000'))
    return state.hex()


def write_rviz_config(source: str | Path, out_path: str | Path, window: Area, bounds,
                      camera_panel: str | None = None) -> str:
    """
    Copy an RViz config with the window placed and the top-down view fitted.

    bounds: area to show, in the fixed frame of the config.
    camera_panel: name of an image display to dock on the left. By default the
    first enabled Image or Camera display of the config.
    """
    config = yaml.safe_load(Path(source).read_text())
    if camera_panel is None:
        camera_panel = next((d['Name'] for d in config['Visualization Manager']['Displays']
                             if d.get('Class') in ('rviz_default_plugins/Image',
                                                   'rviz_default_plugins/Camera')
                             and d.get('Enabled', True)), None)
    panel_width = round(window.width * CAMERA_PANEL_SHARE) if camera_panel else 0
    # Panels such as Displays and Views take room from the view. RViz cannot hide
    # them at startup ("Hide Left Dock" applies only to a shown window), so drop them.
    config['Panels'] = []
    geometry = config.setdefault('Window Geometry', {})
    geometry.update({
        'X': window.x, 'Y': window.y, 'Width': window.width, 'Height': window.height,
        'Hide Left Dock': False, 'Hide Right Dock': False,
        'QMainWindow State': rviz_window_state(window.width, window.height,
                                               camera_panel, panel_width),
    })
    # Room for the tool bar and the status bar.
    view_w, view_h = window.width - panel_width, window.height * 0.88
    xmin, ymin, xmax, ymax = (float(v) for v in bounds)
    view = config['Visualization Manager']['Views']['Current']
    view.update({
        'Class': 'rviz_default_plugins/TopDownOrtho',
        'X': round((xmin + xmax) / 2, 3), 'Y': round((ymin + ymax) / 2, 3),
        'Scale': round(0.85 * min(view_w / max(xmax - xmin, 0.5),
                                  view_h / max(ymax - ymin, 0.5)), 1),
        'Angle': 0, 'Target Frame': '<Fixed Frame>',
    })
    Path(out_path).write_text(yaml.safe_dump(config, sort_keys=False))
    return str(out_path)
