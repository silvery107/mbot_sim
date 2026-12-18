"""
Build a Gazebo world, a ground-truth grid and a spawn file from a layout.

Outputs (DESIGN.md sections 6 and 7.1), written into one directory:

* ``world.sdf``: SDF 1.9 world with one static model ``maze`` holding every
  wall and box, plus AprilTag models in camera worlds,
* ``ground_truth.pgm`` + ``ground_truth.yaml``: map_server trinary grid
  (occupied 0, free 254, unknown 205) of everything solid at lidar height,
* ``spawn.yaml``: ``{x, y, yaw}``.

For ``kind: occupancy`` the Gazebo walls are built from the same grid as the
ground truth, so lidar and physics see identical geometry.
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import logging
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from mbot_sim_gazebo.layout import Layout, LayoutError, load_layout, Pose2D, resolve_layout
import numpy as np
import yaml

LOG = logging.getLogger(__name__)

# Cell values of OccupancyGrid.data (nav_msgs/OccupancyGrid convention).
FREE, OCCUPIED, UNKNOWN = 0, 100, -1
# Pixel values written by map_saver and by this module.
PGM_OCCUPIED, PGM_FREE, PGM_UNKNOWN = 0, 254, 205
# Thresholds written to ground_truth.yaml. 0.196 (not nav2's default 0.25)
# keeps 205 pixels unknown when the grid is loaded by map_server.
GT_OCCUPIED_THRESH, GT_FREE_THRESH = 0.65, 0.196

# map_saver writes unknown cells as 205, whose occupancy (255 - 205) / 255 is
# below nav2's default free_thresh of 0.25. Such pixels are read as unknown.
MAP_SAVER_UNKNOWN_OCC = (255 - PGM_UNKNOWN) / 255.0

LIDAR_HEIGHT = 0.042 + 0.14179   # base_joint z + lidar_joint z in mbot_classic.urdf.xacro
MIN_SPAWN_CLEARANCE = 0.12       # m from the spawn point to the nearest occupied cell
MIN_OCCUPIED_BORDER = 0.5        # fraction of a blob's border that must be occupied to fill it

TAG_IMAGE_CELLS = 10             # Custom48h12 image width in cells
TAG_BORDER_CELLS = 6             # its detection border, which apriltag_ros `size` spans
TAG_THICKNESS = 0.001
TAG_TEXTURE = 'materials/textures/tag48_12_{id:05d}.png'

# Physics at 200 Hz. Each step has a fixed cost in Gazebo, so the step sets how
# much faster than real time the sim could run (about 5x at 1 ms, 24x at 5 ms on
# one laptop-class core). The IMU (100 Hz), joint states and ground truth
# (200 Hz) and the camera (10 Hz) all update on whole steps.
PHYSICS_STEP = 0.005

# Looks of the lab maze: yellow plastic panels, blue posts, terrazzo floor
# (floor_assets). The lights are a warm sun and a soft fill. The sun casts
# shadows only on request: in software rendering they cost more than anything
# else in the camera image and the Gazebo window.
WALL_COLOR = '1.0 0.76 0.05 1'
BOX_COLOR = '0.12 0.55 0.95 1'
GROUND_COLOR = '0.72 0.71 0.68 1'
ROOM_COLOR = '0.86 0.86 0.84 1'


@dataclass
class OccupancyGrid:
    """Trinary grid. ``data[row, col]`` with row 0 at the lowest y, as in ROS."""

    data: np.ndarray                      # int8: FREE, OCCUPIED or UNKNOWN
    resolution: float
    origin: tuple[float, float, float]    # x, y, yaw of the lower left corner

    def to_world(self, u: np.ndarray, v: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Grid-frame metric coordinates to world coordinates."""
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        return ox + c * u - s * v, oy + s * u + c * v

    def cell_of(self, x: float, y: float) -> tuple[int, int] | None:
        """(row, col) of the cell containing world point (x, y), None if outside."""
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = c * (x - ox) + s * (y - oy), -s * (x - ox) + c * (y - oy)
        row, col = math.floor(v / self.resolution), math.floor(u / self.resolution)
        rows, cols = self.data.shape
        if 0 <= row < rows and 0 <= col < cols:
            return row, col
        return None

    def clearance(self, x: float, y: float) -> float:
        """Distance from (x, y) to the nearest occupied cell centre (inf if none)."""
        rows, cols = np.nonzero(self.data == OCCUPIED)
        if rows.size == 0:
            return math.inf
        wx, wy = self.to_world((cols + 0.5) * self.resolution, (rows + 0.5) * self.resolution)
        return float(np.min(np.hypot(wx - x, wy - y)))


@dataclass(frozen=True)
class Solid:
    """An upright box: centre, size and yaw in the world frame."""

    x: float
    y: float
    z: float
    sx: float
    sy: float
    sz: float
    yaw: float = 0.0
    kind: str = 'wall'      # 'wall' or 'box', only changes the colour

    def spans_height(self, z: float) -> bool:
        return self.z - self.sz / 2.0 <= z <= self.z + self.sz / 2.0

    def footprint(self) -> np.ndarray:
        """Return the four ground-plane corners, shape (4, 2)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hx, hy = self.sx / 2.0, self.sy / 2.0
        local = np.array([[hx, hy], [-hx, hy], [-hx, -hy], [hx, -hy]])
        return local @ np.array([[c, s], [-s, c]]) + (self.x, self.y)


# ---------------------------------------------------------------- map IO


def read_pgm(path: Path) -> np.ndarray:
    """Read a binary (P5) or ASCII (P2) PGM as uint8 0..255 in image order."""
    raw = Path(path).read_bytes()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while pos < len(raw) and raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while pos < len(raw) and raw[pos:pos + 1] not in (b'\n', b'\r'):
                pos += 1
            continue
        end = pos
        while end < len(raw) and not raw[end:end + 1].isspace():
            end += 1
        if end == pos:
            raise ValueError(f'{path}: truncated PGM header')
        tokens.append(raw[pos:end])
        pos = end
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b'P5':
        dtype = np.dtype('>u2') if maxval > 255 else np.dtype(np.uint8)
        count = width * height
        if len(raw) - (pos + 1) < count * dtype.itemsize:
            raise ValueError(f'{path}: PGM data shorter than {width} x {height}')
        image = np.frombuffer(raw, dtype=dtype, count=count, offset=pos + 1)
    elif magic == b'P2':
        image = np.array(raw[pos:].split()[:width * height], dtype=np.int64)
        if image.size != width * height:
            raise ValueError(f'{path}: PGM data shorter than {width} x {height}')
    else:
        raise ValueError(f'{path}: not a PGM file (magic {magic!r})')
    image = image.reshape(height, width).astype(np.float64)
    return np.rint(image * (255.0 / maxval)).astype(np.uint8)


def read_image(path: Path) -> np.ndarray:
    """
    Read a map image as uint8 0..255 grey levels in image order.

    PGM is read with numpy. Other formats need OpenCV. Colour channels are
    averaged and alpha is ignored.
    """
    path = Path(path)
    if path.suffix.lower() == '.pgm':
        return read_pgm(path)
    try:
        import cv2
    except ImportError as err:
        raise ValueError(f'{path}: only PGM maps can be read without OpenCV') from err
    image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError(f'{path}: cannot read image')
    if image.ndim == 3:
        image = image[:, :, :3].mean(axis=2)
    scale = 255.0 / np.iinfo(image.dtype).max if image.dtype.kind in 'ui' else 1.0
    return np.rint(image * scale).astype(np.uint8)


def write_pgm(path: Path, image: np.ndarray) -> None:
    """Write uint8 image-order pixels as a binary PGM."""
    image = np.ascontiguousarray(image, dtype=np.uint8)
    height, width = image.shape
    Path(path).write_bytes(f'P5\n{width} {height}\n255\n'.encode() + image.tobytes())


def classify(image: np.ndarray, mode: str, negate: bool,
             occupied_thresh: float, free_thresh: float) -> np.ndarray:
    """Pixels to FREE / OCCUPIED / UNKNOWN following map_server rules."""
    pixels = image.astype(np.float64)
    if mode == 'raw':
        occ = pixels / 100.0
        unknown = pixels > 100
    elif mode in ('trinary', 'scale'):
        shade = pixels / 255.0
        occ = shade if negate else 1.0 - shade
        unknown = np.isclose(occ, MAP_SAVER_UNKNOWN_OCC, atol=1e-6)
    else:
        raise ValueError(f'unsupported map mode {mode!r} (use trinary, scale or raw)')
    data = np.full(image.shape, UNKNOWN, dtype=np.int8)
    data[occ < free_thresh] = FREE
    data[occ > occupied_thresh] = OCCUPIED
    data[unknown] = UNKNOWN
    return data


def load_map(map_yaml: Path, occupied_threshold: float | None = None) -> OccupancyGrid:
    """Load a map_server map. ``occupied_threshold`` overrides occupied_thresh."""
    map_yaml = Path(map_yaml)
    meta = yaml.safe_load(map_yaml.read_text())
    if not isinstance(meta, dict):
        raise ValueError(f'{map_yaml}: expected a map_server YAML mapping')
    missing = [k for k in ('image', 'resolution', 'origin') if k not in meta]
    if missing:
        raise ValueError(f"{map_yaml}: missing key(s) {', '.join(missing)}")
    origin = [float(v) for v in meta['origin']]
    if len(origin) != 3:
        raise ValueError(f'{map_yaml}: origin must be [x, y, yaw], got {meta["origin"]}')
    if occupied_threshold is None:
        occupied_threshold = float(meta.get('occupied_thresh', GT_OCCUPIED_THRESH))
    image_path = map_yaml.parent / Path(meta['image']).expanduser()
    data = classify(
        read_image(image_path),
        mode=str(meta.get('mode', 'trinary')),
        negate=bool(int(meta.get('negate', 0))),
        occupied_thresh=occupied_threshold,
        free_thresh=float(meta.get('free_thresh', GT_FREE_THRESH)),
    )
    return OccupancyGrid(np.flipud(data).copy(), float(meta['resolution']), tuple(origin))


def write_map(grid: OccupancyGrid, out_dir: Path, stem: str = 'ground_truth') -> tuple[Path, Path]:
    """Write ``<stem>.pgm`` and ``<stem>.yaml`` in map_server trinary format."""
    pixels = np.full(grid.data.shape, PGM_UNKNOWN, dtype=np.uint8)
    pixels[grid.data == FREE] = PGM_FREE
    pixels[grid.data == OCCUPIED] = PGM_OCCUPIED
    pgm_path, yaml_path = out_dir / f'{stem}.pgm', out_dir / f'{stem}.yaml'
    write_pgm(pgm_path, np.flipud(pixels))
    meta = {
        'image': pgm_path.name,
        'mode': 'trinary',
        'resolution': _round(grid.resolution),
        'origin': [_round(v) for v in grid.origin],
        'negate': 0,
        'occupied_thresh': GT_OCCUPIED_THRESH,
        'free_thresh': GT_FREE_THRESH,
    }
    yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False, default_flow_style=None))
    return pgm_path, yaml_path


# ---------------------------------------------------------------- grid processing


def fill_enclosed_unknown(data: np.ndarray, max_cells: int) -> tuple[np.ndarray, int]:
    """
    Mark small enclosed unknown blobs (unmapped post interiors) occupied.

    A blob is a 4-connected set of unknown cells. It is filled when it does not
    touch the grid border, has at most ``max_cells`` cells and at least
    ``MIN_OCCUPIED_BORDER`` of its 4-neighbour border is occupied. Returns the
    new data and the number of filled blobs.
    """
    out = data.copy()
    unknown = data == UNKNOWN
    seen = np.zeros(data.shape, dtype=bool)
    rows, cols = data.shape
    filled = 0
    for start in zip(*np.nonzero(unknown)):
        if seen[start]:
            continue
        seen[start] = True
        blob, border = [], []
        on_edge = False
        queue = deque([start])
        while queue:
            r, c = queue.popleft()
            blob.append((r, c))
            on_edge |= r in (0, rows - 1) or c in (0, cols - 1)
            for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
                if not (0 <= nr < rows and 0 <= nc < cols):
                    continue
                if unknown[nr, nc]:
                    if not seen[nr, nc]:
                        seen[nr, nc] = True
                        queue.append((nr, nc))
                else:
                    border.append(data[nr, nc])
        if on_edge or len(blob) > max_cells or not border:
            continue
        if np.mean(np.asarray(border) == OCCUPIED) >= MIN_OCCUPIED_BORDER:
            out[tuple(np.array(blob).T)] = OCCUPIED
            filled += 1
    return out, filled


def merge_rectangles(mask: np.ndarray) -> list[tuple[int, int, int, int]]:
    """
    Cover the true cells of ``mask`` with disjoint rectangles.

    Greedy row-run merge: every row is split into horizontal runs, and a run
    extends the rectangle above it when both span exactly the same columns.
    Returns half-open ``(row0, col0, row1, col1)`` tuples.
    """
    rects = []
    active: dict[tuple[int, int], int] = {}     # (col0, col1) -> first row
    for row in range(mask.shape[0] + 1):
        runs = set(_row_runs(mask[row])) if row < mask.shape[0] else set()
        for key in [k for k in active if k not in runs]:
            rects.append((active.pop(key), key[0], row, key[1]))
        for key in runs:
            active.setdefault(key, row)
    return sorted(rects)


def _row_runs(row: np.ndarray) -> list[tuple[int, int]]:
    edges = np.diff(np.concatenate(([0], row.astype(np.int8), [0])))
    return list(zip(np.flatnonzero(edges == 1).tolist(), np.flatnonzero(edges == -1).tolist()))


def grid_solids(grid: OccupancyGrid, height: float) -> list[Solid]:
    """Occupied cells of ``grid`` as merged boxes standing on the ground."""
    res, yaw = grid.resolution, grid.origin[2]
    solids = []
    for r0, c0, r1, c1 in merge_rectangles(grid.data == OCCUPIED):
        x, y = grid.to_world(np.array((c0 + c1) * res / 2.0), np.array((r0 + r1) * res / 2.0))
        solids.append(Solid(float(x), float(y), height / 2.0,
                            (c1 - c0) * res, (r1 - r0) * res, height, yaw))
    return solids


def segment_solids(layout: Layout) -> list[Solid]:
    """
    Return the walls and boxes of a segments layout.

    Walls get square caps of half their thickness at both ends, so walls
    meeting at a corner close it.
    """
    solids = []
    for wall in layout.segments.walls:
        (x0, y0), (x1, y1) = wall.start, wall.end
        length = math.hypot(x1 - x0, y1 - y0)
        solids.append(Solid(
            (x0 + x1) / 2.0, (y0 + y1) / 2.0, wall.height / 2.0,
            length + wall.thickness, wall.thickness, wall.height,
            math.atan2(y1 - y0, x1 - x0)))
    for box in layout.segments.boxes:
        solids.append(Solid(*box.center, *box.size, box.yaw, kind='box'))
    return solids


def rasterize(solids: list[Solid], resolution: float, margin: float,
              extra_points: list[tuple[float, float]] = ()) -> OccupancyGrid:
    """
    Occupancy grid of the solids that cross lidar height.

    A cell is occupied when its centre lies inside a solid footprint. Thin
    solids are widened to 1.5 cells so they never fall between cell centres.
    The grid covers all solids and ``extra_points`` plus ``margin``.
    """
    points = [s.footprint() for s in solids] + [np.array(extra_points, dtype=float).reshape(-1, 2)]
    points = np.vstack(points)
    if points.size == 0:
        points = np.zeros((1, 2))
    lo = np.floor((points.min(axis=0) - margin) / resolution) * resolution
    shape = np.ceil((points.max(axis=0) + margin - lo) / resolution).astype(int) + 1
    data = np.full((shape[1], shape[0]), FREE, dtype=np.int8)
    grid = OccupancyGrid(data, resolution, (float(lo[0]), float(lo[1]), 0.0))

    min_half = 0.75 * resolution
    for solid in solids:
        if not solid.spans_height(LIDAR_HEIGHT):
            continue
        corners = solid.footprint()
        c0, r0 = np.maximum(np.floor((corners.min(axis=0) - lo) / resolution).astype(int) - 1, 0)
        c1, r1 = np.minimum(np.ceil((corners.max(axis=0) - lo) / resolution).astype(int) + 1,
                            shape)
        cx = lo[0] + (np.arange(c0, c1) + 0.5) * resolution - solid.x
        cy = lo[1] + (np.arange(r0, r1) + 0.5) * resolution - solid.y
        dx, dy = np.meshgrid(cx, cy)
        c, s = math.cos(solid.yaw), math.sin(solid.yaw)
        inside = ((np.abs(c * dx + s * dy) <= max(solid.sx / 2.0, min_half))
                  & (np.abs(-s * dx + c * dy) <= max(solid.sy / 2.0, min_half)))
        data[r0:r1, c0:c1][inside] = OCCUPIED
    return grid


# ---------------------------------------------------------------- SDF


def world_sdf(name: str, solids: list[Solid], tags=(), camera: bool = False,
              tag_assets: dict | None = None, floor: tuple | None = None,
              shadows: bool = False) -> str:
    """
    Return the world SDF of DESIGN.md section 7.1 as a string.

    ``tag_assets`` maps tag ids to ``(mesh, texture)`` paths from
    :func:`mbot_sim_gazebo.tag_assets.build_tag_assets`. Tags without assets
    fall back to a thin box with a relative texture path. ``floor`` is the
    ``(mesh, texture)`` of :func:`mbot_sim_gazebo.floor_assets.build_floor_assets`,
    laid under the centre of the solids. Without it the ground is plain grey.
    ``shadows`` lets the sun cast shadows.
    """
    sdf = ET.Element('sdf', version='1.9')
    world = ET.SubElement(sdf, 'world', name=name)

    physics = ET.SubElement(world, 'physics', name=f'{PHYSICS_STEP * 1000:g}ms', type='dart')
    _text(physics, 'max_step_size', f'{PHYSICS_STEP:g}')
    _text(physics, 'real_time_factor', '1.0')

    for filename, plugin_name in (
            ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
            ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
            ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
            ('gz-sim-imu-system', 'gz::sim::systems::Imu')):
        ET.SubElement(world, 'plugin', filename=filename, name=plugin_name)
    if camera:
        sensors = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system',
                                name='gz::sim::systems::Sensors')
        _text(sensors, 'render_engine', 'ogre2')

    _text(world, 'gravity', '0 0 -9.8')
    scene = ET.SubElement(world, 'scene')
    _text(scene, 'ambient', '0.55 0.55 0.55 1')
    _text(scene, 'background', ROOM_COLOR)
    _text(scene, 'shadows', str(shadows).lower())
    _text(scene, 'grid', 'false')

    # Sun from behind the Gazebo window's default view (south, a little
    # west), so the walls facing the viewer are lit and shadows fall away.
    sun = ET.SubElement(world, 'light', type='directional', name='sun')
    _text(sun, 'cast_shadows', str(shadows).lower())
    _text(sun, 'pose', '0 0 10 0 0 0')
    _text(sun, 'diffuse', '1 0.97 0.9 1')
    _text(sun, 'specular', '0.3 0.3 0.3 1')
    _text(sun, 'direction', '0.25 0.75 -0.9')
    fill = ET.SubElement(world, 'light', type='directional', name='fill')
    _text(fill, 'cast_shadows', 'false')
    _text(fill, 'pose', '0 0 10 0 0 0')
    _text(fill, 'diffuse', '0.45 0.46 0.5 1')
    _text(fill, 'specular', '0 0 0 1')
    _text(fill, 'direction', '-0.5 -0.6 -0.7')

    world.append(_ground_plane(floor, _centre(solids)))
    world.append(_maze_model(solids))
    if camera:
        world.extend(_tag_model(tag, (tag_assets or {}).get(tag.id)) for tag in tags)
    return _to_string(sdf)


def _centre(solids: list[Solid]) -> tuple[float, float]:
    if not solids:
        return 0.0, 0.0
    corners = np.vstack([s.footprint() for s in solids])
    return tuple(float(v) for v in (corners.min(axis=0) + corners.max(axis=0)) / 2.0)


def _ground_plane(floor=None, centre=(0.0, 0.0)) -> ET.Element:
    model = ET.Element('model', name='ground_plane')
    _text(model, 'static', 'true')
    link = ET.SubElement(model, 'link', name='link')
    collision = ET.SubElement(link, 'collision', name='collision')
    plane = ET.SubElement(ET.SubElement(collision, 'geometry'), 'plane')
    _text(plane, 'normal', '0 0 1')
    _text(plane, 'size', '100 100')
    friction = ET.SubElement(ET.SubElement(collision, 'surface'), 'friction')
    ode = ET.SubElement(friction, 'ode')
    _text(ode, 'mu', '1.0')
    _text(ode, 'mu2', '1.0')

    visual = ET.SubElement(link, 'visual', name='visual')
    if floor is None:
        plane = ET.SubElement(ET.SubElement(visual, 'geometry'), 'plane')
        _text(plane, 'normal', '0 0 1')
        _text(plane, 'size', '100 100')
        _material(visual, GROUND_COLOR)
        return model
    mesh_path, texture_path = floor
    _text(visual, 'pose', _fmt(*centre, 0, 0, 0, 0))
    _text(ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh'), 'uri', f'file://{mesh_path}')
    material = _material(visual, '1 1 1 1', roughness=0.4)
    _text(material.find('pbr/metal'), 'albedo_map', str(texture_path))
    return model


def _maze_model(solids: list[Solid]) -> ET.Element:
    model = ET.Element('model', name='maze')
    _text(model, 'static', 'true')
    link = ET.SubElement(model, 'link', name='link')
    for i, solid in enumerate(solids):
        for kind in ('collision', 'visual'):
            element = ET.SubElement(link, kind, name=f'{kind}_{i}')
            _text(element, 'pose', _fmt(solid.x, solid.y, solid.z, 0, 0, solid.yaw))
            box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
            _text(box, 'size', _fmt(solid.sx, solid.sy, solid.sz))
            if kind == 'visual':
                if solid.kind == 'box':
                    _material(element, BOX_COLOR, roughness=0.5)
                else:
                    _material(element, WALL_COLOR, roughness=0.45)
    return model


def _tag_model(tag, asset=None) -> ET.Element:
    """
    Return a textured tag plate whose printed side faces +x of the model.

    With ``asset`` (mesh, texture) the plate is a quad mesh with explicit
    texture coordinates, which keeps the image orientation exact.
    """
    edge = tag.size * TAG_IMAGE_CELLS / TAG_BORDER_CELLS
    model = ET.Element('model', name=f'tag_{tag.id}')
    _text(model, 'static', 'true')
    _text(model, 'pose', _fmt(*tag.position, 0, 0, tag.yaw))
    link = ET.SubElement(model, 'link', name='link')
    visual = ET.SubElement(link, 'visual', name='visual')
    geometry = ET.SubElement(visual, 'geometry')
    if asset is not None:
        mesh_path, texture_path = asset
        _text(ET.SubElement(geometry, 'mesh'), 'uri', f'file://{mesh_path}')
        texture = str(texture_path)
    else:
        _text(ET.SubElement(geometry, 'box'), 'size', _fmt(TAG_THICKNESS, edge, edge))
        texture = TAG_TEXTURE.format(id=tag.id)
    # The tag lights itself through an emissive map, so black stays black and
    # white is bright whatever the light direction (a lit vertical plate under
    # the overhead sun renders as two greys that apriltag barely separates).
    material = _material(visual, '0.2 0.2 0.2 1')
    _text(material, 'emissive', '1 1 1 1')
    metal = ET.SubElement(ET.SubElement(material, 'pbr'), 'metal')
    _text(metal, 'albedo_map', texture)
    _text(metal, 'emissive_map', texture)
    _text(metal, 'metalness', '0')
    _text(metal, 'roughness', '1')
    return model


def _material(parent: ET.Element, color: str, roughness: float | None = None) -> ET.Element:
    """Add a plain material. With ``roughness``, also a PBR metal block (metalness 0)."""
    material = ET.SubElement(parent, 'material')
    _text(material, 'ambient', color)
    _text(material, 'diffuse', color)
    _text(material, 'specular', '0.05 0.05 0.05 1')
    if roughness is not None:
        metal = ET.SubElement(ET.SubElement(material, 'pbr'), 'metal')
        _text(metal, 'metalness', '0')
        _text(metal, 'roughness', _fmt(roughness))
    return material


def _text(parent: ET.Element, tag: str, text: str) -> ET.Element:
    element = ET.SubElement(parent, tag)
    element.text = text
    return element


def _to_string(root: ET.Element) -> str:
    ET.indent(root, space='  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def _round(value: float) -> float:
    return float(f'{value:.6f}') + 0.0    # + 0.0 turns -0.0 into 0.0


def _fmt(*values: float) -> str:
    return ' '.join(f'{_round(v):.6f}'.rstrip('0').rstrip('.') for v in values)


# ---------------------------------------------------------------- build


def build(layout_path: str | Path, out_dir: str | Path, camera: bool = False,
          shadows: bool = False) -> dict:
    """
    Build every output of ``layout_path`` into ``out_dir``.

    Returns a dict with the output paths (``world_sdf``, ``ground_truth_pgm``,
    ``ground_truth_yaml``, ``spawn_yaml``, all str), the spawn pose
    (``spawn``: ``{x, y, yaw}``), the world ``name`` and the ``box_count`` of
    the maze model.
    """
    layout = load_layout(layout_path)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    if layout.kind == 'occupancy':
        grid, solids = _occupancy_world(layout)
    else:
        solids = segment_solids(layout)
        grid = rasterize(solids, layout.segments.ground_truth_resolution,
                         layout.segments.ground_truth_margin,
                         [(layout.spawn.x, layout.spawn.y)])
    _check_spawn(grid, layout.spawn, layout.path.name)
    if layout.tags and not camera:
        LOG.info('%s: %d tag(s) skipped, they are only built with camera', layout.name,
                 len(layout.tags))

    tag_assets = None
    if camera and layout.tags:
        from mbot_sim_gazebo.tag_assets import build_tag_assets
        tag_assets = build_tag_assets(layout.tags, out_dir)

    from mbot_sim_gazebo.floor_assets import build_floor_assets
    floor = build_floor_assets(out_dir)

    world_path = out_dir / 'world.sdf'
    world_path.write_text(world_sdf(layout.name, solids, layout.tags, camera, tag_assets, floor,
                                    shadows))
    pgm_path, gt_yaml_path = write_map(grid, out_dir)
    spawn = {'x': layout.spawn.x, 'y': layout.spawn.y, 'yaw': layout.spawn.yaw}
    spawn_path = out_dir / 'spawn.yaml'
    spawn_path.write_text(yaml.safe_dump(spawn, sort_keys=False))
    LOG.info('%s: %d boxes in model maze, ground truth %d x %d cells at %.3f m', layout.name,
             len(solids), grid.data.shape[1], grid.data.shape[0], grid.resolution)
    return {
        'name': layout.name,
        'world_sdf': str(world_path),
        'ground_truth_pgm': str(pgm_path),
        'ground_truth_yaml': str(gt_yaml_path),
        'spawn_yaml': str(spawn_path),
        'spawn': spawn,
        'box_count': len(solids),
    }


def _occupancy_world(layout: Layout) -> tuple[OccupancyGrid, list[Solid]]:
    source = layout.occupancy
    grid = load_map(source.map_yaml, source.occupied_threshold)
    if source.fill_enclosed_unknown:
        max_cells = int(source.fill_max_area / grid.resolution ** 2)
        grid.data, filled = fill_enclosed_unknown(grid.data, max_cells)
        LOG.info('%s: filled %d enclosed unknown blob(s)', layout.name, filled)
    return grid, grid_solids(grid, layout.wall_height)


def _check_spawn(grid: OccupancyGrid, spawn: Pose2D, where: str) -> None:
    cell = grid.cell_of(spawn.x, spawn.y)
    if cell is None:
        raise LayoutError(f'{where}: spawn ({spawn.x}, {spawn.y}) is outside the map')
    if grid.data[cell] != FREE:
        state = 'occupied' if grid.data[cell] == OCCUPIED else 'unknown'
        raise LayoutError(f'{where}: spawn ({spawn.x}, {spawn.y}) is in an {state} cell')
    clearance = grid.clearance(spawn.x, spawn.y)
    if clearance < MIN_SPAWN_CLEARANCE:
        LOG.warning('%s: spawn (%s, %s) is only %.3f m from a wall', where, spawn.x, spawn.y,
                    clearance)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='make_world',
        description='Build world.sdf, ground_truth.pgm/yaml and spawn.yaml from a layout.')
    parser.add_argument('layout', help='layout name (e.g. maze1) or path to a layout YAML')
    parser.add_argument('-o', '--out-dir',
                        help='output directory (default: /tmp/mbot_sim/<layout name>)')
    parser.add_argument('--camera', action='store_true',
                        help='camera world: add the Sensors system and the AprilTag models')
    parser.add_argument('--shadows', action='store_true', help='let the sun cast shadows')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    try:
        layout_path = resolve_layout(args.layout)
        out_dir = args.out_dir or Path('/tmp/mbot_sim') / load_layout(layout_path).name
        result = build(layout_path, out_dir, camera=args.camera, shadows=args.shadows)
    except (LayoutError, ValueError, OSError) as err:
        print(f'make_world: error: {err}', file=sys.stderr)
        return 1
    for key in ('world_sdf', 'ground_truth_pgm', 'ground_truth_yaml', 'spawn_yaml'):
        print(f'{key}: {result[key]}')
    print(f"box_count: {result['box_count']}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
