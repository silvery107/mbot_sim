"""
Layout YAML schema, validation and lookup (DESIGN.md section 6).

A layout describes one world in metres in the world frame. Two kinds exist:
``occupancy`` builds walls from a map_server map and ``segments`` builds them
from wall segments and boxes. ``load_layout`` returns a validated, immutable
``Layout`` and raises ``LayoutError`` with the file and key path on any problem.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from pathlib import Path
import re

import yaml

KINDS = ('occupancy', 'segments')

DEFAULT_WALL_HEIGHT = 0.25
DEFAULT_WALL_THICKNESS = 0.02
DEFAULT_FILL_MAX_AREA = 0.05          # m^2, largest unknown blob treated as a post
DEFAULT_GROUND_TRUTH_RESOLUTION = 0.01
DEFAULT_GROUND_TRUTH_MARGIN = 0.25    # m of free space around the solids
MAX_TAG_ID = 99999                    # texture names carry a 5 digit id

# The world name ends up in Gazebo topic names such as /world/<name>/...
_NAME_PATTERN = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')

_COMMON_REQUIRED = ('name', 'kind')
_COMMON_OPTIONAL = ('wall_height', 'spawn', 'tags')
_KIND_REQUIRED = {'occupancy': ('map',), 'segments': ()}
_KIND_OPTIONAL = {
    'occupancy': ('occupied_threshold', 'fill_enclosed_unknown', 'fill_max_area'),
    'segments': ('wall_thickness', 'walls', 'boxes', 'ground_truth_resolution',
                 'ground_truth_margin'),
}


class LayoutError(ValueError):
    """A layout file is missing, malformed or violates the schema."""


@dataclass(frozen=True)
class Pose2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass(frozen=True)
class Tag:
    """An AprilTag plane. ``size`` is the detection edge, as in apriltag_ros."""

    id: int   # noqa: A003 (the layout YAML key and apriltag_ros call it id)
    position: tuple[float, float, float]
    yaw: float           # direction the printed face points to
    size: float


@dataclass(frozen=True)
class Wall:
    start: tuple[float, float]
    end: tuple[float, float]
    thickness: float
    height: float


@dataclass(frozen=True)
class Box:
    center: tuple[float, float, float]
    size: tuple[float, float, float]
    yaw: float


@dataclass(frozen=True)
class OccupancySource:
    map_yaml: Path
    occupied_threshold: float | None   # None keeps the map's occupied_thresh
    fill_enclosed_unknown: bool
    fill_max_area: float


@dataclass(frozen=True)
class SegmentsSource:
    walls: tuple[Wall, ...]
    boxes: tuple[Box, ...]
    ground_truth_resolution: float
    ground_truth_margin: float


@dataclass(frozen=True)
class Layout:
    name: str
    kind: str
    path: Path
    wall_height: float
    spawn: Pose2D
    tags: tuple[Tag, ...]
    occupancy: OccupancySource | None = None
    segments: SegmentsSource | None = None


def load_layout(path: str | Path) -> Layout:
    """Read and validate a layout file. Relative map paths resolve against it."""
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise LayoutError(f'layout file not found: {path}')
    try:
        data = yaml.safe_load(path.read_text())
    except yaml.YAMLError as err:
        raise LayoutError(f'{path}: invalid YAML: {err}') from err
    return parse_layout(data, path)


def parse_layout(data: object, path: Path) -> Layout:
    """Validate already loaded YAML ``data`` that came from ``path``."""
    where = path.name
    data = _mapping(data, where)
    if 'kind' not in data:
        raise LayoutError(f'{where}: missing required key(s): kind')
    kind = data['kind']
    if kind not in KINDS:
        raise LayoutError(f"{where}: kind: expected one of {', '.join(KINDS)}, got {kind!r}")
    _check_keys(data, where, _COMMON_REQUIRED + _KIND_REQUIRED[kind],
                _COMMON_OPTIONAL + _KIND_OPTIONAL[kind])

    name = data['name']
    if not isinstance(name, str) or not _NAME_PATTERN.match(name):
        raise LayoutError(
            f'{where}: name: expected letters, digits and underscores starting with a '
            f'letter, got {name!r}')
    wall_height = _number(data.get('wall_height', DEFAULT_WALL_HEIGHT),
                          f'{where}: wall_height', positive=True)

    layout = Layout(
        name=name,
        kind=kind,
        path=path,
        wall_height=wall_height,
        spawn=_spawn(data.get('spawn', {}), f'{where}: spawn'),
        tags=_tags(data.get('tags') or [], f'{where}: tags'),
    )
    if kind == 'occupancy':
        return replace(layout, occupancy=_occupancy(data, path, where))
    return replace(layout, segments=_segments(data, wall_height, where))


def resolve_layout(world: str | Path, search_dirs: list[Path] | None = None) -> Path:
    """Map a layout name (``maze1``) or a path to an existing layout file."""
    candidate = Path(world).expanduser()
    if candidate.is_file():
        return candidate.resolve()
    dirs = default_layout_dirs() if search_dirs is None else [Path(d) for d in search_dirs]
    for directory in dirs:
        candidate = directory / f'{world}.yaml'
        if candidate.is_file():
            return candidate.resolve()
    available = sorted({p.stem for d in dirs if d.is_dir() for p in d.glob('*.yaml')})
    raise LayoutError(
        f"unknown world '{world}': not a file and not found in "
        f"{', '.join(str(d) for d in dirs) or 'no layout directory'} "
        f"(available: {', '.join(available) or 'none'})")


def default_layout_dirs() -> list[Path]:
    """Return the installed share/mbot_sim_gazebo/layouts, then the source tree layouts."""
    dirs = []
    try:
        from ament_index_python.packages import (
            PackageNotFoundError, get_package_share_directory)
        try:
            dirs.append(Path(get_package_share_directory('mbot_sim_gazebo')) / 'layouts')
        except PackageNotFoundError:
            pass
    except ImportError:
        pass
    source_dir = Path(__file__).resolve().parents[1] / 'layouts'
    if source_dir.is_dir() and source_dir not in dirs:
        dirs.append(source_dir)
    return dirs


def _occupancy(data: dict, path: Path, where: str) -> OccupancySource:
    map_ref = data['map']
    if not isinstance(map_ref, str) or not map_ref:
        raise LayoutError(f'{where}: map: expected a path to a map YAML, got {map_ref!r}')
    # Relative to the layout file, then to its parent directory, so that
    # layouts/<name>.yaml can say maps/<name>.yaml as in DESIGN.md.
    candidates = [(base / Path(map_ref).expanduser()).resolve()
                  for base in (path.parent, path.parent.parent)]
    map_yaml = next((c for c in candidates if c.is_file()), None)
    if map_yaml is None:
        tried = ' or '.join(str(c) for c in dict.fromkeys(candidates))
        raise LayoutError(f'{where}: map: {map_ref} not found (tried {tried})')

    threshold = data.get('occupied_threshold')
    if threshold is not None:
        threshold = _number(threshold, f'{where}: occupied_threshold', minimum=0.0, maximum=1.0)
    fill = data.get('fill_enclosed_unknown', True)
    if not isinstance(fill, bool):
        raise LayoutError(f'{where}: fill_enclosed_unknown: expected true or false, got {fill!r}')
    return OccupancySource(
        map_yaml=map_yaml,
        occupied_threshold=threshold,
        fill_enclosed_unknown=fill,
        fill_max_area=_number(data.get('fill_max_area', DEFAULT_FILL_MAX_AREA),
                              f'{where}: fill_max_area', positive=True),
    )


def _segments(data: dict, wall_height: float, where: str) -> SegmentsSource:
    thickness = _number(data.get('wall_thickness', DEFAULT_WALL_THICKNESS),
                        f'{where}: wall_thickness', positive=True)
    walls = tuple(
        _wall(item, thickness, wall_height, f'{where}: walls[{i}]')
        for i, item in enumerate(_sequence(data.get('walls') or [], f'{where}: walls')))
    boxes = tuple(
        _box(item, f'{where}: boxes[{i}]')
        for i, item in enumerate(_sequence(data.get('boxes') or [], f'{where}: boxes')))
    return SegmentsSource(
        walls=walls,
        boxes=boxes,
        ground_truth_resolution=_number(
            data.get('ground_truth_resolution', DEFAULT_GROUND_TRUTH_RESOLUTION),
            f'{where}: ground_truth_resolution', positive=True),
        ground_truth_margin=_number(
            data.get('ground_truth_margin', DEFAULT_GROUND_TRUTH_MARGIN),
            f'{where}: ground_truth_margin', minimum=0.0),
    )


def _spawn(value: object, where: str) -> Pose2D:
    value = _mapping(value, where)
    _check_keys(value, where, (), ('x', 'y', 'yaw'))
    return Pose2D(*(_number(value.get(k, 0.0), f'{where}.{k}') for k in ('x', 'y', 'yaw')))


def _tags(value: object, where: str) -> tuple[Tag, ...]:
    tags = []
    for i, item in enumerate(_sequence(value, where)):
        item_where = f'{where}[{i}]'
        item = _mapping(item, item_where)
        _check_keys(item, item_where, ('id', 'position', 'size'), ('yaw',))
        tag_id = item['id']
        valid_int = isinstance(tag_id, int) and not isinstance(tag_id, bool)
        if not valid_int or not 0 <= tag_id <= MAX_TAG_ID:
            raise LayoutError(
                f'{item_where}.id: expected an integer in 0..{MAX_TAG_ID}, got {tag_id!r}')
        tags.append(Tag(
            id=tag_id,
            position=_vector(item['position'], f'{item_where}.position', 3),
            yaw=_number(item.get('yaw', 0.0), f'{item_where}.yaw'),
            size=_number(item['size'], f'{item_where}.size', positive=True),
        ))
    ids = [t.id for t in tags]
    duplicates = sorted({i for i in ids if ids.count(i) > 1})
    if duplicates:
        raise LayoutError(f'{where}: duplicate tag id(s) {duplicates}')
    return tuple(tags)


def _wall(value: object, thickness: float, height: float, where: str) -> Wall:
    value = _mapping(value, where)
    _check_keys(value, where, ('from', 'to'), ('thickness', 'height'))
    start = _vector(value['from'], f'{where}.from', 2)
    end = _vector(value['to'], f'{where}.to', 2)
    if math.dist(start, end) < 1e-6:
        raise LayoutError(f'{where}: from and to are the same point {list(start)}')
    return Wall(
        start=start,
        end=end,
        thickness=_number(value.get('thickness', thickness), f'{where}.thickness', positive=True),
        height=_number(value.get('height', height), f'{where}.height', positive=True),
    )


def _box(value: object, where: str) -> Box:
    value = _mapping(value, where)
    _check_keys(value, where, ('center', 'size'), ('yaw',))
    size = _vector(value['size'], f'{where}.size', 3)
    if min(size) <= 0.0:
        raise LayoutError(f'{where}.size: every entry must be positive, got {list(size)}')
    center = _vector(value['center'], f'{where}.center', (2, 3))
    if len(center) == 2:
        center = (*center, size[2] / 2.0)   # resting on the ground
    return Box(center=center, size=size, yaw=_number(value.get('yaw', 0.0), f'{where}.yaw'))


def _mapping(value: object, where: str) -> dict:
    if not isinstance(value, dict):
        raise LayoutError(f'{where}: expected a mapping, got {_describe(value)}')
    return value


def _sequence(value: object, where: str) -> list:
    if not isinstance(value, list):
        raise LayoutError(f'{where}: expected a list, got {_describe(value)}')
    return value


def _check_keys(value: dict, where: str, required, optional) -> None:
    missing = [k for k in required if k not in value]
    if missing:
        raise LayoutError(f"{where}: missing required key(s): {', '.join(missing)}")
    allowed = set(required) | set(optional)
    unknown = sorted(str(k) for k in value if k not in allowed)
    if unknown:
        raise LayoutError(
            f"{where}: unknown key(s): {', '.join(unknown)} "
            f"(allowed: {', '.join(sorted(allowed))})")


def _number(value: object, where: str, *, positive: bool = False,
            minimum: float | None = None, maximum: float | None = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise LayoutError(f'{where}: expected a finite number, got {value!r}')
    value = float(value)
    if positive and value <= 0.0:
        raise LayoutError(f'{where}: must be positive, got {value}')
    if minimum is not None and value < minimum:
        raise LayoutError(f'{where}: must be at least {minimum}, got {value}')
    if maximum is not None and value > maximum:
        raise LayoutError(f'{where}: must be at most {maximum}, got {value}')
    return value


def _vector(value: object, where: str, lengths: int | tuple[int, ...]) -> tuple[float, ...]:
    lengths = (lengths,) if isinstance(lengths, int) else lengths
    if not isinstance(value, list) or len(value) not in lengths:
        expected = ' or '.join(str(n) for n in lengths)
        raise LayoutError(f'{where}: expected a list of {expected} numbers, got {value!r}')
    return tuple(_number(v, f'{where}[{i}]') for i, v in enumerate(value))


def _describe(value: object) -> str:
    return f'{type(value).__name__} {value!r}'
