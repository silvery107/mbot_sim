"""Layout schema validation and lookup."""

import math
from pathlib import Path

from mbot_sim_gazebo.layout import (
    DEFAULT_GROUND_TRUTH_RESOLUTION, DEFAULT_WALL_HEIGHT, DEFAULT_WALL_THICKNESS, LayoutError,
    load_layout, resolve_layout)
import pytest
import yaml

LAYOUT_DIR = Path(__file__).resolve().parents[1] / 'layouts'
SHIPPED = {'maze1': 'occupancy', 'maze2': 'occupancy', 'grid_maze_example': 'segments'}


def write_layout(tmp_path, data, name='layout.yaml'):
    path = tmp_path / name
    path.write_text(yaml.safe_dump(data))
    return path


@pytest.fixture
def map_dir(tmp_path):
    """Write a tiny valid map next to the layout files."""
    (tmp_path / 'tiny.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([254, 254, 0, 254]))
    (tmp_path / 'tiny.yaml').write_text(
        'image: tiny.pgm\nresolution: 0.1\norigin: [0, 0, 0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return tmp_path


def segments(**extra):
    return {'name': 'w', 'kind': 'segments', **extra}


@pytest.mark.parametrize('name,kind', SHIPPED.items())
def test_shipped_layouts_load(name, kind):
    layout = load_layout(resolve_layout(name, [LAYOUT_DIR]))
    assert layout.name == name
    assert layout.kind == kind
    if kind == 'occupancy':
        assert layout.occupancy.map_yaml.is_file()
        assert layout.occupancy.fill_enclosed_unknown
    else:
        assert len(layout.segments.walls) == 7
        assert len(layout.segments.boxes) == 16
        assert [t.id for t in layout.tags] == [1, 2]


def test_resolve_layout_accepts_paths_and_reports_available(tmp_path):
    path = LAYOUT_DIR / 'maze1.yaml'
    assert resolve_layout(str(path), [tmp_path]) == path.resolve()
    with pytest.raises(LayoutError, match='available: .*maze1'):
        resolve_layout('no_such_world', [LAYOUT_DIR])


def test_occupancy_defaults(map_dir):
    layout = load_layout(write_layout(map_dir, {'name': 'm', 'kind': 'occupancy',
                                                'map': 'tiny.yaml'}))
    assert layout.wall_height == DEFAULT_WALL_HEIGHT
    assert (layout.spawn.x, layout.spawn.y, layout.spawn.yaw) == (0.0, 0.0, 0.0)
    assert layout.tags == ()
    assert layout.occupancy.occupied_threshold is None
    assert layout.occupancy.map_yaml == (map_dir / 'tiny.yaml').resolve()
    assert layout.segments is None


def test_map_path_falls_back_to_layout_parent(map_dir):
    (map_dir / 'layouts').mkdir()
    (map_dir / 'maps').mkdir()
    for name in ('tiny.pgm', 'tiny.yaml'):
        (map_dir / name).rename(map_dir / 'maps' / name)
    path = write_layout(map_dir / 'layouts',
                        {'name': 'm', 'kind': 'occupancy', 'map': 'maps/tiny.yaml'})
    assert load_layout(path).occupancy.map_yaml == (map_dir / 'maps' / 'tiny.yaml').resolve()


def test_segments_defaults_and_conversions(tmp_path):
    layout = load_layout(write_layout(tmp_path, segments(
        walls=[{'from': [0, 0], 'to': [1, 0]}, {'from': [0, 0], 'to': [0, 1], 'thickness': 0.05}],
        boxes=[{'center': [1, 1], 'size': [0.1, 0.2, 0.3]},
               {'center': [2, 2, 0.5], 'size': [0.1, 0.1, 0.1], 'yaw': 0.3}],
        tags=[{'id': 7, 'position': [0.5, 0.01, 0.1], 'size': 0.054}],
        spawn={'x': 0.5, 'y': 0.5})))
    walls, boxes = layout.segments.walls, layout.segments.boxes
    assert walls[0].thickness == DEFAULT_WALL_THICKNESS
    assert walls[0].height == DEFAULT_WALL_HEIGHT
    assert walls[1].thickness == 0.05
    assert boxes[0].center == (1.0, 1.0, 0.15)      # resting on the ground
    assert boxes[1].center == (2.0, 2.0, 0.5)
    assert layout.tags[0].yaw == 0.0
    assert layout.spawn.yaw == 0.0
    assert layout.segments.ground_truth_resolution == DEFAULT_GROUND_TRUTH_RESOLUTION


@pytest.mark.parametrize('data,message', [
    ({'name': 'w'}, 'missing required key.*kind'),
    ({'name': 'w', 'kind': 'lines'}, 'kind: expected one of occupancy, segments'),
    ({'kind': 'segments'}, 'missing required key.*name'),
    (segments(name='maze 1'), 'name: expected letters'),
    (segments(wal_height=0.2), r'unknown key\(s\): wal_height'),
    (segments(wall_height=-0.1), 'wall_height: must be positive'),
    (segments(wall_height='tall'), 'wall_height: expected a finite number'),
    (segments(walls=[{'from': [0, 0, 0], 'to': [1, 0]}]),
     r'walls\[0\].from: expected a list of 2'),
    (segments(walls=[{'from': [1, 1], 'to': [1, 1]}]), r'walls\[0\]: from and to are the same'),
    (segments(walls=[{'from': [0, 0], 'to': [1, 0], 'thickness': 0}]),
     'thickness: must be positive'),
    (segments(walls={'from': [0, 0]}), 'walls: expected a list'),
    (segments(boxes=[{'center': [0, 0], 'size': [0.1, -0.1, 0.2]}]),
     'every entry must be positive'),
    (segments(boxes=[{'center': [0, 0]}]), r'boxes\[0\]: missing required key.*size'),
    (segments(tags=[{'id': 1, 'position': [0, 0, 0], 'size': 0.05},
                    {'id': 1, 'position': [1, 0, 0], 'size': 0.05}]),
     r'duplicate tag id\(s\) \[1\]'),
    (segments(tags=[{'id': True, 'position': [0, 0, 0], 'size': 0.05}]),
     'id: expected an integer'),
    (segments(tags=[{'id': 1, 'position': [0, 0], 'size': 0.05}]),
     'position: expected a list of 3'),
    (segments(spawn={'x': 0, 'theta': 1}), r'spawn: unknown key\(s\): theta'),
    (segments(ground_truth_resolution=0), 'ground_truth_resolution: must be positive'),
    (segments(map='m.yaml'), r'unknown key\(s\): map'),
    ({'name': 'm', 'kind': 'occupancy'}, 'missing required key.*map'),
    ({'name': 'm', 'kind': 'occupancy', 'map': 'missing.yaml'}, 'missing.yaml not found'),
    ({'name': 'm', 'kind': 'occupancy', 'map': 'tiny.yaml', 'occupied_threshold': 1.5},
     'occupied_threshold: must be at most 1.0'),
    ({'name': 'm', 'kind': 'occupancy', 'map': 'tiny.yaml', 'fill_enclosed_unknown': 'yes please'},
     'fill_enclosed_unknown: expected true or false'),
    ({'name': 'm', 'kind': 'occupancy', 'map': 'tiny.yaml', 'walls': []},
     r'unknown key\(s\): walls'),
    ([1, 2], 'expected a mapping'),
])
def test_schema_errors_name_the_file_and_key(map_dir, data, message):
    path = write_layout(map_dir, data, name='bad_layout.yaml')
    with pytest.raises(LayoutError, match=message) as info:
        load_layout(path)
    assert 'bad_layout.yaml' in str(info.value)


def test_unreadable_files(tmp_path):
    with pytest.raises(LayoutError, match='layout file not found'):
        load_layout(tmp_path / 'nope.yaml')
    bad = tmp_path / 'bad.yaml'
    bad.write_text('name: [unclosed\n')
    with pytest.raises(LayoutError, match='invalid YAML'):
        load_layout(bad)


def test_non_finite_numbers_are_rejected(tmp_path):
    path = write_layout(tmp_path, segments(spawn={'x': math.inf}))
    with pytest.raises(LayoutError, match=r'spawn.x: expected a finite number'):
        load_layout(path)
