"""World builder: SDF content, ground-truth grid, spawn file and grid helpers."""

import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

from mbot_sim_gazebo.layout import LayoutError, load_layout
from mbot_sim_gazebo.urdf_injector import CAMERA_RATE, IMU_RATE, JOINT_STATE_RATE, ODOMETRY_RATE
from mbot_sim_gazebo.world_builder import (
    BOX_COLOR, FREE, MIN_SPAWN_CLEARANCE, OCCUPIED, UNKNOWN, WALL_COLOR, build, classify,
    fill_enclosed_unknown, load_map, merge_rectangles, read_pgm, world_sdf, write_pgm)

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAYOUT_DIR = PACKAGE_ROOT / 'layouts'
LAYOUTS = ('maze1', 'maze2', 'grid_maze_example')
BASE_SYSTEMS = [
    ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
    ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
    ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
    ('gz-sim-imu-system', 'gz::sim::systems::Imu'),
]
SENSORS_SYSTEM = ('gz-sim-sensors-system', 'gz::sim::systems::Sensors')
GRID = 0.61   # grid_maze_example cell size


@pytest.fixture(scope='module')
def built(tmp_path_factory):
    """Build outputs per (layout name, camera), built once per module."""
    cache = {}

    def get(name, camera=False):
        if (name, camera) not in cache:
            out_dir = tmp_path_factory.mktemp(f'{name}_{camera}')
            cache[name, camera] = build(LAYOUT_DIR / f'{name}.yaml', out_dir, camera=camera)
        return cache[name, camera]
    return get


def maze_boxes(world):
    """(x, y, yaw, sx, sy) of every collision of model maze."""
    link = world.find("model[@name='maze']/link")
    boxes = []
    for collision in link.findall('collision'):
        x, y, _, _, _, yaw = map(float, collision.find('pose').text.split())
        sx, sy, _ = map(float, collision.find('geometry/box/size').text.split())
        boxes.append((x, y, yaw, sx, sy))
    return boxes


def grid_value(grid, x, y):
    cell = grid.cell_of(x, y)
    assert cell is not None, f'({x}, {y}) is outside the ground truth grid'
    return grid.data[cell]


@pytest.mark.parametrize('name', LAYOUTS)
def test_world_sdf_structure(built, name):
    result = built(name)
    root = ET.parse(result['world_sdf']).getroot()
    assert root.tag == 'sdf' and root.get('version') == '1.9'
    world = root.find('world')
    assert world.get('name') == name == result['name']
    assert world.find('physics/max_step_size').text == '0.005'
    assert float(world.find('physics/real_time_factor').text) == 1.0
    plugins = [(p.get('filename'), p.get('name')) for p in world.findall('plugin')]
    assert plugins == BASE_SYSTEMS
    assert world.find('scene/grid').text == 'false'
    # Shadows are off by default: in software rendering they cost more than
    # anything else in the camera image and the Gazebo window.
    assert world.find('scene/shadows').text == 'false'
    sun = world.find("light[@name='sun']")
    assert sun.get('type') == 'directional' and sun.find('cast_shadows').text == 'false'
    assert world.find("light[@name='fill']/cast_shadows").text == 'false'
    ground = world.find("model[@name='ground_plane']")
    assert ground.find('static').text == 'true'
    assert float(ground.find('link/collision/surface/friction/ode/mu').text) == 1.0
    floor_mesh = ground.find('link/visual/geometry/mesh/uri').text
    floor_texture = ground.find('link/visual/material/pbr/metal/albedo_map').text
    assert floor_mesh == f"file://{Path(result['world_sdf']).parent.resolve()}/meshes/floor.obj"
    assert Path(floor_mesh[len('file://'):]).is_file() and Path(floor_texture).is_file()
    assert [m.get('name') for m in world.findall('model')] == ['ground_plane', 'maze']

    maze = world.find("model[@name='maze']")
    assert maze.find('static').text == 'true'
    link = maze.find('link')
    collisions, visuals = link.findall('collision'), link.findall('visual')
    assert len(collisions) == len(visuals) == result['box_count']
    names = [e.get('name') for e in collisions + visuals]
    assert len(set(names)) == len(names)


def test_sensor_rates_divide_the_physics_rate(built):
    """Every sensor and plugin rate is a whole number of physics steps, so it stays exact."""
    world = ET.parse(built('maze1')['world_sdf']).getroot().find('world')
    physics_hz = 1.0 / float(world.find('physics/max_step_size').text)
    for rate in (IMU_RATE, ODOMETRY_RATE, JOINT_STATE_RATE, CAMERA_RATE):
        steps = physics_hz / rate
        assert steps >= 1 and steps == pytest.approx(round(steps)), rate


@pytest.mark.parametrize('name,low,high', [('maze1', 100, 600), ('maze2', 150, 900),
                                           ('grid_maze_example', 23, 23)])
def test_box_count_is_reasonable(built, name, low, high):
    assert low <= built(name)['box_count'] <= high


@pytest.mark.parametrize('name', LAYOUTS)
def test_spawn_file_and_cell(built, name):
    result = built(name)
    layout = load_layout(LAYOUT_DIR / f'{name}.yaml')
    spawn = yaml.safe_load(Path(result['spawn_yaml']).read_text())
    assert spawn == result['spawn'] == {'x': layout.spawn.x, 'y': layout.spawn.y,
                                        'yaw': layout.spawn.yaw}
    grid = load_map(result['ground_truth_yaml'])
    assert grid_value(grid, spawn['x'], spawn['y']) == FREE
    assert grid.clearance(spawn['x'], spawn['y']) >= MIN_SPAWN_CLEARANCE


@pytest.mark.parametrize('name', ['maze1', 'maze2'])
def test_occupancy_ground_truth_is_the_map_with_posts_filled(built, name):
    result = built(name)
    source = load_map(PACKAGE_ROOT / 'maps' / f'{name}.yaml')
    truth = load_map(result['ground_truth_yaml'])
    assert truth.data.shape == source.data.shape
    assert truth.origin == pytest.approx(source.origin)
    changed = truth.data != source.data
    assert np.all(source.data[changed] == UNKNOWN)
    assert np.all(truth.data[changed] == OCCUPIED)
    assert 0 < changed.sum() < 1000          # a handful of post interiors
    meta = yaml.safe_load(Path(result['ground_truth_yaml']).read_text())
    assert meta['mode'] == 'trinary' and meta['image'] == 'ground_truth.pgm'
    assert set(np.unique(read_pgm(result['ground_truth_pgm']))) <= {0, 205, 254}


@pytest.mark.parametrize('name', ['maze1', 'maze2'])
def test_occupancy_collisions_cover_exactly_the_occupied_cells(built, name):
    """Physics and lidar must see the same geometry."""
    result = built(name)
    truth = load_map(result['ground_truth_yaml'])
    res = truth.resolution
    covered = np.zeros(truth.data.shape, dtype=int)
    for x, y, yaw, sx, sy in maze_boxes(ET.parse(result['world_sdf']).getroot().find('world')):
        assert yaw == 0.0
        c0 = round((x - sx / 2 - truth.origin[0]) / res)
        r0 = round((y - sy / 2 - truth.origin[1]) / res)
        covered[r0:r0 + round(sy / res), c0:c0 + round(sx / res)] += 1
    assert covered.max() == 1                # disjoint boxes
    assert np.array_equal(covered == 1, truth.data == OCCUPIED)


def test_segments_ground_truth_has_walls_posts_and_free_cells(built):
    result = built('grid_maze_example')
    truth = load_map(result['ground_truth_yaml'])
    assert truth.resolution == 0.01
    assert not np.any(truth.data == UNKNOWN)
    layout = load_layout(LAYOUT_DIR / 'grid_maze_example.yaml')
    for wall in layout.segments.walls:
        for t in np.linspace(0.0, 1.0, 25):
            x = wall.start[0] + t * (wall.end[0] - wall.start[0])
            y = wall.start[1] + t * (wall.end[1] - wall.start[1])
            assert grid_value(truth, x, y) == OCCUPIED, (wall, x, y)
    for i in range(4):
        for j in range(4):       # posts, including their corners
            for dx, dy in ((0, 0), (0.015, 0.015), (-0.015, 0.015), (0.015, -0.015),
                           (-0.015, -0.015)):
                assert grid_value(truth, i * GRID + dx, j * GRID + dy) == OCCUPIED
    for i in range(3):
        for j in range(3):       # cell centres and points 0.2 m from them
            cx, cy = (i + 0.5) * GRID, (j + 0.5) * GRID
            for dx, dy in ((0, 0), (0.2, 0), (-0.2, 0), (0, 0.2), (0, -0.2)):
                assert grid_value(truth, cx + dx, cy + dy) == FREE
    # interior wall at x = 0.61 is 2 cells thick, the cells beside it are free
    assert grid_value(truth, 0.61 - 0.015, 1.5) == FREE
    assert grid_value(truth, 0.61 + 0.015, 1.5) == FREE
    # free margin outside the maze
    assert grid_value(truth, -0.2, -0.2) == FREE
    assert grid_value(truth, 2.0, 2.0) == FREE


def test_segments_wall_boxes(built):
    world = ET.parse(built('grid_maze_example')['world_sdf']).getroot().find('world')
    boxes = maze_boxes(world)
    south = boxes[0]                         # from (0, 0) to (1.83, 0)
    assert south == pytest.approx((0.915, 0.0, 0.0, 1.85, 0.02))   # square caps add 0.02
    north = boxes[2]                         # from (1.83, 1.83) to (0, 1.83)
    assert north[:2] == pytest.approx((0.915, 1.83))
    assert abs(north[2]) == pytest.approx(math.pi)
    post = boxes[7]
    assert post == pytest.approx((0.0, 0.0, 0.0, 0.05, 0.05))


def _have_libapriltag():
    from mbot_sim_gazebo.tag_assets import Custom48h12, TagAssetError
    try:
        Custom48h12().close()
    except TagAssetError:
        return False
    return True


def test_shadows_on_request(tmp_path):
    result = build(LAYOUT_DIR / 'grid_maze_example.yaml', tmp_path, shadows=True)
    world = ET.parse(result['world_sdf']).getroot().find('world')
    assert world.find('scene/shadows').text == 'true'
    assert world.find("light[@name='sun']/cast_shadows").text == 'true'
    assert world.find("light[@name='fill']/cast_shadows").text == 'false'


def test_make_world_cli_shadows(tmp_path, script_env):
    result = subprocess.run(
        [sys.executable, str(PACKAGE_ROOT / 'scripts' / 'make_world'), 'grid_maze_example',
         '-o', str(tmp_path), '--shadows'],
        capture_output=True, text=True, env=script_env, timeout=120)
    assert result.returncode == 0, result.stderr
    world = ET.parse(tmp_path / 'world.sdf').getroot().find('world')
    assert world.find('scene/shadows').text == 'true'


def test_world_sdf_tags_without_assets_fall_back_to_boxes():
    layout = load_layout(LAYOUT_DIR / 'grid_maze_example.yaml')
    world = ET.fromstring(world_sdf('w', [], layout.tags, camera=True)).find('world')
    visual = world.find("model[@name='tag_1']/link/visual")
    thickness, width, height = map(float, visual.find('geometry/box/size').text.split())
    assert thickness < 0.01
    assert width == height == pytest.approx(0.054 * 10 / 6)
    assert visual.find('material/pbr/metal/albedo_map').text == \
        'materials/textures/tag48_12_00001.png'


@pytest.mark.skipif(not _have_libapriltag(), reason='needs libapriltag (mbot_sim image)')
def test_camera_world_has_sensors_and_tags(built):
    plain = ET.parse(built('grid_maze_example')['world_sdf']).getroot().find('world')
    assert plain.find("model[@name='tag_1']") is None

    world = ET.parse(built('grid_maze_example', camera=True)['world_sdf']).getroot().find('world')
    plugins = world.findall('plugin')
    assert [(p.get('filename'), p.get('name')) for p in plugins] == BASE_SYSTEMS + [SENSORS_SYSTEM]
    assert plugins[-1].find('render_engine').text == 'ogre2'
    for tag_id in (1, 2):
        tag = world.find(f"model[@name='tag_{tag_id}']")
        assert tag.find('static').text == 'true'
        assert tag.find('link/collision') is None
        visual = tag.find('link/visual')
        mesh = Path(visual.find('geometry/mesh/uri').text.removeprefix('file://'))
        assert mesh.is_file()
        vertices = [list(map(float, line.split()[1:])) for line in mesh.read_text().splitlines()
                    if line.startswith('v ')]
        # Quad in the y-z plane, edge = 12 cells of 0.054 / 6 m (tag plus white margin).
        assert {v[0] for v in vertices} == {0.0}
        assert max(v[1] for v in vertices) * 2 == pytest.approx(0.054 / 6 * 12)
        metal = visual.find('material/pbr/metal')
        texture = Path(metal.find('albedo_map').text)
        assert texture.name == f'tag48_12_{tag_id:05d}.png' and texture.is_file()
        assert metal.find('emissive_map').text == str(texture)
        assert texture.read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'


def test_occupancy_camera_world_without_tags(built):
    world = ET.parse(built('maze1', camera=True)['world_sdf']).getroot().find('world')
    assert world.find("plugin[@name='gz::sim::systems::Sensors']") is not None
    assert [m.get('name') for m in world.findall('model')] == ['ground_plane', 'maze']


def test_spawn_inside_a_wall_is_rejected(tmp_path):
    path = tmp_path / 'blocked.yaml'
    path.write_text(yaml.safe_dump({
        'name': 'blocked', 'kind': 'segments',
        'walls': [{'from': [0, 0], 'to': [1, 0]}], 'spawn': {'x': 0.5, 'y': 0.0}}))
    with pytest.raises(LayoutError, match='occupied cell'):
        build(path, tmp_path / 'out')


def test_spawn_outside_the_map_is_rejected(tmp_path):
    path = tmp_path / 'far.yaml'
    path.write_text(yaml.safe_dump({
        'name': 'far', 'kind': 'occupancy', 'map': str(PACKAGE_ROOT / 'maps' / 'maze1.yaml'),
        'spawn': {'x': 50.0, 'y': 0.0}}))
    with pytest.raises(LayoutError, match='outside the map'):
        build(path, tmp_path / 'out')


# ---------------------------------------------------------------- helpers


@pytest.mark.parametrize('seed', range(20))
def test_merge_rectangles_covers_mask_exactly(seed):
    rng = np.random.default_rng(seed)
    mask = rng.random((rng.integers(1, 40), rng.integers(1, 40))) < rng.uniform(0.1, 0.9)
    covered = np.zeros(mask.shape, dtype=int)
    rects = merge_rectangles(mask)
    for r0, c0, r1, c1 in rects:
        assert r0 < r1 and c0 < c1
        covered[r0:r1, c0:c1] += 1
    assert covered.max(initial=0) <= 1
    assert np.array_equal(covered == 1, mask)
    runs = sum(len(np.flatnonzero(np.diff(np.r_[0, row.astype(int), 0]) == 1)) for row in mask)
    assert len(rects) <= runs


def test_merge_rectangles_merges_identical_runs():
    mask = np.zeros((10, 10), dtype=bool)
    mask[2:8, 3:5] = True        # one vertical wall
    mask[0, :] = True            # one horizontal wall
    assert merge_rectangles(mask) == [(0, 0, 1, 10), (2, 3, 8, 5)]


def test_fill_enclosed_unknown():
    data = np.full((12, 16), FREE, dtype=np.int8)
    data[2:6, 2:6] = OCCUPIED            # post ring with an unknown core
    data[3:5, 3:5] = UNKNOWN
    data[8, 8] = UNKNOWN                 # unknown speck in free space
    data[0:3, 12:16] = UNKNOWN           # unknown touching the border
    data[6:12, 9:15] = OCCUPIED          # large enclosed unknown region
    data[7:11, 10:14] = UNKNOWN
    filled, count = fill_enclosed_unknown(data, max_cells=10)
    assert count == 1
    assert np.all(filled[3:5, 3:5] == OCCUPIED)
    assert filled[8, 8] == UNKNOWN
    assert np.all(filled[0:3, 12:16] == UNKNOWN)
    assert np.all(filled[7:11, 10:14] == UNKNOWN)
    filled, count = fill_enclosed_unknown(data, max_cells=100)
    assert count == 2 and np.all(filled[7:11, 10:14] == OCCUPIED)


def test_classify_follows_map_server_rules():
    image = np.array([[0, 100, 205, 254, 255]], dtype=np.uint8)
    # occupancy 1.0, 0.61, 0.196 (map_saver unknown), 0.004, 0.0
    assert classify(image, 'trinary', False, 0.65, 0.25).tolist() == [
        [OCCUPIED, UNKNOWN, UNKNOWN, FREE, FREE]]
    assert classify(image, 'trinary', False, 0.5, 0.25).tolist() == [
        [OCCUPIED, OCCUPIED, UNKNOWN, FREE, FREE]]
    # negate: occupancy 0.0, 0.39, 0.80, 0.996, 1.0
    assert classify(image, 'trinary', True, 0.65, 0.25).tolist() == [
        [FREE, UNKNOWN, OCCUPIED, OCCUPIED, OCCUPIED]]
    raw = np.array([[0, 30, 100, 255]], dtype=np.uint8)
    assert classify(raw, 'raw', False, 0.65, 0.25).tolist() == [
        [FREE, UNKNOWN, OCCUPIED, UNKNOWN]]


def test_load_map_orientation_and_threshold_override(tmp_path):
    # image rows run top to bottom, grid rows bottom to top
    write_pgm(tmp_path / 'm.pgm', np.array([[0, 254], [100, 205]], dtype=np.uint8))
    (tmp_path / 'm.yaml').write_text(
        'image: m.pgm\nmode: trinary\nresolution: 0.5\norigin: [1.0, 2.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    grid = load_map(tmp_path / 'm.yaml')
    assert grid.data.tolist() == [[UNKNOWN, UNKNOWN], [OCCUPIED, FREE]]
    assert grid.cell_of(1.25, 2.75) == (1, 0)
    assert grid.cell_of(0.9, 2.0) is None
    assert load_map(tmp_path / 'm.yaml', occupied_threshold=0.5).data[0, 0] == OCCUPIED


def test_pgm_round_trip_and_ascii(tmp_path):
    image = np.arange(12, dtype=np.uint8).reshape(3, 4) * 20
    write_pgm(tmp_path / 'a.pgm', image)
    assert np.array_equal(read_pgm(tmp_path / 'a.pgm'), image)
    (tmp_path / 'b.pgm').write_text('P2\n# comment\n2 2\n15\n0 15\n5 10\n')
    assert read_pgm(tmp_path / 'b.pgm').tolist() == [[0, 255], [85, 170]]


# ---------------------------------------------------------------- CLI


def test_make_world_cli(tmp_path, script_env):
    result = subprocess.run(
        [sys.executable, str(PACKAGE_ROOT / 'scripts' / 'make_world'), 'grid_maze_example',
         '-o', str(tmp_path), '--camera'],
        capture_output=True, text=True, env=script_env, timeout=120)
    assert result.returncode == 0, result.stderr
    assert 'box_count: 23' in result.stdout
    for name in ('world.sdf', 'ground_truth.pgm', 'ground_truth.yaml', 'spawn.yaml'):
        assert (tmp_path / name).is_file()

    result = subprocess.run(
        [sys.executable, str(PACKAGE_ROOT / 'scripts' / 'make_world'), 'no_such_world'],
        capture_output=True, text=True, env=script_env, timeout=120)
    assert result.returncode == 1
    assert "unknown world 'no_such_world'" in result.stderr


def test_walls_yellow_and_posts_blue(built):
    world = ET.parse(built('grid_maze_example')['world_sdf']).getroot().find('world')
    colours = {}
    for visual in world.findall("model[@name='maze']/link/visual"):
        sx, sy, _ = map(float, visual.find('geometry/box/size').text.split())
        kind = 'post' if max(sx, sy) <= 0.05 else 'wall'
        colours.setdefault(kind, set()).add(visual.find('material/diffuse').text)
    assert colours == {'wall': {WALL_COLOR}, 'post': {BOX_COLOR}}


def test_floor_centred_on_the_maze(built):
    world = ET.parse(built('grid_maze_example')['world_sdf']).getroot().find('world')
    pose = world.find("model[@name='ground_plane']/link/visual/pose").text.split()
    assert [float(v) for v in pose[:2]] == pytest.approx([0.915, 0.915], abs=1e-3)
