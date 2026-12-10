"""Floor texture and mesh of the sim worlds."""

from mbot_sim_gazebo.floor_assets import BASE_RGB, terrazzo_image, write_floor_obj
import numpy as np


def test_terrazzo_is_seamless_and_repeatable():
    image = terrazzo_image(256).astype(float)
    assert image.shape == (256, 256, 3)
    assert np.array_equal(image, terrazzo_image(256).astype(float))
    # Across the tile edge the pixels change as little as between inner neighbours.
    inner = np.abs(image[100] - image[101]).mean()
    assert np.abs(image[0] - image[-1]).mean() < 1.5 * inner
    assert np.abs(image[:, 0] - image[:, -1]).mean() < 1.5 * inner
    # Light grey overall, with chips darker and lighter than the base.
    assert abs(image.mean() - np.mean(BASE_RGB)) < 20
    assert image.min() < 90 and image.max() > 200


def test_floor_obj_repeats_the_texture(tmp_path):
    write_floor_obj(tmp_path / 'floor.obj', 20.0, tile=1.0)
    lines = (tmp_path / 'floor.obj').read_text().splitlines()
    vertices = [tuple(map(float, line.split()[1:])) for line in lines if line.startswith('v ')]
    uvs = [tuple(map(float, line.split()[1:])) for line in lines if line.startswith('vt ')]
    assert vertices == [(-10, -10, 0), (10, -10, 0), (10, 10, 0), (-10, 10, 0)]
    assert uvs == [(0, 0), (20, 0), (20, 20), (0, 20)]
    assert 'vn 0 0 1' in lines
