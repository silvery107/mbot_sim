"""Tests of the AprilTag texture and mesh generator (needs libapriltag)."""

import numpy as np
import pytest

from mbot_sim_gazebo import tag_assets
from mbot_sim_gazebo.tag_assets import (
    BORDER_CELLS, Custom48h12, MARGIN_CELLS, PIXELS_PER_CELL, TAG_CELLS, TagAssetError,
    inner_id, plate_edge, tag_image, write_png, write_quad_obj)


def _family():
    try:
        return Custom48h12()
    except TagAssetError:
        pytest.skip('needs libapriltag (mbot_sim image)')


def test_cells_have_the_reversed_border_layout():
    with _family() as family:
        cells = family.cells(1)
    assert cells.shape == (TAG_CELLS, TAG_CELLS)
    assert set(np.unique(cells)) <= {0, 255}
    # Custom48h12: black ring at width 8 (index 1 and 8), white ring at width 6 (2 and 7).
    assert (cells[1, 1:9] == 0).all() and (cells[8, 1:9] == 0).all()
    assert (cells[2, 2:8] == 255).all() and (cells[7, 2:8] == 255).all()


def test_distinct_ids_give_distinct_codes():
    with _family() as family:
        assert not np.array_equal(family.cells(1), family.cells(2))


def test_nested_tag_fills_the_centre():
    ppc = PIXELS_PER_CELL
    with _family() as family:
        image = tag_image(family, 3)
        inner = family.cells(30)
    assert image.shape == ((TAG_CELLS + 2 * MARGIN_CELLS) * ppc,) * 2
    assert (image[:MARGIN_CELLS * ppc] == 255).all()
    hole = (MARGIN_CELLS + 4) * ppc
    step = 2 * ppc // TAG_CELLS
    sampled = image[hole + step // 2:hole + 2 * ppc:step, hole + step // 2:hole + 2 * ppc:step]
    np.testing.assert_array_equal(sampled, inner)


def test_inner_ids_follow_the_course_config():
    assert [inner_id(i) for i in (0, 1, 9, 10, 30)] == [None, 10, 90, None, None]


def test_plate_edge_includes_the_margin():
    assert plate_edge(0.054) == pytest.approx(0.054 / BORDER_CELLS * (TAG_CELLS + 2))


def test_png_and_obj_writers(tmp_path):
    write_png(tmp_path / 'a.png', np.zeros((3, 4), dtype=np.uint8))
    assert (tmp_path / 'a.png').read_bytes()[:8] == b'\x89PNG\r\n\x1a\n'
    write_quad_obj(tmp_path / 'q.obj', 0.1)
    lines = (tmp_path / 'q.obj').read_text().splitlines()
    assert sum(line.startswith('v ') for line in lines) == 4
    assert 'vn 1 0 0' in lines


def test_missing_library_is_reported(monkeypatch):
    monkeypatch.setenv('AMENT_PREFIX_PATH', '')
    monkeypatch.setattr(tag_assets.ctypes.util, 'find_library', lambda name: None)
    with pytest.raises(TagAssetError, match='libapriltag'):
        Custom48h12()
