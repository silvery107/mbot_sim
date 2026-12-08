import math

from mbot_sim_tools import gt_eval
from mbot_sim_tools.maps import (cell_centers, classify, compare_maps, load_map, near_cells,
                                 OccupancyMap, read_pgm, surface_cells, write_pgm)
import numpy as np
import pytest

RES = 0.01
OCC, FREE, UNKNOWN = 0, 254, 205


def _maze(rows=80, cols=100):
    """Ground truth: an outer box (2 cells thick) and one inner wall, free inside."""
    img = np.full((rows, cols), FREE, dtype=np.uint8)
    img[:2, :] = img[-2:, :] = img[:, :2] = img[:, -2:] = OCC
    img[20:60, 50:52] = OCC
    return img


def _grid(img, origin=(0.0, 0.0, 0.0), res=RES):
    occupied, free = classify(img)
    return OccupancyMap(occupied, free, res, origin)


def _save(tmp_path, name, img, origin=(0.0, 0.0, 0.0), res=RES):
    write_pgm(tmp_path / f'{name}.pgm', img)
    (tmp_path / f'{name}.yaml').write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: {res}\n'
        f'origin: [{origin[0]}, {origin[1]}, {origin[2]}]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    return tmp_path / f'{name}.yaml'


def test_pgm_round_trip_with_comment(tmp_path):
    img = np.arange(12, dtype=np.uint8).reshape(3, 4) * 20
    write_pgm(tmp_path / 'a.pgm', img)
    np.testing.assert_array_equal(read_pgm(tmp_path / 'a.pgm'), img)
    (tmp_path / 'b.pgm').write_bytes(b'P5\n# CREATOR: map_saver\n4 3\n255\n' + img.tobytes())
    np.testing.assert_array_equal(read_pgm(tmp_path / 'b.pgm'), img)
    (tmp_path / 'c.pgm').write_text('P2\n4 3\n255\n' + ' '.join(map(str, img.ravel())))
    np.testing.assert_array_equal(read_pgm(tmp_path / 'c.pgm'), img)


def test_classify_trinary_and_negate():
    img = np.array([[OCC, UNKNOWN, FREE]], dtype=np.uint8)
    occ, free = classify(img, free_thresh=0.196)  # with nav2's 0.25, 205 reads as free
    assert occ.tolist() == [[True, False, False]]
    assert free.tolist() == [[False, False, True]]
    occ, free = classify(img, negate=1)
    assert occ.tolist() == [[False, True, True]]
    assert free.tolist() == [[True, False, False]]


def test_load_map_and_cell_centers(tmp_path):
    img = np.full((3, 4), FREE, dtype=np.uint8)
    img[0, 0] = OCC  # top-left pixel is the highest row of the map
    m = load_map(_save(tmp_path, 'm', img, origin=(-1.0, 2.0, 0.0), res=0.5))
    assert m.shape == (3, 4) and m.resolution == 0.5
    assert m.occupied.sum() == 1 and m.free.sum() == 11
    np.testing.assert_allclose(cell_centers(m, m.occupied), [[-0.75, 3.25]])


def test_surface_cells():
    occ = np.zeros((5, 5), dtype=bool)
    occ[1:4, 1:4] = True
    surface = surface_cells(occ)
    assert surface.sum() == 8 and not surface[2, 2]


def test_near_cells_tolerance():
    m = _grid(_maze())
    wall_centre = cell_centers(m, m.occupied)[:1]
    assert near_cells(m, m.occupied, wall_centre, 0.0).all()
    probe = np.array([[0.5, 0.405]])  # free space, 0.005 m from an inner wall cell centre
    assert near_cells(m, m.occupied, probe, 0.006).all()
    assert not near_cells(m, m.occupied, probe, 0.004).any()
    assert not near_cells(m, m.occupied, probe - [0.05, 0.0], 0.02).any()


def test_identical_maps():
    truth = _grid(_maze())
    c = compare_maps(truth, truth)
    assert c.precision == 1.0 and c.recall == 1.0 and c.f1 == 1.0
    assert c.num_truth_cells < truth.occupied.sum()  # surface cells only
    assert compare_maps(truth, truth, truth_cells='all').num_truth_cells == truth.occupied.sum()


def test_small_shift_within_tolerance():
    truth = _grid(_maze())
    estimate = _grid(_maze(), origin=(0.01, -0.01, 0.0))
    c = compare_maps(estimate, truth, tolerance=0.02)
    assert c.precision == 1.0 and c.recall == 1.0


def test_large_shift_and_alignment():
    truth = _grid(_maze())
    estimate = _grid(_maze(), origin=(0.05, 0.0, 0.0))
    c = compare_maps(estimate, truth)
    assert c.precision < 0.8 and c.recall < 0.8
    c = compare_maps(estimate, truth, world_T_map=(-0.05, 0.0, 0.0))
    assert c.precision == 1.0 and c.recall == 1.0


def test_rotated_map_frame():
    img = _maze()
    rows, cols = img.shape
    # The same walls seen from a map frame rotated by +90 deg in the world.
    estimate = _grid(np.flipud(img).T, origin=(0.0, -cols * RES, 0.0))
    truth = _grid(img)
    c = compare_maps(estimate, truth, world_T_map=(0.0, 0.0, math.pi / 2))
    assert c.precision == pytest.approx(1.0) and c.recall == pytest.approx(1.0)
    assert compare_maps(estimate, truth).precision < 0.5


def test_spurious_and_missing_walls():
    truth = _grid(_maze())
    spurious = _maze()
    spurious[30:35, 20:25] = OCC  # an obstacle that does not exist
    c = compare_maps(_grid(spurious), truth)
    assert c.recall == 1.0 and c.precision == pytest.approx(1.0 - 25 / c.num_map_cells)
    missing = _maze()
    missing[20:60, 50:52] = FREE  # inner wall not mapped
    c = compare_maps(_grid(missing), truth)
    assert c.precision == 1.0 and c.recall == pytest.approx(1.0 - 80 / c.num_truth_cells)


def test_coarser_estimate():
    img = _maze()
    occ = classify(img)[0]
    coarse_occ = occ.reshape(40, 2, 50, 2).any(axis=(1, 3))
    coarse = np.where(coarse_occ, OCC, FREE).astype(np.uint8)
    c = compare_maps(_grid(coarse, res=0.02), _grid(img), tolerance=0.02)
    assert c.precision == 1.0 and c.recall == 1.0


def test_gt_eval_map_command(tmp_path, capsys):
    truth = _save(tmp_path, 'ground_truth', _maze())
    estimate = _save(tmp_path, 'my_map', _maze(), origin=(0.05, 0.0, 0.0))
    assert gt_eval.main(['map', str(estimate), '--truth', str(truth),
                         '--world-to-map', '-0.05', '0', '0']) == 0
    out = capsys.readouterr().out
    assert 'precision 1.000' in out and 'recall    1.000' in out
