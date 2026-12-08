"""
map_server occupancy maps (pgm + yaml) and map-to-ground-truth comparison (no ROS imports).

Pixel classification follows nav2 map_server: with negate 0 the occupancy of a
pixel is (255 - value) / 255. It is occupied above occupied_thresh, free below
free_thresh and unknown otherwise. Row 0 of the image is the top of the map.
"""

from dataclasses import dataclass
import math
from pathlib import Path

from mbot_sim_tools.geometry import inverse, transform_points
import numpy as np
import yaml


@dataclass
class OccupancyMap:
    """Occupied and free cells of a map_server map."""

    occupied: np.ndarray    # bool (rows, cols), row 0 at the top
    free: np.ndarray        # bool (rows, cols)
    resolution: float       # m per cell
    origin: tuple           # (x, y, yaw) of the lower-left corner of the image

    @property
    def shape(self):
        return self.occupied.shape


def _pgm_tokens(data):
    """Split the header of a PGM file into tokens, return (tokens, offset of the raster)."""
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b'\r', b''):
                i += 1
            continue
        start = i
        while data[i:i + 1] and not data[i:i + 1].isspace():
            i += 1
        tokens.append(data[start:i].decode('ascii'))
    return tokens, i + 1  # exactly one whitespace byte separates header and raster


def read_pgm(path):
    """Read a binary (P5) or ASCII (P2) PGM file into a uint8 array scaled to 0..255."""
    data = Path(path).read_bytes()
    (magic, width, height, maxval), offset = _pgm_tokens(data)
    width, height, maxval = int(width), int(height), int(maxval)
    if magic == 'P5':
        dtype = np.dtype('u1') if maxval < 256 else np.dtype('>u2')
        img = np.frombuffer(data, dtype=dtype, count=width * height, offset=offset)
    elif magic == 'P2':
        img = np.array(data[offset:].split()[:width * height], dtype=np.int64)
    else:
        raise ValueError(f'{path}: unsupported image format {magic}, expected PGM (P5 or P2)')
    img = img.reshape(height, width)
    if maxval != 255:
        img = np.rint(img * (255.0 / maxval))
    return img.astype(np.uint8)


def write_pgm(path, img):
    img = np.asarray(img, dtype=np.uint8)
    header = f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode('ascii')
    Path(path).write_bytes(header + img.tobytes())


def classify(img, negate=0, occupied_thresh=0.65, free_thresh=0.25):
    """Return (occupied, free) boolean grids from an 8-bit grayscale image."""
    value = np.asarray(img, dtype=float) / 255.0
    occ = value if negate else 1.0 - value
    return occ > occupied_thresh, occ < free_thresh


def load_map(yaml_path):
    """Load a map_server YAML file and its image."""
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    image = Path(meta['image'])
    if not image.is_absolute():
        image = yaml_path.parent / image
    if image.suffix.lower() == '.pgm':
        img = read_pgm(image)
    else:
        from PIL import Image  # only needed for non-PGM maps
        img = np.asarray(Image.open(image).convert('L'))
    if meta.get('mode', 'trinary') not in ('trinary', 'scale'):
        raise ValueError(f'{yaml_path}: only trinary and scale maps are supported')
    occupied, free = classify(img, int(meta.get('negate', 0)),
                              float(meta.get('occupied_thresh', 0.65)),
                              float(meta.get('free_thresh', 0.25)))
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    return OccupancyMap(occupied, free, float(meta['resolution']),
                        (float(origin[0]), float(origin[1]), float(origin[2])))


def cell_centers(grid, mask):
    """Return (N, 2) map-frame centres of the cells selected by mask."""
    rows, cols = np.nonzero(mask)
    local = np.column_stack(((cols + 0.5) * grid.resolution,
                             (grid.shape[0] - rows - 0.5) * grid.resolution))
    return transform_points(grid.origin, local)


def surface_cells(occupied):
    """Occupied cells with at least one 4-neighbour that is not occupied."""
    padded = np.pad(occupied, 1, constant_values=False)
    interior = (padded[:-2, 1:-1] & padded[2:, 1:-1] & padded[1:-1, :-2] & padded[1:-1, 2:])
    return occupied & ~interior


def near_cells(grid, mask, points, tolerance):
    """Return, per map-frame point, whether a cell selected by mask is within tolerance."""
    pts = transform_points(inverse(grid.origin), points)
    res = grid.resolution
    rows_total, cols_total = grid.shape
    col = np.floor(pts[:, 0] / res).astype(int)
    row_up = np.floor(pts[:, 1] / res).astype(int)  # counted from the bottom row
    reach = int(math.ceil(tolerance / res)) + 1
    hit = np.zeros(len(pts), dtype=bool)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            c, ru = col + dc, row_up + dr
            inside = np.nonzero((c >= 0) & (c < cols_total) & (ru >= 0) & (ru < rows_total))[0]
            ci, rui = c[inside], ru[inside]
            selected = mask[rows_total - 1 - rui, ci]
            dx = (ci + 0.5) * res - pts[inside, 0]
            dy = (rui + 0.5) * res - pts[inside, 1]
            d2 = dx * dx + dy * dy
            hit[inside] |= selected & (d2 <= tolerance ** 2 + 1e-12)
    return hit


@dataclass(frozen=True)
class MapComparison:
    """Precision and recall of the occupied cells of a map against ground truth."""

    precision: float
    recall: float
    f1: float
    num_map_cells: int
    num_truth_cells: int
    map_cells_matched: int
    truth_cells_matched: int


def compare_maps(estimate, truth, world_T_map=(0.0, 0.0, 0.0), tolerance=0.02,
                 truth_cells='surface'):
    """
    Compare the occupied cells of an estimated map with a ground-truth grid.

    world_T_map is the pose of the estimated map frame in the world frame of the
    ground truth. Precision is the fraction of occupied map cells within
    tolerance of a ground-truth occupied cell. Recall is the fraction of
    ground-truth cells (wall surfaces by default, or 'all' occupied cells) within
    tolerance of an occupied map cell.
    """
    world_T_map = tuple(float(v) for v in world_T_map)
    est_pts = transform_points(world_T_map, cell_centers(estimate, estimate.occupied))
    precision_hits = near_cells(truth, truth.occupied, est_pts, tolerance)

    truth_mask = surface_cells(truth.occupied) if truth_cells == 'surface' else truth.occupied
    truth_pts = transform_points(inverse(world_T_map), cell_centers(truth, truth_mask))
    recall_hits = near_cells(estimate, estimate.occupied, truth_pts, tolerance)

    precision = precision_hits.mean() if len(precision_hits) else 0.0
    recall = recall_hits.mean() if len(recall_hits) else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall > 0 else 0.0
    return MapComparison(float(precision), float(recall), float(f1),
                         len(est_pts), len(truth_pts),
                         int(precision_hits.sum()), int(recall_hits.sum()))
