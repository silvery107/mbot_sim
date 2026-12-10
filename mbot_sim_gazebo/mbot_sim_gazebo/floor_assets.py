"""
Floor texture and mesh of the sim worlds: a terrazzo floor like the lab's.

The texture is drawn here, so the repository holds no image files: stone
chips in greys and warm tones on a light grey base, with soft mottling. It
tiles seamlessly, and the floor mesh repeats it every FLOOR_TILE metres.
Only the camera and the Gazebo window see the floor. The lidar emulator and
the ground truth use the layout geometry alone.
"""

from pathlib import Path

from mbot_sim_gazebo.tag_assets import write_png
import numpy as np

TEXTURE_PX = 1024          # texture edge in pixels, so one pixel is about 1 mm
FLOOR_TILE = 1.0           # m of floor covered by one texture tile
FLOOR_EDGE = 20.0          # m, edge of the square floor centred on the maze
BASE_RGB = (184, 181, 174)
# (rgb, share of the chips, radius range in pixels)
CHIPS = (
    ((108, 107, 104), 0.30, (1, 3)),
    ((148, 145, 140), 0.30, (1, 3)),
    ((224, 222, 216), 0.25, (1, 3)),
    ((166, 149, 128), 0.10, (1, 2)),
    ((62, 62, 64), 0.05, (1, 2)),
)
CHIP_COVER = 0.22          # share of the floor covered by chips


def _disk(radius: int) -> tuple[np.ndarray, np.ndarray]:
    d = np.arange(-radius, radius + 1)
    dy, dx = np.meshgrid(d, d, indexing='ij')
    inside = dx ** 2 + dy ** 2 <= radius ** 2 + radius
    return dy[inside], dx[inside]


def terrazzo_image(px: int = TEXTURE_PX, seed: int = 550) -> np.ndarray:
    """Return a seamless terrazzo texture, shape (px, px, 3), uint8."""
    rng = np.random.default_rng(seed)
    image = np.empty((px, px, 3))
    image[:] = BASE_RGB

    # Mottling from waves with whole periods per tile, so the edges match.
    v, u = np.mgrid[0:px, 0:px] / px
    mottle = np.zeros((px, px))
    for _ in range(14):
        kx, ky = rng.integers(-4, 5, 2)
        if kx or ky:
            mottle += rng.normal() * np.cos(2 * np.pi * (kx * u + ky * v) + rng.uniform(0, 6.3))
    image += (6.0 * mottle / (np.abs(mottle).max() + 1e-9))[..., None]
    image += rng.normal(0.0, 3.0, (px, px))[..., None]

    for rgb, share, (r_min, r_max) in CHIPS:
        for radius in range(r_min, r_max + 1):
            dy, dx = _disk(radius)
            count = int(CHIP_COVER * share * px * px / dy.size / (r_max - r_min + 1))
            cy = rng.integers(0, px, count)
            cx = rng.integers(0, px, count)
            tint = np.asarray(rgb) + rng.normal(0.0, 8.0, (count, 1))
            # Each chip is two overlapping disks, so chips are not round.
            shift = rng.integers(-radius, radius + 1, (2, count))
            for oy, ox in ((0, 0), shift):
                rows = ((cy + oy)[:, None] + dy) % px
                cols = ((cx + ox)[:, None] + dx) % px
                image[rows, cols] = tint[:, None, :]
    return np.clip(image, 0, 255).astype(np.uint8)


def write_floor_obj(path: Path, edge: float, tile: float = FLOOR_TILE):
    """Write a square floor of edge ``edge`` at z = 0, its texture repeated every ``tile`` m."""
    h = edge / 2.0
    t = edge / tile
    path.write_text(
        '# Floor, facing +z, texture repeated every tile\n'
        f'v {-h} {-h} 0\nv {h} {-h} 0\nv {h} {h} 0\nv {-h} {h} 0\n'
        f'vt 0 0\nvt {t:g} 0\nvt {t:g} {t:g}\nvt 0 {t:g}\n'
        'vn 0 0 1\n'
        'f 1/1/1 2/2/1 3/3/1 4/4/1\n')


def build_floor_assets(out_dir: Path, edge: float = FLOOR_EDGE) -> tuple[Path, Path]:
    """Write the floor mesh and texture into ``out_dir``, return their absolute paths."""
    out_dir = Path(out_dir).resolve()
    (out_dir / 'materials' / 'textures').mkdir(parents=True, exist_ok=True)
    (out_dir / 'meshes').mkdir(parents=True, exist_ok=True)
    texture = out_dir / 'materials' / 'textures' / 'terrazzo.png'
    write_png(texture, terrazzo_image(), level=6)
    mesh = out_dir / 'meshes' / 'floor.obj'
    write_floor_obj(mesh, edge)
    return mesh, texture
