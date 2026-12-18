"""
AprilTag Custom48h12 textures and meshes for camera worlds.

The tag images come from libapriltag itself (the library apriltag_ros links
against), so the bit layout is exactly what apriltag_node decodes. The course
tags are nested: tag k (1..9, 0.054 m) carries tag 10 k (0.0108 m) in its
unused 2 x 2 cell centre, which is 1/5 of the outer tag.

Each tag is drawn on a quad mesh with explicit texture coordinates, so the
printed side faces +x of the tag model and the image is never mirrored.
"""

import ctypes
import ctypes.util
import glob
import os
from pathlib import Path

import numpy as np

TAG_CELLS = 10           # Custom48h12 image width in cells
BORDER_CELLS = 6         # detection border, the edge apriltag_ros `size` refers to
INNER_CELLS = 2          # unused centre that holds the nested tag
MARGIN_CELLS = 1         # white paper margin around the printed tag
PIXELS_PER_CELL = 50


class TagAssetError(RuntimeError):
    pass


class _ImageU8(ctypes.Structure):
    _fields_ = [('width', ctypes.c_int32), ('height', ctypes.c_int32),
                ('stride', ctypes.c_int32), ('buf', ctypes.POINTER(ctypes.c_uint8))]


def _load_libapriltag():
    candidates = []
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if prefix:
            for pattern in ('lib/libapriltag.so*', 'lib/*/libapriltag.so*'):
                candidates += sorted(glob.glob(os.path.join(prefix, pattern)))
    found = ctypes.util.find_library('apriltag')
    if found:
        candidates.append(found)
    for path in candidates:
        try:
            return ctypes.CDLL(path)
        except OSError:
            continue
    raise TagAssetError(
        'libapriltag not found: camera worlds need the apriltag library '
        '(apt install ros-jazzy-apriltag, part of the mbot_sim image)')


class Custom48h12:
    """Renders Custom48h12 tags as 0/255 numpy arrays, one pixel per cell."""

    def __init__(self):
        self._lib = _load_libapriltag()
        self._lib.tagCustom48h12_create.restype = ctypes.c_void_p
        self._lib.tagCustom48h12_destroy.argtypes = [ctypes.c_void_p]
        self._lib.apriltag_to_image.restype = ctypes.POINTER(_ImageU8)
        self._lib.apriltag_to_image.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        self._lib.image_u8_destroy.argtypes = [ctypes.POINTER(_ImageU8)]
        self._family = self._lib.tagCustom48h12_create()

    def close(self):
        if self._family:
            self._lib.tagCustom48h12_destroy(self._family)
            self._family = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def cells(self, tag_id: int) -> np.ndarray:
        image = self._lib.apriltag_to_image(self._family, tag_id)
        try:
            im = image.contents
            if im.width != TAG_CELLS or im.height != TAG_CELLS:
                raise TagAssetError(f'unexpected Custom48h12 image size {im.width}x{im.height}')
            rows = [np.ctypeslib.as_array(im.buf, shape=(im.height * im.stride,))
                    [r * im.stride:r * im.stride + im.width].copy() for r in range(im.height)]
            return np.array(rows, dtype=np.uint8)
        finally:
            self._lib.image_u8_destroy(image)


def inner_id(tag_id: int):
    """Return the nested tag inside a course tag, as in mbot_vision tags_custom48h12.yaml."""
    return 10 * tag_id if 1 <= tag_id <= 9 else None


def tag_image(family: Custom48h12, tag_id: int) -> np.ndarray:
    """Grey image of one printed tag: margin, outer tag and the nested inner tag."""
    ppc = PIXELS_PER_CELL
    size = (TAG_CELLS + 2 * MARGIN_CELLS) * ppc
    image = np.full((size, size), 255, dtype=np.uint8)
    outer = np.kron(family.cells(tag_id), np.ones((ppc, ppc), dtype=np.uint8))
    start = MARGIN_CELLS * ppc
    image[start:start + TAG_CELLS * ppc, start:start + TAG_CELLS * ppc] = outer
    nested = inner_id(tag_id)
    if nested is not None:
        inner_ppc = INNER_CELLS * ppc // TAG_CELLS
        inner = np.kron(family.cells(nested), np.ones((inner_ppc, inner_ppc), dtype=np.uint8))
        hole = start + (TAG_CELLS - INNER_CELLS) // 2 * ppc
        image[hole:hole + inner.shape[0], hole:hole + inner.shape[1]] = inner
    return image


def plate_edge(size: float) -> float:
    """Edge length [m] of the printed plate for a tag of detection size ``size``."""
    return size / BORDER_CELLS * (TAG_CELLS + 2 * MARGIN_CELLS)


def write_png(path: Path, image: np.ndarray, level: int = 9):
    """Minimal 8-bit greyscale (h, w) or RGB (h, w, 3) PNG writer (no image library needed)."""
    import struct
    import zlib

    def chunk(kind: bytes, data: bytes) -> bytes:
        body = kind + data
        return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))

    height, width = image.shape[:2]
    color_type = 2 if image.ndim == 3 else 0
    raw = b''.join(b'\x00' + image[r].tobytes() for r in range(height))
    png = (b'\x89PNG\r\n\x1a\n'
           + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, color_type, 0, 0, 0))
           + chunk(b'IDAT', zlib.compress(raw, level))
           + chunk(b'IEND', b''))
    path.write_bytes(png)


def write_quad_obj(path: Path, edge: float):
    """Return a square in the model's y-z plane facing +x, image top at +z, right at +y."""
    h = edge / 2.0
    path.write_text(
        '# AprilTag plate, printed side faces +x\n'
        f'v 0 {-h} {-h}\nv 0 {h} {-h}\nv 0 {h} {h}\nv 0 {-h} {h}\n'
        'vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\n'
        'vn 1 0 0\n'
        'f 1/1/1 2/2/1 3/3/1 4/4/1\n')


def build_tag_assets(tags, out_dir: Path) -> dict:
    """
    Write the texture and mesh of every tag into ``out_dir``.

    Returns ``{tag_id: (mesh_path, texture_path)}`` with absolute paths.
    """
    out_dir = Path(out_dir)
    textures = out_dir / 'materials' / 'textures'
    meshes = out_dir / 'meshes'
    textures.mkdir(parents=True, exist_ok=True)
    meshes.mkdir(parents=True, exist_ok=True)
    assets = {}
    with Custom48h12() as family:
        for tag in tags:
            texture = textures / f'tag48_12_{tag.id:05d}.png'
            write_png(texture, tag_image(family, tag.id))
            mesh = meshes / f'tag_{tag.id}_{int(round(tag.size * 1e4))}.obj'
            write_quad_obj(mesh, plate_edge(tag.size))
            assets[tag.id] = (mesh.resolve(), texture.resolve())
    return assets
