"""
A lighter copy of the MBot chassis mesh for the Gazebo window.

mbot_description's chassis (mbot-classic-simplied.dae) has about 530k
triangles. Software rendering draws all of them in every frame, which costs
the Gazebo window about half a core. This module flattens the Collada scene
into one set of triangles per material, merges the vertices that fall into
the same small cube (vertex clustering, 2 mm by default) and writes the result
back as Collada with the same materials. The chassis keeps its look at the
size it has on screen, with about 28k triangles. A material's color can be
replaced on the way (``colors``), for parts the CAD file colors wrongly.
"""

from dataclasses import dataclass
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

COLLADA_NS = 'http://www.collada.org/2005/11/COLLADASchema'
DEFAULT_CELL = 0.002            # m, edge of the clustering cube
DEFAULT_RGBA = (0.7, 0.7, 0.7, 1.0)


@dataclass
class Part:
    """All triangles of one material, in the mesh frame: shape (n, 3, 3)."""

    rgba: tuple
    triangles: np.ndarray


class _Doc:
    """Namespace-aware lookups in a Collada document."""

    def __init__(self, root):
        self.root = root
        self.ns = root.tag[1:].split('}')[0] if root.tag.startswith('{') else ''

    def _path(self, path):
        if not self.ns:
            return path
        return '/'.join(p if p in ('.', '..', '') or p.startswith('*') else
                        f'{{{self.ns}}}{p}' for p in path.split('/'))

    def find(self, elem, path):
        return elem.find(self._path(path))

    def findall(self, elem, path):
        return elem.findall(self._path(path))

    def tag(self, elem):
        return elem.tag.split('}')[-1]


def _floats(text):
    return np.array(text.split(), dtype=float)


def _transform(doc, node):
    """4x4 transform of a node from its matrix, translate, rotate and scale children."""
    m = np.eye(4)
    for child in node:
        tag = doc.tag(child)
        if tag == 'matrix':
            t = _floats(child.text).reshape(4, 4)
        elif tag == 'translate':
            t = np.eye(4)
            t[:3, 3] = _floats(child.text)
        elif tag == 'scale':
            t = np.diag([*_floats(child.text), 1.0])
        elif tag == 'rotate':
            x, y, z, deg = _floats(child.text)
            axis = np.array([x, y, z]) / np.linalg.norm([x, y, z])
            a = np.radians(deg)
            k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]],
                          [-axis[1], axis[0], 0]])
            t = np.eye(4)
            t[:3, :3] = np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k
        else:
            continue
        m = m @ t
    return m


def _material_colors(doc):
    """Return {material id: rgba} from the effects' diffuse colors."""
    effects = {e.get('id'): e for e in doc.findall(doc.root, './/library_effects/effect')}
    colors = {}
    for material in doc.findall(doc.root, './/library_materials/material'):
        rgba = DEFAULT_RGBA
        inst = doc.find(material, 'instance_effect')
        effect = effects.get(inst.get('url', '')[1:]) if inst is not None else None
        color = doc.find(effect, './/diffuse/color') if effect is not None else None
        if color is not None:
            rgba = tuple(float(v) for v in color.text.split())
        colors[material.get('id')] = rgba
    return colors


def _triangle_indices(doc, prim):
    """Vertex indices (n, 3) of a <triangles> or an all-triangle <polylist>."""
    inputs = doc.findall(prim, 'input')
    stride = max(int(i.get('offset', 0)) for i in inputs) + 1
    vertex = next(i for i in inputs if i.get('semantic') == 'VERTEX')
    if doc.tag(prim) == 'polylist':
        vcount = doc.find(prim, 'vcount')
        if vcount is not None and set(vcount.text.split()) != {'3'}:
            raise ValueError('only triangle polylists are supported')
    idx = np.array(doc.find(prim, 'p').text.split(), dtype=int).reshape(-1, stride)
    return idx[:, int(vertex.get('offset', 0))].reshape(-1, 3)


def load_collada(path):
    """Return {material id: Part} with every instanced triangle of a Collada file."""
    doc = _Doc(ET.parse(path).getroot())
    up = doc.find(doc.root, 'asset/up_axis')
    if up is not None and up.text.strip() != 'Z_UP':
        raise ValueError(f'{path}: only Z_UP meshes are supported, not {up.text.strip()}')
    unit = doc.find(doc.root, 'asset/unit')
    scale = float(unit.get('meter', 1.0)) if unit is not None else 1.0
    colors = _material_colors(doc)
    geometries = {g.get('id'): g for g in doc.findall(doc.root, './/library_geometries/geometry')}
    library_nodes = {n.get('id'): n for n in doc.findall(doc.root, './/library_nodes/node')}
    chunks = {}

    def add_geometry(inst, m):
        mesh = doc.find(geometries[inst.get('url')[1:]], 'mesh')
        sources = {s.get('id'): s for s in doc.findall(mesh, 'source')}
        vertices = doc.find(mesh, 'vertices')
        position = next(i for i in doc.findall(vertices, 'input')
                        if i.get('semantic') == 'POSITION')
        pos = _floats(doc.find(sources[position.get('source')[1:]], 'float_array').text)
        pos = np.c_[pos.reshape(-1, 3) * scale, np.ones(len(pos) // 3)] @ m.T
        binds = {b.get('symbol'): b.get('target')[1:]
                 for b in doc.findall(inst, './/instance_material')}
        for prim in mesh:
            if doc.tag(prim) not in ('triangles', 'polylist'):
                continue
            idx = _triangle_indices(doc, prim)
            symbol = prim.get('material', '')
            chunks.setdefault(binds.get(symbol, symbol), []).append(pos[idx, :3])

    def walk(node, parent):
        m = parent @ _transform(doc, node)
        for inst in doc.findall(node, 'instance_geometry'):
            add_geometry(inst, m)
        for inst in doc.findall(node, 'instance_node'):
            walk(library_nodes[inst.get('url')[1:]], m)
        for child in doc.findall(node, 'node'):
            walk(child, m)

    for node in doc.findall(doc.root, './/library_visual_scenes/visual_scene/node'):
        walk(node, np.eye(4))
    return {name: Part(colors.get(name, DEFAULT_RGBA), np.concatenate(tris))
            for name, tris in chunks.items()}


def cluster(triangles, cell=DEFAULT_CELL):
    """
    Merge the vertices of ``triangles`` (n, 3, 3) that share a cube of edge ``cell``.

    Each cube becomes one vertex at the mean of the vertices in it. Triangles
    that collapse to a line or a point are dropped, so are duplicates (the
    first keeps its winding). Returns ``(vertices (m, 3), faces (k, 3))``.
    """
    points = np.asarray(triangles, dtype=float).reshape(-1, 3)
    keys = np.floor(points / cell).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    count = np.bincount(inverse)
    vertices = np.stack([np.bincount(inverse, weights=points[:, k]) for k in range(3)], axis=1)
    vertices /= count[:, None]
    faces = inverse.reshape(-1, 3)
    faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2])
                  & (faces[:, 0] != faces[:, 2])]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    faces = faces[np.sort(first)]
    used, faces = np.unique(faces, return_inverse=True)
    return vertices[used], faces.reshape(-1, 3)


def _sub(parent, tag, text=None, **attrib):
    elem = ET.SubElement(parent, tag, attrib)
    if text is not None:
        elem.text = text
    return elem


def _array_text(values):
    return ' '.join(f'{v:.6g}' for v in np.asarray(values).reshape(-1))


def write_collada(path, parts):
    """Write ``{material: (rgba, vertices, faces)}`` as a Collada file with flat normals."""
    ET.register_namespace('', COLLADA_NS)
    root = ET.Element(f'{{{COLLADA_NS}}}COLLADA', version='1.4.1')

    def sub(parent, tag, text=None, **attrib):
        return _sub(parent, f'{{{COLLADA_NS}}}{tag}', text, **attrib)

    asset = sub(root, 'asset')
    sub(asset, 'unit', meter='1', name='meter')
    sub(asset, 'up_axis', 'Z_UP')
    effects, materials = sub(root, 'library_effects'), sub(root, 'library_materials')
    geometries = sub(root, 'library_geometries')
    scenes = sub(root, 'library_visual_scenes')
    scene = sub(scenes, 'visual_scene', id='scene')
    node = sub(scene, 'node', id='mesh', name='mesh')
    for name, (rgba, vertices, faces) in parts.items():
        effect = sub(effects, 'effect', id=f'{name}-fx')
        lambert = sub(sub(sub(effect, 'profile_COMMON'), 'technique', sid='common'), 'lambert')
        sub(sub(lambert, 'diffuse'), 'color', _array_text(rgba))
        sub(sub(materials, 'material', id=name), 'instance_effect', url=f'#{name}-fx')

        tri = np.asarray(vertices)[np.asarray(faces)]
        normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
        mesh = sub(sub(geometries, 'geometry', id=f'{name}-geom'), 'mesh')
        for suffix, values in (('pos', vertices), ('nrm', normals)):
            source = sub(mesh, 'source', id=f'{name}-{suffix}')
            sub(source, 'float_array', _array_text(values), id=f'{name}-{suffix}-a',
                count=str(np.asarray(values).size))
            accessor = sub(sub(source, 'technique_common'), 'accessor',
                           source=f'#{name}-{suffix}-a', count=str(len(values)), stride='3')
            for axis in 'XYZ':
                sub(accessor, 'param', name=axis, type='float')
        sub(sub(mesh, 'vertices', id=f'{name}-v'), 'input', semantic='POSITION',
            source=f'#{name}-pos')
        triangles = sub(mesh, 'triangles', material=name, count=str(len(faces)))
        sub(triangles, 'input', semantic='VERTEX', source=f'#{name}-v', offset='0')
        sub(triangles, 'input', semantic='NORMAL', source=f'#{name}-nrm', offset='1')
        face_ids = np.repeat(np.arange(len(faces)), 3).reshape(-1, 3)
        sub(triangles, 'p', ' '.join(map(str, np.stack([faces, face_ids], axis=2).reshape(-1))))

        inst = sub(node, 'instance_geometry', url=f'#{name}-geom')
        common = sub(sub(inst, 'bind_material'), 'technique_common')
        sub(common, 'instance_material', symbol=name, target=f'#{name}')
    sub(sub(root, 'scene'), 'instance_visual_scene', url='#scene')
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(path, xml_declaration=True, encoding='utf-8')


def simplify_collada(src, dst, cell=DEFAULT_CELL, colors=None):
    """
    Write the clustered copy of ``src`` to ``dst``, return (triangles before, after).

    ``colors`` maps a material id to the RGBA to use instead of its own. Ids
    the file does not have are ignored.
    """
    colors = colors or {}
    parts = load_collada(src)
    clustered = {name: (tuple(colors.get(name, p.rgba)), *cluster(p.triangles, cell))
                 for name, p in parts.items()}
    write_collada(dst, clustered)
    return (sum(len(p.triangles) for p in parts.values()),
            sum(len(faces) for _rgba, _v, faces in clustered.values()))


def ensure_simplified(src, dst, cell=DEFAULT_CELL, colors=None):
    """
    Return ``dst``, writing it first when it is missing or out of date.

    It is out of date when ``src`` is newer, or when ``cell`` or ``colors``
    differ from the ones it was written with (kept next to it in a .key file).
    """
    src, dst = Path(src), Path(dst)
    key_path = dst.with_name(dst.name + '.key')
    key = json.dumps({'cell': cell, 'colors': {name: list(rgba) for name, rgba
                                               in sorted((colors or {}).items())}})
    stale = (not dst.is_file() or dst.stat().st_mtime < src.stat().st_mtime
             or not key_path.is_file() or key_path.read_text() != key)
    if stale:
        simplify_collada(src, dst, cell, colors)
        key_path.write_text(key)
    return dst
