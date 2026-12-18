"""Simplified copy of the chassis mesh: Collada reading, vertex clustering, writing."""

from pathlib import Path

from mbot_sim_gazebo.mesh_simplify import (
    cluster, ensure_simplified, load_collada, simplify_collada, write_collada)
import numpy as np
import pytest


def _normal(tri):
    n = np.cross(tri[1] - tri[0], tri[2] - tri[0])
    return n / np.linalg.norm(n)


def _area(vertices, faces):
    t = vertices[faces]
    return 0.5 * np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1).sum()


def test_cluster_drops_triangles_smaller_than_a_cell():
    big = [[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]]
    tiny = [[0.05, 0.05, 0.0], [0.0501, 0.05, 0.0], [0.05, 0.0501, 0.0]]
    vertices, faces = cluster(np.array([big, tiny]), cell=0.01)
    assert faces.shape == (1, 3)
    assert _normal(vertices[faces[0]]) == pytest.approx([0.0, 0.0, 1.0])


def test_cluster_keeps_one_of_duplicate_triangles_with_its_winding():
    tri = np.array([[0.0, 0.0, 0.0], [0.0, 0.1, 0.0], [0.1, 0.0, 0.0]])   # faces -z
    vertices, faces = cluster(np.array([tri, tri[[1, 2, 0]]]), cell=0.001)
    assert faces.shape == (1, 3)
    assert _normal(vertices[faces[0]]) == pytest.approx([0.0, 0.0, -1.0])


def test_cluster_reduces_a_fine_grid_and_keeps_its_shape():
    n, size = 50, 0.1
    xs = np.linspace(0.0, size, n + 1)
    tris = []
    for i in range(n):
        for j in range(n):
            a, b = [xs[i], xs[j], 0.0], [xs[i + 1], xs[j], 0.0]
            c, d = [xs[i + 1], xs[j + 1], 0.0], [xs[i], xs[j + 1], 0.0]
            tris += [[a, b, c], [a, c, d]]
    vertices, faces = cluster(np.array(tris), cell=0.01)
    assert len(faces) <= 2 * 11 * 11
    assert faces.min() >= 0 and faces.max() < len(vertices)
    assert vertices.min(axis=0) == pytest.approx([0.0, 0.0, 0.0], abs=0.01)
    assert vertices.max(axis=0) == pytest.approx([size, size, 0.0], abs=0.01)
    assert _area(vertices, faces) == pytest.approx(size * size, rel=0.15)
    normals = np.cross(vertices[faces[:, 1]] - vertices[faces[:, 0]],
                       vertices[faces[:, 2]] - vertices[faces[:, 0]])
    assert (normals[:, 2] > 0).all()


DAE = """<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_effects>
    <effect id="red-fx"><profile_COMMON><technique sid="c"><lambert>
      <diffuse><color>1 0 0 1</color></diffuse></lambert></technique></profile_COMMON></effect>
    <effect id="blue-fx"><profile_COMMON><technique sid="c"><lambert>
      <diffuse><color>0 0 1 1</color></diffuse></lambert></technique></profile_COMMON></effect>
  </library_effects>
  <library_materials>
    <material id="red"><instance_effect url="#red-fx"/></material>
    <material id="blue"><instance_effect url="#blue-fx"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="tri"><mesh>
      <source id="tri-pos"><float_array id="tri-pos-a" count="9">0 0 0 1 0 0 0 1 0</float_array>
        <technique_common><accessor source="#tri-pos-a" count="3" stride="3"/></technique_common>
      </source>
      <vertices id="tri-v"><input semantic="POSITION" source="#tri-pos"/></vertices>
      <triangles material="skin" count="1">
        <input semantic="VERTEX" source="#tri-v" offset="0"/><p>0 1 2</p></triangles>
    </mesh></geometry>
  </library_geometries>
  <library_nodes>
    <node id="moved"><matrix>1 0 0 1  0 1 0 0  0 0 1 0  0 0 0 1</matrix>
      <instance_geometry url="#tri"><bind_material><technique_common>
        <instance_material symbol="skin" target="#red"/></technique_common></bind_material>
      </instance_geometry>
    </node>
  </library_nodes>
  <library_visual_scenes>
    <visual_scene id="scene">
      <node id="root"><matrix>2 0 0 0  0 2 0 0  0 0 2 0  0 0 0 1</matrix>
        <instance_node url="#moved"/>
        <instance_geometry url="#tri"><bind_material><technique_common>
          <instance_material symbol="skin" target="#blue"/></technique_common></bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""


def test_load_collada_flattens_nodes_and_groups_by_material(tmp_path):
    path = tmp_path / 'two.dae'
    path.write_text(DAE)
    parts = load_collada(path)
    assert sorted(parts) == ['blue', 'red']
    assert parts['red'].rgba == pytest.approx((1.0, 0.0, 0.0, 1.0))
    # red: translated by 1 in x inside the library node, then scaled by 2.
    assert parts['red'].triangles.tolist() == [[[2, 0, 0], [4, 0, 0], [2, 2, 0]]]
    assert parts['blue'].triangles.tolist() == [[[0, 0, 0], [2, 0, 0], [0, 2, 0]]]


def test_write_collada_round_trip(tmp_path):
    src = tmp_path / 'two.dae'
    src.write_text(DAE)
    parts = load_collada(src)
    out = tmp_path / 'out.dae'
    write_collada(out, {name: (p.rgba, *cluster(p.triangles, cell=1e-6))
                        for name, p in parts.items()})
    again = load_collada(out)
    assert sorted(again) == sorted(parts)
    for name, part in parts.items():
        assert again[name].rgba == pytest.approx(part.rgba)
        assert again[name].triangles == pytest.approx(part.triangles)


def test_ensure_simplified_only_rebuilds_when_the_source_changes(tmp_path):
    import os
    src, dst = tmp_path / 'two.dae', tmp_path / 'out' / 'two.dae'
    src.write_text(DAE)
    assert ensure_simplified(src, dst) == dst and dst.is_file()
    dst.write_text(dst.read_text() + '<!-- kept -->')
    ensure_simplified(src, dst)
    assert dst.read_text().endswith('<!-- kept -->')
    later = dst.stat().st_mtime + 10
    os.utime(src, (later, later))
    ensure_simplified(src, dst)
    assert not dst.read_text().endswith('<!-- kept -->')


def test_simplify_collada_overrides_colors(tmp_path):
    src, dst = tmp_path / 'two.dae', tmp_path / 'out.dae'
    src.write_text(DAE)
    simplify_collada(src, dst, colors={'red': (0.1, 0.1, 0.1, 1.0), 'missing': (1, 1, 1, 1)})
    parts = load_collada(dst)
    assert sorted(parts) == ['blue', 'red']
    assert parts['red'].rgba == pytest.approx((0.1, 0.1, 0.1, 1.0))
    assert parts['blue'].rgba == pytest.approx((0.0, 0.0, 1.0, 1.0))


def test_ensure_simplified_rebuilds_when_the_colors_change(tmp_path):
    src, dst = tmp_path / 'two.dae', tmp_path / 'out' / 'two.dae'
    src.write_text(DAE)
    ensure_simplified(src, dst)
    assert load_collada(dst)['red'].rgba == pytest.approx((1.0, 0.0, 0.0, 1.0))
    dark = {'red': (0.1, 0.1, 0.1, 1.0)}
    ensure_simplified(src, dst, colors=dark)
    assert load_collada(dst)['red'].rgba == pytest.approx(dark['red'])
    dst.write_text(dst.read_text() + '<!-- kept -->')
    ensure_simplified(src, dst, colors=dark)
    assert dst.read_text().endswith('<!-- kept -->')


def _chassis_mesh():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('mbot_description'))
    except Exception:
        return None
    path = share / 'meshes' / 'mbot-classic-simplied.dae'
    return path if path.is_file() else None


@pytest.mark.skipif(_chassis_mesh() is None, reason='mbot_description is not installed')
def test_simplify_the_chassis_mesh(tmp_path):
    src, dst = _chassis_mesh(), tmp_path / 'chassis.dae'
    before, after = simplify_collada(src, dst)
    assert before > 400_000 and after < 40_000
    original, simple = load_collada(src), load_collada(dst)
    assert sorted(simple) == sorted(original)
    for name in original:
        assert simple[name].rgba == pytest.approx(original[name].rgba)
    lo = np.min([p.triangles.reshape(-1, 3).min(axis=0) for p in original.values()], axis=0)
    hi = np.max([p.triangles.reshape(-1, 3).max(axis=0) for p in original.values()], axis=0)
    lo2 = np.min([p.triangles.reshape(-1, 3).min(axis=0) for p in simple.values()], axis=0)
    hi2 = np.max([p.triangles.reshape(-1, 3).max(axis=0) for p in simple.values()], axis=0)
    assert lo2 == pytest.approx(lo, abs=0.002) and hi2 == pytest.approx(hi, abs=0.002)


@pytest.mark.skipif(_chassis_mesh() is None, reason='mbot_description is not installed')
def test_the_chassis_lidar_is_black(tmp_path):
    """The CAD file draws the RPLidar grey. On the robot it is black."""
    from mbot_sim_gazebo.urdf_injector import CHASSIS_COLORS, LIDAR_MATERIAL
    original = load_collada(_chassis_mesh())
    lidar = original[LIDAR_MATERIAL].triangles.reshape(-1, 3)
    top = max(p.triangles.reshape(-1, 3)[:, 2].max() for p in original.values())
    # The lidar material is the RPLidar A1: the top of the robot, about 10 x 7 cm.
    assert lidar[:, 2].max() == pytest.approx(top)
    size = lidar.max(axis=0) - lidar.min(axis=0)
    assert sorted(size[:2]) == pytest.approx([0.072, 0.098], abs=0.01)

    dst = tmp_path / 'chassis.dae'
    simplify_collada(_chassis_mesh(), dst, colors=CHASSIS_COLORS)
    assert max(load_collada(dst)[LIDAR_MATERIAL].rgba[:3]) <= 0.1
