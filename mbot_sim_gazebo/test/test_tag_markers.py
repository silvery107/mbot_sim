"""Tests for the AprilTag detection markers."""

from geometry_msgs.msg import Pose
from mbot_sim_gazebo.tag_markers import detection_markers, tag_frame, tag_size
import pytest
from visualization_msgs.msg import Marker


def test_tag_frame_defaults_to_family_and_id():
    assert tag_frame('tagCustom48h12', 1, [1, 2], []) == 'tagCustom48h12:1'
    assert tag_frame('tagCustom48h12', 3, [1, 2], ['a', 'b']) == 'tagCustom48h12:3'
    assert tag_frame('tagCustom48h12', 2, [1, 2], ['a', 'b']) == 'b'


def test_tag_size_from_sizes_or_default():
    assert tag_size(10, [1, 10], [0.054, 0.0108], 0.054) == 0.0108
    assert tag_size(7, [1, 10], [0.054, 0.0108], 0.054) == 0.054
    assert tag_size(7, [], [], 0.03) == 0.03


def test_detection_markers():
    outline, axes, label = detection_markers('tagCustom48h12:1', 1, 0.054, 2.5)

    for m in (outline, axes, label):
        assert m.header.frame_id == 'tagCustom48h12:1'
        assert m.header.stamp.sec == 0 and not m.frame_locked
        assert m.id == 1
        assert (m.lifetime.sec, m.lifetime.nanosec) == (2, 500000000)

    assert outline.type == Marker.LINE_STRIP
    corners = {(round(p.x, 4), round(p.y, 4)) for p in outline.points}
    assert corners == {(-0.027, -0.027), (0.027, -0.027), (0.027, 0.027), (-0.027, 0.027)}
    assert outline.points[0] == outline.points[-1]

    assert axes.type == Marker.LINE_LIST and len(axes.points) == len(axes.colors) == 6
    assert axes.points[1].x == pytest.approx(0.027) and axes.colors[1].r == 1.0
    assert axes.points[5].z == pytest.approx(0.027) and axes.colors[5].b == 1.0

    assert label.type == Marker.TEXT_VIEW_FACING
    assert label.text == 'ID:1' and ' ' not in label.text
    assert label.pose.position.y - label.scale.z / 2 >= 0.054


def test_markers_placed_at_the_tag_pose():
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = 1.8, 0.3, 0.1
    # Tag on an east wall facing west: tag x -> world -y, y -> world z, z -> world -x.
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = \
        0.5, -0.5, -0.5, 0.5
    outline, axes, label = detection_markers('odom', 1, 0.054, 2.0, pose)
    assert outline.header.frame_id == 'odom'
    assert outline.pose.position.x == pytest.approx(1.8)
    assert axes.pose.orientation.w == pytest.approx(0.5)
    # The label sits above the tag in the world.
    assert label.pose.position.x == pytest.approx(1.8)
    assert label.pose.position.y == pytest.approx(0.3)
    assert label.pose.position.z == pytest.approx(0.1 + 0.054 + 0.3 * 0.054)
