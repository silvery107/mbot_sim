"""The /initialpose message that mbot_sim_initial_pose sends to AMCL."""

import math

from mbot_sim_tools.initial_pose import compose, COVARIANCE_XY, COVARIANCE_YAW, pose_message
import pytest


def test_pose_message_is_planar_pose_in_map_frame():
    msg = pose_message(1.5, -0.25, math.radians(120))
    assert msg.header.frame_id == 'map'
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    assert (p.x, p.y, p.z) == (1.5, -0.25, 0.0)
    assert (q.x, q.y) == (0.0, 0.0)
    assert 2 * math.atan2(q.z, q.w) == pytest.approx(math.radians(120))


def test_pose_message_covariance():
    cov = pose_message(0, 0, 0).pose.covariance
    assert cov[0] == cov[7] == COVARIANCE_XY
    assert cov[35] == COVARIANCE_YAW
    assert sum(abs(v) for v in cov) == pytest.approx(2 * COVARIANCE_XY + COVARIANCE_YAW)


def test_compose_moves_odom_pose_into_map():
    map_odom = (1.0, 2.0, math.pi / 2)
    x, y, yaw = compose(map_odom, (0.5, 0.0, 0.25))
    assert (x, y) == pytest.approx((1.0, 2.5))
    assert yaw == pytest.approx(math.pi / 2 + 0.25)
    assert compose((0, 0, 0), (0.3, -0.2, 1.0)) == pytest.approx((0.3, -0.2, 1.0))
    # Headings wrap to (-pi, pi].
    assert compose((0, 0, 3.0), (0, 0, 1.0))[2] == pytest.approx(4.0 - 2 * math.pi)
