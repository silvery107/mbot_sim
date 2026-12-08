import math

from mbot_sim_tools.geometry import (compose, evaluate_trajectory, interpolate_poses, inverse,
                                     path_length, quaternion_angle, transform_points,
                                     wrap_angle, yaw_from_quaternion)
import numpy as np
import pytest


def test_wrap_angle():
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)
    np.testing.assert_allclose(wrap_angle([0.1, 2 * math.pi + 0.1]), [0.1, 0.1])


def test_compose_inverse_identity():
    p = (1.0, -2.0, 0.7)
    np.testing.assert_allclose(compose(p, inverse(p)), (0.0, 0.0, 0.0), atol=1e-12)
    np.testing.assert_allclose(compose(inverse(p), p), (0.0, 0.0, 0.0), atol=1e-12)


def test_transform_points_matches_compose():
    pose = (0.5, 0.2, math.pi / 2)
    pts = np.array([[1.0, 0.0], [0.0, 2.0]])
    expected = [compose(pose, (x, y, 0.0))[:2] for x, y in pts]
    np.testing.assert_allclose(transform_points(pose, pts), expected, atol=1e-12)


def test_yaw_and_quaternion_angle():
    yaw = 2.5
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    assert yaw_from_quaternion(*q) == pytest.approx(yaw)
    assert quaternion_angle((0.0, 0.0, 0.0, 1.0), q) == pytest.approx(yaw)
    assert quaternion_angle(q, tuple(-v for v in q)) == pytest.approx(0.0, abs=1e-7)


def test_interpolate_poses_across_wrap_and_validity():
    t = np.array([0.0, 0.1, 0.2, 1.0])
    yaw = np.array([3.1, -3.1, -3.0, -3.0])
    x, y, yawi, valid = interpolate_poses([0.05, 0.15, 0.5, 2.0], t, t, 2 * t, yaw, max_gap=0.1)
    assert abs(yawi[0]) == pytest.approx(math.pi, abs=1e-9)  # midway across +-pi
    assert x[1] == pytest.approx(0.15) and y[1] == pytest.approx(0.3)
    assert valid.tolist() == [True, True, False, False]  # 0.5 sits in a 0.8 s gap


def _circle(n=401, radius=1.0, duration=20.0):
    t = np.linspace(0.0, duration, n)
    a = t / duration * 2 * math.pi
    yaw = wrap_angle(a + math.pi / 2)
    return np.column_stack((t, radius * np.cos(a), radius * np.sin(a), yaw))


def _in_frame(world_poses, world_T_frame):
    frame_T_world = inverse(world_T_frame)
    x, y, yaw = compose(frame_T_world, (world_poses[:, 1], world_poses[:, 2], world_poses[:, 3]))
    return np.column_stack((world_poses[:, 0], x, y, yaw))


def test_evaluate_trajectory_alignment():
    gt = _circle()
    world_T_odom = (1.0, 2.0, 0.5)
    est = _in_frame(gt[::4], world_T_odom)

    r = evaluate_trajectory(gt, est)  # align on the first sample
    np.testing.assert_allclose(r.world_T_frame, world_T_odom, atol=1e-9)
    assert r.position_error.max() < 1e-6
    assert np.abs(r.heading_error).max() < 1e-6

    r = evaluate_trajectory(gt, est, world_T_frame=world_T_odom)
    assert r.position_error.max() < 1e-6

    r = evaluate_trajectory(gt, est, world_T_frame=(0.0, 0.0, 0.0))
    assert r.position_error.min() > 0.5
    assert np.abs(r.heading_error) == pytest.approx(0.5)


def test_evaluate_trajectory_known_error():
    gt = _circle()
    est = gt[::4].copy()
    est[:, 1] += 0.03  # constant 3 cm offset in x after the first sample
    est[0, 1] -= 0.03
    r = evaluate_trajectory(gt, est, world_T_frame=(0.0, 0.0, 0.0))
    assert r.position_error[0] == pytest.approx(0.0, abs=1e-9)
    assert r.position_error[1:] == pytest.approx(0.03)
    assert path_length(r.gt[:, 0], r.gt[:, 1]) == pytest.approx(2 * math.pi, rel=0.01)


def test_evaluate_trajectory_drops_estimates_outside_ground_truth():
    gt = _circle()
    est = np.vstack([gt[::10], [[30.0, 0.0, 0.0, 0.0]]])
    r = evaluate_trajectory(gt, est, world_T_frame=(0.0, 0.0, 0.0))
    assert len(r.t) == len(gt[::10])
    with pytest.raises(ValueError):
        evaluate_trajectory(gt, [[50.0, 0.0, 0.0, 0.0]])
