"""
Planar pose helpers and trajectory evaluation (no ROS imports).

A pose is (x, y, yaw). Functions accept scalars or numpy arrays of equal shape.
T_a_b denotes the pose of frame b expressed in frame a (the TF transform a -> b).
"""

from dataclasses import dataclass
import math

import numpy as np


def wrap_angle(a):
    """Wrap angles to [-pi, pi)."""
    return (np.asarray(a, dtype=float) + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_angle(q1, q2):
    """Rotation angle between two (x, y, z, w) quaternions, in radians."""
    a = np.asarray(q1, dtype=float)
    b = np.asarray(q2, dtype=float)
    dot = abs(float(np.dot(a / np.linalg.norm(a), b / np.linalg.norm(b))))
    return 2.0 * math.acos(min(1.0, dot))


def compose(a, b):
    """Return a * b, the pose b expressed in the frame where a is given."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = np.cos(ath), np.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap_angle(ath + bth))


def inverse(p):
    x, y, th = p
    c, s = np.cos(th), np.sin(th)
    return (-c * x - s * y, s * x - c * y, wrap_angle(-th))


def transform_points(pose, points):
    """Map (N, 2) points from the child frame of pose into its parent frame."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    return np.column_stack((x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]))


def interpolate_poses(t_query, t, x, y, yaw, max_gap=0.1):
    """
    Linearly interpolate poses sampled at increasing times t.

    Returns (x, y, yaw, valid). A query is valid when it lies inside [t[0], t[-1]]
    and its bracketing samples are at most max_gap seconds apart.
    """
    tq = np.asarray(t_query, dtype=float)
    t = np.asarray(t, dtype=float)
    yaw_unwrapped = np.unwrap(np.asarray(yaw, dtype=float))
    xi = np.interp(tq, t, x)
    yi = np.interp(tq, t, y)
    yawi = wrap_angle(np.interp(tq, t, yaw_unwrapped))
    hi = np.clip(np.searchsorted(t, tq), 1, len(t) - 1)
    valid = (tq >= t[0]) & (tq <= t[-1]) & (t[hi] - t[hi - 1] <= max_gap)
    return xi, yi, yawi, valid


def path_length(x, y):
    return float(np.sum(np.hypot(np.diff(x), np.diff(y))))


@dataclass
class TrajectoryErrors:
    """Estimated poses mapped into the world frame and their errors to ground truth."""

    t: np.ndarray
    gt: np.ndarray          # (N, 3) world x, y, yaw
    est: np.ndarray         # (N, 3) world x, y, yaw
    position_error: np.ndarray
    heading_error: np.ndarray
    world_T_frame: tuple


def evaluate_trajectory(gt, est, world_T_frame=None, max_gap=0.1):
    """
    Compare estimated poses with ground truth.

    gt: (N, 4) rows of t, x, y, yaw in the world frame.
    est: (M, 4) rows of t, x, y, yaw in the estimate frame (odom or map).
    world_T_frame: pose of the estimate frame in the world. None aligns the
    first estimate with the ground truth at the same time.
    """
    gt = np.asarray(gt, dtype=float).reshape(-1, 4)
    est = np.asarray(est, dtype=float).reshape(-1, 4)
    if len(gt) < 2 or len(est) == 0:
        raise ValueError('need at least two ground-truth poses and one estimate')
    gx, gy, gyaw, valid = interpolate_poses(est[:, 0], gt[:, 0], gt[:, 1], gt[:, 2], gt[:, 3],
                                            max_gap)
    if not valid.any():
        raise ValueError('no estimate falls inside the ground-truth time range')
    est = est[valid]
    g = np.column_stack((gx[valid], gy[valid], gyaw[valid]))
    if world_T_frame is None:
        world_T_frame = tuple(float(v) for v in compose(tuple(g[0]), inverse(tuple(est[0, 1:]))))
    ex, ey, eyaw = compose(world_T_frame, (est[:, 1], est[:, 2], est[:, 3]))
    e = np.column_stack((ex, ey, eyaw))
    return TrajectoryErrors(
        t=est[:, 0],
        gt=g,
        est=e,
        position_error=np.hypot(e[:, 0] - g[:, 0], e[:, 1] - g[:, 1]),
        heading_error=wrap_angle(e[:, 2] - g[:, 2]),
        world_T_frame=world_T_frame,
    )
