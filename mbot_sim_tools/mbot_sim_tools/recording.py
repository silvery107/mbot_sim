"""Interface samples collected from a bag or from live topics (no ROS imports)."""

from collections import Counter, defaultdict
from dataclasses import dataclass, field

import numpy as np

STATIC_TF_TOPIC = '/tf_static'

ODOMETRY = 'nav_msgs/msg/Odometry'
IMU = 'sensor_msgs/msg/Imu'
LASER_SCAN = 'sensor_msgs/msg/LaserScan'
TF_MESSAGE = 'tf2_msgs/msg/TFMessage'


@dataclass(frozen=True)
class PublisherInfo:
    """One publisher of a topic. In a bag, one entry per offered QoS profile."""

    node: str
    msg_type: str
    reliability: str
    durability: str


@dataclass(frozen=True)
class ScanSample:
    """The LaserScan fields the contract checks, for one message."""

    num_ranges: int
    num_intensities: int
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    scan_time: float
    time_increment: float
    num_no_return: int
    num_invalid: int
    receive_lag: float


@dataclass
class EdgeSamples:
    """Receive times and header stamps of one dynamic TF edge."""

    recv: list = field(default_factory=list)
    stamps: list = field(default_factory=list)


@dataclass(frozen=True)
class StaticEdge:
    """Translation (x, y, z) and rotation (x, y, z, w) of one /tf_static edge."""

    translation: tuple
    rotation: tuple


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def scan_sample(msg, recv_time):
    """Reduce a LaserScan to the fields checked by the contract."""
    ranges = np.asarray(msg.ranges, dtype=float)
    finite = np.isfinite(ranges)
    out_of_bounds = finite & ((ranges < msg.range_min) | (ranges > msg.range_max))
    not_plus_inf = ~finite & ~np.isposinf(ranges)
    return ScanSample(
        num_ranges=int(ranges.size),
        num_intensities=len(msg.intensities),
        angle_min=msg.angle_min,
        angle_max=msg.angle_max,
        angle_increment=msg.angle_increment,
        range_min=msg.range_min,
        range_max=msg.range_max,
        scan_time=msg.scan_time,
        time_increment=msg.time_increment,
        num_no_return=int(np.count_nonzero(np.isposinf(ranges))),
        num_invalid=int(np.count_nonzero(out_of_bounds | not_plus_inf)),
        receive_lag=recv_time - stamp_to_sec(msg.header.stamp),
    )


def _any_nonzero(*arrays):
    return any(np.any(np.asarray(a, dtype=float) != 0.0) for a in arrays)


class Recording:
    """
    Everything observed on the contract topics during a bag read or a live window.

    Receive times are wall-clock seconds: the bag record time, or the time the
    callback ran in live mode.
    """

    def __init__(self):
        self.publishers = {}                  # topic -> [PublisherInfo]
        self.recv = defaultdict(list)         # topic -> receive times
        self.stamps = defaultdict(list)       # topic -> header stamps (odometry, imu, scan)
        self.frames = defaultdict(Counter)    # topic -> Counter[(frame_id, child_frame_id)]
        self.nonzero_covariance = Counter()   # topic -> messages with a non-zero covariance
        self.scans = []                       # [ScanSample] from /scan
        self.accel_z = []                     # /imu linear_acceleration.z
        self.edges = defaultdict(EdgeSamples)  # (parent, child) -> samples, from /tf
        self.static_edges = {}                # (parent, child) -> StaticEdge, from /tf_static
        self.graph_topics = set()             # topic names in the ROS graph (live only)

    def add(self, topic, msg_type, msg, recv_time):
        """Record one message of ROS type msg_type ('pkg/msg/Name') received at recv_time."""
        self.recv[topic].append(recv_time)
        if msg_type in (ODOMETRY, IMU, LASER_SCAN):
            self.stamps[topic].append(stamp_to_sec(msg.header.stamp))
        if msg_type == ODOMETRY:
            self.frames[topic][(msg.header.frame_id, msg.child_frame_id)] += 1
            if _any_nonzero(msg.pose.covariance, msg.twist.covariance):
                self.nonzero_covariance[topic] += 1
        elif msg_type == IMU:
            self.frames[topic][(msg.header.frame_id, None)] += 1
            self.accel_z.append(msg.linear_acceleration.z)
            if _any_nonzero(msg.orientation_covariance, msg.angular_velocity_covariance,
                            msg.linear_acceleration_covariance):
                self.nonzero_covariance[topic] += 1
        elif msg_type == LASER_SCAN:
            self.frames[topic][(msg.header.frame_id, None)] += 1
            self.scans.append(scan_sample(msg, recv_time))
        elif msg_type == TF_MESSAGE:
            for tf in msg.transforms:
                key = (tf.header.frame_id, tf.child_frame_id)
                if topic == STATIC_TF_TOPIC:
                    t, q = tf.transform.translation, tf.transform.rotation
                    self.static_edges[key] = StaticEdge((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
                else:
                    self.edges[key].recv.append(recv_time)
                    self.edges[key].stamps.append(stamp_to_sec(tf.header.stamp))
