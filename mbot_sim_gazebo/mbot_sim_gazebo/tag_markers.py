"""
Draw AprilTag detections in RViz: an outline on the tag border, the tag axes and its id.

apriltag_node publishes each detection on /detections and as TF camera -> tag
frame. This node looks up each detected tag in a fixed frame (odom) at the
time of its TF and draws it there, so RViz shows it where the tag is, both in
the 3D view and on the image of a Camera display. The markers stay on the tag
when the robot turns away and vanish `lifetime` seconds after the last
detection. Drawn in the tag frame itself they would follow the camera, since
that frame's latest TF is relative to the camera. RViz draws lines and text
unlit, so they stay bright on the camera image, where the TF display's axes
come out nearly black.

The tag sizes and frame names come from the same parameter file as
apriltag_node (mbot_vision tags_custom48h12.yaml).
"""

import sys

from apriltag_msgs.msg import AprilTagDetectionArray
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, Pose
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

OUTLINE_COLOR = (0.2, 1.0, 0.2)
AXIS_COLORS = ((1.0, 0.1, 0.1), (0.1, 1.0, 0.1), (0.2, 0.4, 1.0))


def _color(rgb):
    return ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)


def _point(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


def _rotate(q, v):
    """Rotate vector ``v`` by the unit quaternion ``q`` (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # v + 2 w (u x v) + 2 u x (u x v), with u the vector part of q
    cx, cy, cz = y * vz - z * vy, z * vx - x * vz, x * vy - y * vx
    ccx, ccy, ccz = y * cz - z * cy, z * cx - x * cz, x * cy - y * cx
    return (vx + 2 * (w * cx + ccx), vy + 2 * (w * cy + ccy), vz + 2 * (w * cz + ccz))


def tag_frame(family, tag_id, ids, frames):
    """Return the TF frame apriltag_node uses for a tag: tag.frames if given, else family:id."""
    if frames and tag_id in ids:
        return frames[ids.index(tag_id)]
    return f'{family}:{tag_id}'


def tag_size(tag_id, ids, sizes, default):
    """Return the edge length of a tag, from tag.sizes or the default size."""
    if sizes and tag_id in ids:
        return sizes[ids.index(tag_id)]
    return default


def detection_markers(frame, tag_id, size, lifetime_s, pose=None):
    """
    Return the outline, axes and label markers of one detected tag.

    ``pose`` is the tag's pose in ``frame`` (identity when None). The outline
    is the detected square (edge `size`) in the tag plane. The axes are x red,
    y green, z blue, half an edge long. The label sits on the tag's +y side
    (up on the camera image), clear of the printed tag, which is about twice
    the detected square. It has no spaces: RViz draws a space in a text
    marker far wider than a letter (about 0.4 m at this size).
    """
    half = size / 2.0
    lifetime = Duration(sec=int(lifetime_s), nanosec=int((lifetime_s % 1.0) * 1e9))
    if pose is None:
        pose = Pose()
        pose.orientation.w = 1.0

    def marker(ns, kind):
        m = Marker()
        # Zero stamp: RViz uses the latest TF from `frame` to its fixed frame,
        # which always exists, so the marker never blinks.
        m.header.frame_id = frame
        m.ns = ns
        m.id = tag_id
        m.type = kind
        m.action = Marker.ADD
        m.pose = Pose(position=pose.position, orientation=pose.orientation)
        m.lifetime = lifetime
        return m

    outline = marker('tag_outline', Marker.LINE_STRIP)
    outline.scale.x = 0.08 * size
    outline.color = _color(OUTLINE_COLOR)
    corners = [(-half, -half), (half, -half), (half, half), (-half, half), (-half, -half)]
    outline.points = [_point(x, y) for x, y in corners]

    axes = marker('tag_axes', Marker.LINE_LIST)
    axes.scale.x = 0.06 * size
    axes.color = _color((1.0, 1.0, 1.0))
    for axis, rgb in enumerate(AXIS_COLORS):
        end = [0.0, 0.0, 0.0]
        end[axis] = half
        axes.points += [_point(0.0, 0.0), _point(*end)]
        axes.colors += [_color(rgb), _color(rgb)]

    label = marker('tag_label', Marker.TEXT_VIEW_FACING)
    label.scale.z = 0.6 * size
    label.color = _color(OUTLINE_COLOR)
    label.text = f'ID:{tag_id}'
    # Text is not rotated by its pose, so place it by hand on the tag's +y side.
    q = pose.orientation
    dx, dy, dz = _rotate((q.x, q.y, q.z, q.w), (0.0, size + 0.5 * label.scale.z, 0.0))
    p = pose.position
    label.pose.position = _point(p.x + dx, p.y + dy, p.z + dz)

    return [outline, axes, label]


class TagMarkers(Node):
    """Publish RViz markers for every detection on /detections."""

    def __init__(self):
        super().__init__('tag_markers')
        self.family = self.declare_parameter('family', 'Custom48h12').value
        self.default_size = self.declare_parameter('size', 0.054).value
        self.ids = self._array('tag.ids', Parameter.Type.INTEGER_ARRAY)
        self.sizes = self._array('tag.sizes', Parameter.Type.DOUBLE_ARRAY)
        self.frames = self._array('tag.frames', Parameter.Type.STRING_ARRAY)
        self.lifetime = self.declare_parameter('lifetime', 2.0).value
        self.max_age = self.declare_parameter('max_age', 0.5).value
        self.fixed_frame = self.declare_parameter('fixed_frame', 'odom').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pub = self.create_publisher(MarkerArray, 'tag_markers', 10)
        self.create_subscription(AprilTagDetectionArray, 'detections', self.on_detections, 10)

    def _array(self, name, kind):
        """Return an array parameter of the tag config, or [] when the config has none."""
        return list(self.declare_parameter(name, kind).value or [])

    def on_detections(self, msg):
        markers = MarkerArray()
        for det in msg.detections:
            frame = tag_frame(det.family, det.id, self.ids, self.frames)
            size = tag_size(det.id, self.ids, self.sizes, self.default_size)
            # Time() asks for the latest time the whole chain has, which is
            # the stamp of the tag's newest TF: exact, never in the future.
            try:
                tf = self.tf_buffer.lookup_transform(self.fixed_frame, frame, Time())
            except TransformException as error:
                self.get_logger().warn(f'{frame}: {error}', throttle_duration_sec=5.0)
                continue
            age = (Time.from_msg(msg.header.stamp) - Time.from_msg(tf.header.stamp)).nanoseconds
            if abs(age) > self.max_age * 1e9:
                continue    # the TF of this detection has not arrived yet
            t = tf.transform.translation
            pose = Pose(position=_point(t.x, t.y, t.z), orientation=tf.transform.rotation)
            markers.markers += detection_markers(
                self.fixed_frame, det.id, size, self.lifetime, pose)
        if markers.markers:
            self.pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = TagMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
