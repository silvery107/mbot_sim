"""
Hand the robot's pose on the SLAM map over to AMCL.

    ros2 run mbot_sim_tools mbot_sim_initial_pose            # while slam_toolbox runs
    ros2 run mbot_sim_tools mbot_sim_initial_pose --truth    # maps in the world frame

AMCL in the mbot_navigation launches waits for a starting pose on /initialpose
in the map frame. RViz's 2D Pose Estimate sends one only when RViz uses the map
frame, and the sim's RViz layouts use odom (so they also work before any map
exists).

Start this tool while slam_toolbox still runs, then stop SLAM and start the
navigation launch with the saved map. The tool stores SLAM's map -> odom
transform, waits until AMCL subscribes to /initialpose, and sends the robot's
current odometry pose moved into the map frame by that transform. The saved
map has the same frame as SLAM, so this is where the robot is on it.

With --truth it sends the Gazebo ground-truth pose instead, for maps in the
world frame such as /tmp/mbot_sim/<world>/ground_truth.yaml.
"""

import argparse
import math
import sys
import time

COVARIANCE_XY = 0.01      # m^2, 10 cm standard deviation
COVARIANCE_YAW = 0.03     # rad^2, about 10 deg
GROUND_TRUTH_TOPIC = '/sim/ground_truth'


def compose(a, b):
    """Planar pose a * b, poses as (x, y, yaw)."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    yaw = math.atan2(math.sin(at + bt), math.cos(at + bt))
    return ax + c * bx - s * by, ay + s * bx + c * by, yaw


def pose_message(x, y, yaw, stamp=None):
    """Return a PoseWithCovarianceStamped in the map frame for a planar pose."""
    from geometry_msgs.msg import PoseWithCovarianceStamped

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    if stamp is not None:
        msg.header.stamp = stamp
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    cov = [0.0] * 36
    cov[0] = cov[7] = COVARIANCE_XY
    cov[35] = COVARIANCE_YAW
    msg.pose.covariance = cov
    return msg


def _spin_until(executor, done, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end and not done():
        executor.spin_once(timeout_sec=0.05)
    return done()


def run(truth, timeout, amcl_timeout):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from mbot_sim_tools.geometry import yaw_from_quaternion
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node('mbot_sim_initial_pose')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node)
    state = {}

    def lookup(parent, child):
        try:
            tf = tf_buffer.lookup_transform(parent, child, Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def on_truth(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        state['truth'] = (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def on_amcl_pose(msg):
        if 'sent' in state:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            state['amcl'] = (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    try:
        if truth:
            node.create_subscription(Odometry, GROUND_TRUTH_TOPIC, on_truth, QoSProfile(
                depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        else:
            def store_map_odom():
                state['map_odom'] = lookup('map', 'odom')
                return state['map_odom'] is not None
            if not _spin_until(executor, store_map_odom, timeout):
                print(f'no TF map -> odom after {timeout:g} s. Start this tool while '
                      'slam_toolbox still runs (or use --truth with the ground-truth map).',
                      file=sys.stderr)
                return 1
            x, y, yaw = state['map_odom']
            print(f'stored SLAM map -> odom: x {x:.3f} m, y {y:.3f} m, '
                  f'yaw {math.degrees(yaw):.1f} deg')

        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl_pose,
                                 QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        print('waiting for AMCL: stop SLAM and start the navigation launch')
        if not _spin_until(executor, lambda: pub.get_subscription_count() > 0, amcl_timeout):
            print(f'AMCL did not subscribe to /initialpose within {amcl_timeout:g} s',
                  file=sys.stderr)
            return 1
        # AMCL subscribes when it is configured. Give it the map before the pose.
        _spin_until(executor, lambda: False, 2.0)

        if truth:
            if not _spin_until(executor, lambda: 'truth' in state, timeout):
                print(f'no {GROUND_TRUTH_TOPIC}: is sim_bringup running?', file=sys.stderr)
                return 1
            pose, source = state['truth'], 'ground truth'
        else:
            odom_base = lookup('odom', 'base_footprint')
            if odom_base is None:
                print('no TF odom -> base_footprint: is sim_bringup running?', file=sys.stderr)
                return 1
            pose, source = compose(state['map_odom'], odom_base), 'odometry and SLAM'
        state['sent'] = True
        pub.publish(pose_message(*pose, node.get_clock().now().to_msg()))
        x, y, yaw = pose
        print(f'sent initial pose from {source}: x {x:.3f} m, y {y:.3f} m, '
              f'heading {math.degrees(yaw):.1f} deg (map frame)')

        if _spin_until(executor, lambda: 'amcl' in state, timeout):
            x, y, yaw = state['amcl']
            print(f'AMCL is localizing: x {x:.3f} m, y {y:.3f} m, '
                  f'heading {math.degrees(yaw):.1f} deg')
            return 0
        print(f'no /amcl_pose within {timeout:g} s: check the AMCL output', file=sys.stderr)
        return 1
    finally:
        listener.unregister()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Hand the robot pose on the SLAM map over to AMCL.')
    parser.add_argument('--truth', action='store_true',
                        help=f'use {GROUND_TRUTH_TOPIC} (world frame) instead of odometry')
    parser.add_argument('--timeout', type=float, default=10.0,
                        help='seconds to wait for TF and for AMCL to answer (default: 10)')
    parser.add_argument('--amcl-timeout', type=float, default=300.0,
                        help='seconds to wait for AMCL to start (default: 300)')
    args, _ = parser.parse_known_args(argv)
    try:
        return run(args.truth, args.timeout, args.amcl_timeout)
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    sys.exit(main())
