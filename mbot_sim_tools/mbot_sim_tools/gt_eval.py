"""
Ground-truth evaluation of the robot pose and of a saved map.

    ros2 run mbot_sim_tools mbot_sim_gt_eval pose --frame odom --duration 30 --csv run.csv
    ros2 run mbot_sim_tools mbot_sim_gt_eval map my_map.yaml --world maze1

pose: records /sim/ground_truth (base_footprint in the world frame) and the TF
<frame> -> base_footprint, then reports position and heading errors.
map: compares the occupied cells of a map_saver map with ground_truth.pgm.
"""

import argparse
import csv
import math
from pathlib import Path
import sys
import time

from mbot_sim_tools.geometry import evaluate_trajectory, path_length
from mbot_sim_tools.maps import compare_maps, load_map
from mbot_sim_tools.stats import summarize
import numpy as np
import yaml

GROUND_TRUTH_TOPIC = '/sim/ground_truth'
SIM_OUTPUT_DIR = Path('/tmp/mbot_sim')


def record_poses(frame, base_frame, duration, rate_hz):
    """Return (ground_truth, estimate) arrays of rows t, x, y, yaw."""
    from mbot_sim_tools.geometry import yaw_from_quaternion
    from mbot_sim_tools.recording import stamp_to_sec
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    gt, est = [], []
    rclpy.init()
    node = rclpy.create_node('mbot_sim_gt_eval')
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, node)  # unsubscribes when garbage collected

    def on_ground_truth(msg):
        p = msg.pose.pose
        gt.append((stamp_to_sec(msg.header.stamp), p.position.x, p.position.y,
                   yaw_from_quaternion(p.orientation.x, p.orientation.y,
                                       p.orientation.z, p.orientation.w)))

    def sample_tf():
        try:
            tf = tf_buffer.lookup_transform(frame, base_frame, Time())
        except TransformException:
            return
        t = stamp_to_sec(tf.header.stamp)
        if est and t <= est[-1][0]:
            return
        tr, q = tf.transform.translation, tf.transform.rotation
        est.append((t, tr.x, tr.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)))

    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=200,
                     reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Odometry, GROUND_TRUTH_TOPIC, on_ground_truth, qos)
    node.create_timer(1.0 / rate_hz, sample_tf)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    end = time.monotonic() + duration
    try:
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        print('interrupted, evaluating what was recorded', file=sys.stderr)
    finally:
        executor.shutdown()
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()
    return np.array(gt).reshape(-1, 4), np.array(est).reshape(-1, 4)


def _stats_line(label, values, scale=1.0, digits=3):
    s = summarize(np.abs(values) * scale)
    keys = ('mean', 'rmse', 'median', 'p95', 'max')
    return f'{label:<20}' + '  '.join(f'{k} {s[k]:.{digits}f}' for k in keys)


def write_csv(path, result):
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['t', 'gt_x', 'gt_y', 'gt_yaw', 'est_x', 'est_y', 'est_yaw',
                         'position_error', 'heading_error'])
        t0 = result.t[0]
        for i in range(len(result.t)):
            writer.writerow([f'{result.t[i] - t0:.4f}',
                             *(f'{v:.5f}' for v in result.gt[i]),
                             *(f'{v:.5f}' for v in result.est[i]),
                             f'{result.position_error[i]:.5f}',
                             f'{result.heading_error[i]:.5f}'])


def run_pose(args):
    gt, est = record_poses(args.frame, args.base_frame, args.duration, args.rate)
    if len(gt) < 2:
        print(f'no ground truth on {GROUND_TRUTH_TOPIC}: is sim_bringup running?',
              file=sys.stderr)
        return 1
    if not len(est):
        print(f'no TF {args.frame} -> {args.base_frame}', file=sys.stderr)
        return 1
    align = args.align or ('identity' if args.frame == 'map' else 'first')
    if args.world_to_frame:
        x, y, yaw_deg = args.world_to_frame
        world_T_frame, how = (x, y, math.radians(yaw_deg)), 'given'
    elif align == 'identity':
        world_T_frame, how = (0.0, 0.0, 0.0), 'identity'
    else:
        world_T_frame, how = None, 'first sample'
    try:
        r = evaluate_trajectory(gt, est, world_T_frame)
    except ValueError as e:
        print(f'cannot evaluate: {e}', file=sys.stderr)
        return 1

    length = path_length(r.gt[:, 0], r.gt[:, 1])
    ax, ay, ayaw = r.world_T_frame
    print(f'{args.frame} -> {args.base_frame} vs {GROUND_TRUTH_TOPIC}: {len(r.t)} samples '
          f'over {r.t[-1] - r.t[0]:.1f} s, ground-truth path {length:.2f} m')
    print(f'world -> {args.frame} ({how}): x {ax:.3f} m, y {ay:.3f} m, '
          f'yaw {math.degrees(ayaw):.1f} deg')
    print(_stats_line('position error [m]', r.position_error))
    print(_stats_line('heading error [deg]', r.heading_error, math.degrees(1.0), 2))
    final = r.position_error[-1]
    drift = f' ({100 * final / length:.1f} % of path)' if length > 0.1 else ''
    print(f'final error: {final:.3f} m{drift}, {math.degrees(r.heading_error[-1]):.2f} deg')
    gx, gy, gyaw = r.gt[-1]
    print(f'true final pose: x {gx:.3f} m, y {gy:.3f} m, heading {math.degrees(gyaw):.1f} deg '
          '(world frame)')
    if args.csv:
        write_csv(args.csv, r)
        print(f'wrote {args.csv}')
    return 0


def run_map(args):
    truth_path = args.truth or (SIM_OUTPUT_DIR / args.world / 'ground_truth.yaml'
                                if args.world else None)
    if truth_path is None:
        print('give --truth <ground_truth.yaml> or --world <name>', file=sys.stderr)
        return 2
    estimate, truth = load_map(args.map), load_map(truth_path)
    if args.world_to_map is not None:
        (x, y, yaw_deg), how = args.world_to_map, 'given'
    else:
        # slam_toolbox's map frame starts at odom, which starts at the spawn pose.
        spawn_path = Path(truth_path).parent / 'spawn.yaml'
        spawn = yaml.safe_load(spawn_path.read_text()) if spawn_path.is_file() else None
        if spawn:
            x, y, yaw_deg = spawn['x'], spawn['y'], math.degrees(spawn['yaw'])
            how = 'spawn pose'
        else:
            (x, y, yaw_deg), how = (0.0, 0.0, 0.0), 'identity'
    c = compare_maps(estimate, truth, (x, y, math.radians(yaw_deg)), args.tolerance,
                     args.truth_cells)
    print(f'map {args.map} ({estimate.resolution:g} m) vs ground truth {truth_path} '
          f'({truth.resolution:g} m)')
    print(f'world -> map ({how}): x {x:.3f} m, y {y:.3f} m, yaw {yaw_deg:.1f} deg, '
          f'tolerance {args.tolerance:g} m')
    print(f'precision {c.precision:.3f} ({c.map_cells_matched}/{c.num_map_cells} occupied map '
          f'cells near a wall)')
    print(f'recall    {c.recall:.3f} ({c.truth_cells_matched}/{c.num_truth_cells} ground-truth '
          f'{args.truth_cells} cells mapped)')
    print(f'f1        {c.f1:.3f}')
    coarse = max(estimate.resolution, truth.resolution)
    if args.tolerance < coarse / math.sqrt(2):
        print(f'note: tolerance is below the cell half-diagonal ({coarse / math.sqrt(2):.3f} m), '
              f'so even a perfect map can miss. Consider --tolerance {coarse:g}.')
    return 0


def _parser():
    parser = argparse.ArgumentParser(
        description='Evaluate the robot pose or a saved map against mbot_sim ground truth.')
    sub = parser.add_subparsers(dest='command', required=True)

    pose = sub.add_parser('pose', help='compare TF <frame> -> base_footprint with '
                          f'{GROUND_TRUTH_TOPIC}')
    pose.add_argument('--frame', default='odom', help='estimate frame, e.g. odom or map '
                      '(default: odom)')
    pose.add_argument('--base-frame', default='base_footprint')
    pose.add_argument('--duration', type=float, default=30.0, help='seconds (default: 30)')
    pose.add_argument('--rate', type=float, default=20.0, help='TF sampling rate in Hz '
                      '(default: 20)')
    pose.add_argument('--align', choices=('first', 'identity'),
                      help='world -> frame alignment: first estimate on ground truth, or '
                      'identity (default: identity for map, first otherwise)')
    pose.add_argument('--world-to-frame', type=float, nargs=3, metavar=('X', 'Y', 'YAW_DEG'),
                      help='explicit world -> frame transform, overrides --align')
    pose.add_argument('--csv', help='write per-sample poses and errors to this CSV file')
    pose.set_defaults(run=run_pose)

    cmp_map = sub.add_parser('map', help='compare a map_saver map with ground_truth.pgm')
    cmp_map.add_argument('map', help='saved map YAML (map_saver output)')
    cmp_map.add_argument('--truth', help='ground-truth map YAML')
    cmp_map.add_argument('--world', help=f'world name, reads {SIM_OUTPUT_DIR}/<world>/'
                         'ground_truth.yaml when --truth is not given')
    cmp_map.add_argument('--world-to-map', type=float, nargs=3, default=None,
                         metavar=('X', 'Y', 'YAW_DEG'),
                         help='pose of the map frame in the world (default: the spawn pose '
                              'from spawn.yaml next to the ground truth, where slam_toolbox '
                              'starts its map, else identity)')
    cmp_map.add_argument('--tolerance', type=float, default=0.02,
                         help='match distance between cell centres in m (default: 0.02)')
    cmp_map.add_argument('--truth-cells', choices=('surface', 'all'), default='surface',
                         help='ground-truth cells counted for recall (default: surface, '
                         'occupied cells next to a non-occupied cell)')
    cmp_map.set_defaults(run=run_map)
    return parser


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if not argv or argv[0] not in ('pose', 'map', '-h', '--help'):
        argv.insert(0, 'pose')  # pose is the default subcommand
    args = _parser().parse_args(argv)
    return args.run(args)


if __name__ == '__main__':
    sys.exit(main())
