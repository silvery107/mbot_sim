"""
End-to-end self-test of a running sim (``sim_bringup.launch.py``).

It drives the robot through a short pattern (still, forward, still, spin,
still) and checks, against Gazebo ground truth:

- every topic carries wall-clock stamps (catches a bridge that kept sim time),
- the ground-truth pose starts at the layout spawn pose (world frame),
- the firmware encoder sign convention (left ticks up, right ticks down forward),
- odometry follows ground truth (distance and heading),
- lidar scans land on the ground-truth walls, still and while spinning
  (deskewed with the emulator's ``beam_time_order``), and that skipping the
  deskew is worse while spinning.

Usage: ``ros2 run mbot_sim_tools mbot_sim_selftest --world maze1``.
Exit code 0 when every check passes.
"""

import argparse
from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
import time

from mbot_sim_tools.geometry import yaw_from_quaternion
from mbot_sim_tools.maps import cell_centers, load_map, surface_cells
import numpy as np
import yaml

DEFAULT_OUTPUT_ROOT = '/tmp/mbot_sim'


@dataclass
class Samples:
    """Messages recorded during the self-test (times in seconds)."""

    gt: list = field(default_factory=list)          # (stamp, recv, x, y, yaw)
    joints_lag: list = field(default_factory=list)  # recv - stamp
    imu_lag: list = field(default_factory=list)
    odom: list = field(default_factory=list)        # (stamp, recv, x, y, yaw)
    encoders: list = field(default_factory=list)    # (recv, left, right)
    # (stamp, recv, scan_time, angle_min, inc, ranges)
    scans: list = field(default_factory=list)
    phases: list = field(default_factory=list)      # (name, t_start, t_end)


@dataclass
class Result:
    name: str
    ok: bool
    detail: str


# ------------------------------------------------------------- pure checks


def wall_distance(points, walls_xy):
    """Distance from each 2D point to the nearest wall cell centre (brute force)."""
    if len(points) == 0 or len(walls_xy) == 0:
        return np.array([])
    out = np.empty(len(points))
    for start in range(0, len(points), 256):
        chunk = points[start:start + 256]
        d2 = ((chunk[:, None, :] - walls_xy[None, :, :]) ** 2).sum(-1)
        out[start:start + 256] = np.sqrt(d2.min(1))
    return out


def interpolate_pose(gt, t):
    """Interpolate (x, y, yaw) at times ``t`` from rows (t, x, y, unwrapped yaw)."""
    return (np.interp(t, gt[:, 0], gt[:, 1]), np.interp(t, gt[:, 0], gt[:, 2]),
            np.interp(t, gt[:, 0], gt[:, 3]))


def project_scan(scan, gt, mount, order):
    """
    World points of one scan.

    ``order`` is 'reverse', 'forward' or 'none' (every beam at the stamp).
    ``gt`` rows are (t, x, y, unwrapped yaw) in wall-clock seconds.
    """
    stamp, _, scan_time, angle_min, inc, ranges = scan
    n = len(ranges)
    idx = np.arange(n)
    if order == 'none' or scan_time <= 0.0:
        k = np.zeros(n)
    elif order == 'reverse':
        k = (n - 1 - idx).astype(float)
    else:
        k = idx.astype(float)
    t = stamp + k * (scan_time / max(n - 1, 1))
    x, y, yaw = interpolate_pose(gt, t)
    mx, my, myaw = mount
    lx = x + np.cos(yaw) * mx - np.sin(yaw) * my
    ly = y + np.sin(yaw) * mx + np.cos(yaw) * my
    beam = yaw + myaw + angle_min + idx * inc
    ok = np.isfinite(ranges)
    return np.column_stack([lx + ranges * np.cos(beam), ly + ranges * np.sin(beam)])[ok]


def scan_errors(scans, gt, mount, order, walls_xy):
    """Median point-to-wall distance [m] of every scan."""
    errors = []
    for scan in scans:
        pts = project_scan(scan, gt, mount, order)
        if len(pts) > 50:
            errors.append(float(np.median(wall_distance(pts, walls_xy))))
    return np.array(errors)


def phase_window(phases, name):
    for phase, t0, t1 in phases:
        if phase == name:
            return t0, t1
    return None


def evaluate(samples, spawn, mount, order, walls_xy, tolerance=0.015):
    """Run every check on recorded samples. Returns a list of Result."""
    results = []
    gt = np.array([(s, x, y, yaw) for s, _, x, y, yaw in samples.gt]) if samples.gt else None

    # 1. Wall-clock stamps everywhere.
    lags = {
        '/sim/ground_truth': [r - s for s, r, *_ in samples.gt],
        '/sim/joint_states': samples.joints_lag,
        '/sim/imu': samples.imu_lag,
        '/odom': [r - s for s, r, *_ in samples.odom],
        '/scan': [r - s for s, r, *_ in samples.scans],
    }
    for topic, lag in lags.items():
        if not lag:
            results.append(Result(f'{topic} received', False, 'no messages'))
            continue
        med = float(np.median(lag))
        results.append(Result(f'{topic} wall-clock stamps', abs(med) < 0.25,
                              f'median receive - stamp {med * 1e3:.1f} ms'))
    if gt is None or len(gt) < 10:
        results.append(Result('ground truth', False, 'too few /sim/ground_truth messages'))
        return results
    gt[:, 3] = np.unwrap(gt[:, 3])

    # 2. Ground truth in the world frame: odometry starts at the spawn pose, so the
    #    first ground-truth pose is the spawn pose composed with the first odometry
    #    pose (equal to the spawn pose on a fresh launch). Repeat runs stay valid
    #    unless /reset_odometry was called after moving.
    x0, y0, yaw0 = gt[0, 1], gt[0, 2], gt[0, 3]
    ox, oy, oyaw = (samples.odom[0][2:] if samples.odom else (0.0, 0.0, 0.0))
    c, s_ = math.cos(spawn['yaw']), math.sin(spawn['yaw'])
    ex, ey = spawn['x'] + c * ox - s_ * oy, spawn['y'] + s_ * ox + c * oy
    eyaw = spawn['yaw'] + oyaw
    travelled = math.hypot(ox, oy)
    d = math.hypot(x0 - ex, y0 - ey)
    dyaw = abs(math.atan2(math.sin(yaw0 - eyaw), math.cos(yaw0 - eyaw)))
    ok = d < 0.05 + 0.03 * travelled and dyaw < 0.1 + 0.03 * abs(oyaw)
    results.append(Result('ground truth in the world frame', ok,
                          f'first pose ({x0:.3f}, {y0:.3f}, {yaw0:.3f}) vs spawn + odometry '
                          f'({ex:.3f}, {ey:.3f}, {eyaw:.3f})'))

    # 3. Encoder signs while driving forward.
    fwd = phase_window(samples.phases, 'forward')
    if fwd and samples.encoders:
        enc = np.array(samples.encoders)
        before = enc[enc[:, 0] <= fwd[0]]
        after = enc[enc[:, 0] >= fwd[1] + 0.5]
        if len(before) and len(after):
            dl, dr = after[0, 1] - before[-1, 1], after[0, 2] - before[-1, 2]
            results.append(Result('encoder signs (forward: left up, right down)', dl > 0 > dr,
                                  f'delta ticks left {dl:+.0f}, right {dr:+.0f}'))
    # 4. Odometry follows ground truth: displacement while driving, heading while spinning.
    if samples.odom:
        od = np.array([(s, x, y, yaw) for s, _, x, y, yaw in samples.odom])
        od[:, 3] = np.unwrap(od[:, 3])

        def change(rows, t0, t1):
            a = np.array([np.interp(t0, rows[:, 0], rows[:, k]) for k in (1, 2, 3)])
            b = np.array([np.interp(t1, rows[:, 0], rows[:, k]) for k in (1, 2, 3)])
            return math.hypot(*(b[:2] - a[:2])), b[2] - a[2]

        for phase, nxt in (('forward', 'pause'), ('spin', 'still_end')):
            window, after = phase_window(samples.phases, phase), phase_window(samples.phases, nxt)
            if not window or not after or window[1] - window[0] < 0.5:
                continue
            t0, t1 = window[0], after[1] - 0.2
            gd, gyaw = change(gt, t0, t1)
            odd, oyaw = change(od, t0, t1)
            if phase == 'forward':
                ok = abs(odd - gd) <= 0.03 * gd + 0.01
                detail = f'distance odom {odd:.3f} m, ground truth {gd:.3f} m'
            else:
                ok = abs(oyaw - gyaw) <= 0.03 * abs(gyaw) + 0.03
                detail = f'turn odom {oyaw:.3f} rad, ground truth {gyaw:.3f} rad'
            results.append(Result(f'odometry follows ground truth ({phase})', ok, detail))

    # 5. Scans on the walls.
    def scans_in(name):
        window = phase_window(samples.phases, name)
        if not window:
            return []
        return [s for s in samples.scans
                if window[0] + 0.3 <= s[0] and s[0] + s[2] <= window[1]
                and gt[0, 0] <= s[0] and s[0] + s[2] <= gt[-1, 0]]

    still = scans_in('still_start') + scans_in('still_end')
    spin = scans_in('spin')
    if still:
        e = scan_errors(still, gt, mount, order, walls_xy)
        results.append(Result('still scans on walls', len(e) > 0 and np.median(e) < tolerance,
                              f'{len(e)} scans, median {np.median(e) * 1e3:.1f} mm'))
    if spin:
        e_ok = scan_errors(spin, gt, mount, order, walls_xy)
        e_none = scan_errors(spin, gt, mount, 'none', walls_xy)
        results.append(Result(f'spinning scans on walls (deskew {order})',
                              len(e_ok) > 0 and np.median(e_ok) < tolerance,
                              f'{len(e_ok)} scans, median {np.median(e_ok) * 1e3:.1f} mm'))
        if order != 'none':
            results.append(Result('spinning without deskew is worse',
                                  np.median(e_none) > np.median(e_ok),
                                  f'median {np.median(e_none) * 1e3:.1f} mm without deskew'))
    return results


# ------------------------------------------------------------- ROS side


def _stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def _get_param(node, target, name):
    """Return the ParameterValue of ``target``'s parameter ``name``, or None."""
    from rcl_interfaces.srv import GetParameters
    import rclpy
    client = node.create_client(GetParameters, f'{target}/get_parameters')
    if not client.wait_for_service(timeout_sec=3.0):
        return None
    future = client.call_async(GetParameters.Request(names=[name]))
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    if not future.done() or not future.result().values:
        return None
    return future.result().values[0]


def run(args):
    import rclpy
    from geometry_msgs.msg import Twist
    from mbot_interfaces.msg import Encoders
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState, LaserScan
    from tf2_ros import Buffer, TransformListener

    out_dir = Path(args.output_root) / args.world
    spawn = yaml.safe_load((out_dir / 'spawn.yaml').read_text())
    grid = load_map(out_dir / 'ground_truth.yaml')
    walls_xy = cell_centers(grid, surface_cells(grid.occupied))

    rclpy.init()
    node = rclpy.create_node('mbot_sim_selftest')
    clock = node.get_clock()
    now = lambda: clock.now().nanoseconds * 1e-9  # noqa: E731
    s = Samples()
    qos = qos_profile_sensor_data

    def on_gt(m):
        q = m.pose.pose.orientation
        s.gt.append((_stamp(m), now(), m.pose.pose.position.x, m.pose.pose.position.y,
                     yaw_from_quaternion(q.x, q.y, q.z, q.w)))

    def on_odom(m):
        q = m.pose.pose.orientation
        s.odom.append((_stamp(m), now(), m.pose.pose.position.x, m.pose.pose.position.y,
                       yaw_from_quaternion(q.x, q.y, q.z, q.w)))

    node.create_subscription(Odometry, '/sim/ground_truth', on_gt, qos)
    node.create_subscription(Odometry, '/odom', on_odom, qos)
    node.create_subscription(JointState, '/sim/joint_states',
                             lambda m: s.joints_lag.append(now() - _stamp(m)), qos)
    node.create_subscription(Imu, '/sim/imu', lambda m: s.imu_lag.append(now() - _stamp(m)), qos)
    node.create_subscription(
        Encoders, '/encoders',
        lambda m: s.encoders.append((now(), float(m.ticks[0]), float(m.ticks[1]))), qos)
    node.create_subscription(
        LaserScan, '/scan',
        lambda m: s.scans.append((_stamp(m), now(), m.scan_time, m.angle_min,
                                  m.angle_increment, np.array(m.ranges, dtype=float))), qos)
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    from rcl_interfaces.msg import ParameterType
    value = _get_param(node, '/sllidar_node', 'beam_time_order')
    order = value.string_value if value is not None and value.string_value else 'reverse'
    value = _get_param(node, '/sllidar_node', 'distortion')
    if value is not None and value.type == ParameterType.PARAMETER_BOOL and not value.bool_value:
        order = 'none'

    def spin_for(seconds, twist=None):
        t_end = now() + seconds
        while now() < t_end:
            if twist is not None:
                cmd.publish(twist)
            rclpy.spin_once(node, timeout_sec=0.02)

    spin_for(1.0)
    mount = None
    for _ in range(50):
        try:
            tr = tf_buffer.lookup_transform('base_footprint', 'lidar_link', rclpy.time.Time())
            q = tr.transform.rotation
            mount = (tr.transform.translation.x, tr.transform.translation.y,
                     yaw_from_quaternion(q.x, q.y, q.z, q.w))
            break
        except Exception:  # noqa: BLE001 (tf2 raises several exception types)
            spin_for(0.1)
    if mount is None:
        print('FAIL: no TF base_footprint -> lidar_link (is sim_bringup running?)')
        return 1

    # Free distance straight ahead decides how far to drive.
    ahead = 0.0
    if s.scans:
        _, _, _, angle_min, inc, ranges = s.scans[-1]
        front = (-mount[2] - angle_min) % (2 * math.pi)  # beam pointing along base +x
        i = int(round(front / inc)) % len(ranges)
        window = ranges[max(i - 15, 0):i + 16]
        window = window[np.isfinite(window)]
        ahead = float(window.min()) if len(window) else 2.0
    forward_time = max(0.0, min(2.5, (ahead - 0.3) / args.speed))

    stop = Twist()
    fwd = Twist()
    fwd.linear.x = args.speed
    turn = Twist()
    turn.angular.z = args.turn_rate
    pattern = [('still_start', 2.0, stop), ('forward', forward_time, fwd), ('pause', 1.0, stop),
               ('spin', args.spin_time, turn), ('still_end', 2.0, stop)]
    print(f'self-test: world {args.world}, beam order {order}, '
          f'{ahead:.2f} m free ahead, driving {forward_time * args.speed:.2f} m')
    for name, seconds, twist in pattern:
        t0 = now()
        spin_for(seconds, twist)
        s.phases.append((name, t0, now()))
    cmd.publish(stop)
    spin_for(0.5)
    node.destroy_node()
    rclpy.shutdown()

    results = evaluate(s, spawn, mount, order, walls_xy, args.tolerance)
    width = max(len(r.name) for r in results)
    for r in results:
        print(f"{'PASS' if r.ok else 'FAIL'}  {r.name:<{width}}  {r.detail}")
    ok = all(r.ok for r in results)
    print('SELFTEST PASS' if ok else 'SELFTEST FAIL')
    return 0 if ok else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('--world', default='maze1', help='world name used by sim_bringup')
    parser.add_argument('--output-root', default=DEFAULT_OUTPUT_ROOT,
                        help='directory holding <world>/spawn.yaml and ground_truth.yaml')
    parser.add_argument('--speed', type=float, default=0.2, help='forward speed [m/s]')
    parser.add_argument('--turn-rate', type=float, default=1.0, help='spin rate [rad/s]')
    parser.add_argument('--spin-time', type=float, default=3.0, help='spin duration [s]')
    parser.add_argument('--tolerance', type=float, default=0.015,
                        help='max median point-to-wall distance [m]')
    args = parser.parse_args(argv)
    t0 = time.monotonic()
    code = run(args)
    print(f'({time.monotonic() - t0:.1f} s)')
    return code


if __name__ == '__main__':
    sys.exit(main())
