"""
Environment self-check for mbot_sim.

    ros2 run mbot_sim_tools mbot_sim_doctor

Checks ROS discovery settings, CPUs and memory, the OpenGL renderer, the
Gazebo real-time factor, the /scan and /odom rates and, when the camera runs,
the rate at each stage of the camera pipeline. Prints a fix for every
warning. Exits with 1 when there is a warning.
"""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

from mbot_sim_tools.stats import rate_stats

OK, INFO, WARN = 'OK', 'INFO', 'WARN'

RTF_MIN = 0.9
SCAN_MIN_HZ = 9.5
ODOM_MIN_HZ = 20.0
CAMERA_MIN_HZ = 8.0
MIN_CPUS = 4
MIN_RAM_GIB = 4.0
MIN_AVAILABLE_GIB = 1.5
SOFTWARE_RENDERERS = ('llvmpipe', 'softpipe', 'swrast', 'software rasterizer')
GIB = 1024 ** 3


# The camera pipeline in order: the camera driver (camera_relay in the sim),
# image_proc rectification and apriltag_node. The camera runs at 10 Hz. On a
# busy 8-core machine rectification passes 8.2 to 8.6 Hz of it, which is fine,
# so a stage warns below 8 Hz. The first slow stage is where frames get lost.
CAMERA_STAGES = (
    ('/camera/image_raw', 'sensor_msgs/msg/Image', CAMERA_MIN_HZ),
    ('/image_rect', 'sensor_msgs/msg/Image', CAMERA_MIN_HZ),
    ('/detections', 'apriltag_msgs/msg/AprilTagDetectionArray', CAMERA_MIN_HZ),
)


@dataclass(frozen=True)
class Finding:
    """One doctor result with an optional fix."""

    level: str
    message: str
    fix: str = ''


def check_ros_env(env):
    out = []
    distro = env.get('ROS_DISTRO')
    if not distro:
        out.append(Finding(WARN, 'ROS is not sourced (ROS_DISTRO is unset)',
                           'source /opt/ros/jazzy/setup.bash'))
    elif distro != 'jazzy':
        out.append(Finding(WARN, f'ROS_DISTRO={distro}, mbot_sim targets jazzy',
                           'run the sim inside the mbot_sim container'))
    else:
        out.append(Finding(OK, 'ROS_DISTRO=jazzy'))

    discovery = env.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
    localhost_only = env.get('ROS_LOCALHOST_ONLY') == '1'
    private = discovery in ('LOCALHOST', 'OFF') or (discovery is None and localhost_only)
    if private:
        setting = (f'ROS_AUTOMATIC_DISCOVERY_RANGE={discovery}' if discovery
                   else 'ROS_LOCALHOST_ONLY=1')
        out.append(Finding(OK, f'ROS discovery stays on this machine ({setting})'))
    else:
        current = discovery or 'SUBNET (default)'
        out.append(Finding(WARN, f'ROS discovery range is {current}: '
                           'other computers on the network see your topics and you see theirs',
                           'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST'))

    raw_domain = env.get('ROS_DOMAIN_ID', '').strip() or '0'
    try:
        domain = int(raw_domain)
    except ValueError:
        domain = -1
    if not 0 <= domain <= 101:
        out.append(Finding(WARN, f'ROS_DOMAIN_ID={raw_domain} is not in 0..101',
                           'export ROS_DOMAIN_ID=<number from 1 to 101>'))
    elif domain == 0 and not private:
        out.append(Finding(WARN, 'ROS_DOMAIN_ID is 0 and discovery reaches the network',
                           'export ROS_DOMAIN_ID=<number from 1 to 101 unique in your lab>'))
    else:
        out.append(Finding(OK, f'ROS_DOMAIN_ID={domain}'))
    return out


def _read(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return None


def usable_cpus():
    cpus = len(os.sched_getaffinity(0)) if hasattr(os, 'sched_getaffinity') else os.cpu_count()
    quota = (_read('/sys/fs/cgroup/cpu.max') or 'max').split()
    if quota[0] != 'max' and len(quota) == 2:
        cpus = min(cpus, int(quota[0]) / int(quota[1]))
    return cpus


def memory_gib():
    """Return (total, available) memory in GiB, honouring a cgroup v2 limit."""
    info = {}
    for line in (_read('/proc/meminfo') or '').splitlines():
        key, _, value = line.partition(':')
        info[key] = int(value.split()[0]) * 1024
    total, available = info.get('MemTotal', 0), info.get('MemAvailable', 0)
    limit = _read('/sys/fs/cgroup/memory.max')
    if limit and limit != 'max':
        used = int(_read('/sys/fs/cgroup/memory.current') or 0)
        total = min(total, int(limit))
        available = min(available, int(limit) - used)
    return total / GIB, available / GIB


def check_resources():
    out = []
    cpus = usable_cpus()
    if cpus < MIN_CPUS:
        out.append(Finding(WARN, f'{cpus:g} CPUs available, Gazebo plus SLAM needs about '
                           f'{MIN_CPUS}', 'give Docker more CPUs (Docker Desktop: Settings > '
                           'Resources) or close other applications'))
    else:
        out.append(Finding(OK, f'{cpus:g} CPUs available'))
    total, available = memory_gib()
    if total < MIN_RAM_GIB:
        out.append(Finding(WARN, f'{total:.1f} GiB of memory, mbot_sim needs about '
                           f'{MIN_RAM_GIB:g} GiB', 'give Docker more memory (Docker Desktop: '
                           'Settings > Resources)'))
    elif available < MIN_AVAILABLE_GIB:
        out.append(Finding(WARN, f'only {available:.1f} GiB of {total:.1f} GiB memory free',
                           'close other applications'))
    else:
        out.append(Finding(OK, f'memory {available:.1f} GiB free of {total:.1f} GiB'))
    return out


def parse_glxinfo(text):
    m = re.search(r'OpenGL renderer string:\s*(.+)', text)
    return m.group(1).strip() if m else None


def check_opengl():
    if not shutil.which('glxinfo'):
        return [Finding(INFO, 'glxinfo not found, skipping the OpenGL check '
                        '(apt install mesa-utils to enable it)')]
    try:
        proc = subprocess.run(['glxinfo', '-B'], capture_output=True, text=True, timeout=10)
        renderer = parse_glxinfo(proc.stdout) if proc.returncode == 0 else None
    except subprocess.TimeoutExpired:
        renderer = None
    return [renderer_finding(renderer)]


def renderer_finding(renderer):
    """Classify the OpenGL renderer string, or None without a display."""
    if renderer is None:
        return Finding(INFO, 'no OpenGL display, skipping the renderer check (fine for '
                       'lidar worlds, Gazebo runs headless)')
    if any(s in renderer.lower() for s in SOFTWARE_RENDERERS):
        # Not a warning: with both windows and the camera the sim holds real time
        # on 8 laptop-class cores (mbot_sim_bench full).
        return Finding(INFO, f'software OpenGL renderer ({renderer}): the windows and the '
                       'camera render on the CPU, which needs about 4 free cores with both '
                       'windows and the camera open')
    return Finding(OK, f'OpenGL renderer: {renderer}')


def parse_rtf(text):
    m = re.search(r'real_time_factor:\s*([-+0-9.eE]+)', text)
    return float(m.group(1)) if m else None


def _gz(args, timeout):
    try:
        proc = subprocess.run(['gz', *args], capture_output=True, text=True, timeout=timeout)
        return proc.stdout
    except subprocess.TimeoutExpired:
        return ''


def check_rtf(timeout=10.0):
    if not shutil.which('gz'):
        return [Finding(WARN, 'gz not found, skipping the real-time factor check',
                        'run the doctor inside the mbot_sim container')]
    rtf = parse_rtf(_gz(['topic', '-e', '-t', '/stats', '-n', '1'], timeout))
    if rtf is None:  # fall back to the per-world statistics topic
        worlds = re.findall(r'^(/world/[^/\s]+/stats)$', _gz(['topic', '-l'], timeout), re.M)
        if worlds:
            rtf = parse_rtf(_gz(['topic', '-e', '-t', worlds[0], '-n', '1'], timeout))
    if rtf is None:
        return [Finding(WARN, 'no Gazebo statistics received',
                        'start the sim (ros2 launch mbot_sim_gazebo sim_bringup.launch.py) and '
                        'use the same GZ_IP as the launch (the image sets GZ_IP=127.0.0.1)')]
    if rtf < RTF_MIN:
        return [Finding(WARN, f'Gazebo real-time factor {rtf:.2f} (< {RTF_MIN}): the sim runs '
                        'slower than the wall clock', 'close other applications, keep gui:=false '
                        'and camera:=false, give Docker more CPUs')]
    return [Finding(OK, f'Gazebo real-time factor {rtf:.2f}')]


def rate_topics():
    """Return the topics whose rates the doctor measures, in collect_live's format."""
    topics = {
        '/scan': {'type': 'sensor_msgs/msg/LaserScan', 'reliability': 'best_effort',
                  'durability': 'volatile'},
        '/odom': {'type': 'nav_msgs/msg/Odometry', 'reliability': 'best_effort',
                  'durability': 'volatile'},
    }
    # Only the arrival times count, so the images come raw (deserializing every
    # 0.9 MB image in Python costs frames). They come reliable like their
    # publishers: best effort over UDP drops a whole image when one fragment
    # is lost, and the doctor measured a third of the real rate.
    for topic, msg_type, _min_hz in CAMERA_STAGES:
        topics[topic] = {'type': msg_type, 'reliability': 'reliable',
                         'durability': 'volatile', 'raw': True}
    return topics


def check_rates(duration):
    try:
        from mbot_sim_tools.live import collect_live
    except ImportError as e:
        return [Finding(WARN, f'cannot import rclpy ({e}), skipping the rate check',
                        'source /opt/ros/jazzy/setup.bash')]
    rec = collect_live(rate_topics(), duration, 'mbot_sim_doctor')
    out = []
    for topic, min_hz in (('/scan', SCAN_MIN_HZ), ('/odom', ODOM_MIN_HZ)):
        rate = rate_stats(rec.recv[topic])
        if rate is None:
            out.append(Finding(WARN, f'no {topic} messages in {duration:g} s',
                               'start sim_bringup, and use the same ROS_DOMAIN_ID and discovery '
                               'range in every terminal'))
        elif rate.mean_hz < min_hz:
            out.append(Finding(WARN, f'{topic} at {rate.mean_hz:.2f} Hz (< {min_hz:g} Hz)',
                               'the machine is overloaded: check the real-time factor, close '
                               'other applications, give Docker more CPUs'))
        else:
            out.append(Finding(OK, f'{topic} at {rate.mean_hz:.2f} Hz'))
    out += camera_findings({t: rate_stats(rec.recv[t]) for t, _m, _h in CAMERA_STAGES},
                           published_topics(rec), duration)
    if '/clock' in rec.graph_topics:
        out.append(Finding(WARN, 'a /clock topic exists, but mbot_sim runs on the wall clock',
                           'do not bridge /clock and do not set use_sim_time'))
    return out


def published_topics(rec):
    """
    Return the measured topics that have a publisher.

    The graph lists every topic someone subscribes to, so the doctor's own
    subscriptions would make the camera topics look published without a camera.
    """
    return {topic for topic, publishers in rec.publishers.items() if publishers}


def camera_findings(rates, published, duration):
    """Check each camera stage from {topic: RateStats or None} and the published topics."""
    if CAMERA_STAGES[0][0] not in published:
        return [Finding(INFO, 'no camera topics, so the camera pipeline is not checked '
                        '(start sim_bringup with camera:=true to check it)')]
    out = []
    for topic, _msg_type, min_hz in CAMERA_STAGES:
        rate = rates.get(topic)
        if topic not in published:
            out.append(Finding(INFO, f'{topic} is not published '
                               '(start sim_apriltag.launch.py to check it)'))
        elif rate is None:
            out.append(Finding(WARN, f'no {topic} messages in {duration:g} s',
                               'check the log of the node that publishes it'))
        elif rate.mean_hz < min_hz:
            out.append(Finding(WARN, f'{topic} at {rate.mean_hz:.2f} Hz (< {min_hz:g} Hz)',
                               'frames are lost at this stage: check the real-time factor '
                               'and the CPU use of the node that publishes it'))
        else:
            out.append(Finding(OK, f'{topic} at {rate.mean_hz:.2f} Hz'))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description='Check that this machine can run mbot_sim.')
    parser.add_argument('--duration', type=float, default=5.0,
                        help='seconds to measure the topic rates (default: 5)')
    parser.add_argument('--skip-ros', action='store_true', help='skip the topic rate check')
    parser.add_argument('--skip-gz', action='store_true', help='skip the real-time factor check')
    args = parser.parse_args(argv)

    findings = check_ros_env(os.environ) + check_resources() + check_opengl()
    if not args.skip_gz:
        findings += check_rtf()
    if not args.skip_ros:
        try:
            findings += check_rates(args.duration)
        except KeyboardInterrupt:
            return 130
    for f in findings:
        print(f'[{f.level:^4}] {f.message}')
        if f.fix:
            print(f'       fix: {f.fix}')
    warnings = sum(f.level == WARN for f in findings)
    print(f'\n{warnings} warning(s)' if warnings else '\nall good')
    return 1 if warnings else 0


if __name__ == '__main__':
    sys.exit(main())
