"""
Measure how fast the running sim goes and what it costs on this machine.

    ros2 run mbot_sim_tools mbot_sim_bench headless
    ros2 run mbot_sim_tools mbot_sim_bench full

Start the sim first, then run this in the same container (it reads /proc to
see the sim's processes). The scenario sets the check:

- headless: sim_bringup without camera and windows. The bench lifts Gazebo's
  real-time lock for the measurement (and puts it back), so the result is how
  many times faster than real time the sim could run. Target 10.
- full: camera, the Gazebo and RViz windows and the course stack running. The
  lock stays on and the sim must hold real time. Target 0.999, measured with
  Gazebo's own sim and real clocks, which read 0.9999 when the sim keeps up.

It also prints the CPU use per process group (100 % = one core) and the
memory in use. Exits with 1 when the real-time factor is below the target.
"""

import argparse
from dataclasses import dataclass
import os
import re
import sys
import time

from mbot_sim_tools.doctor import _gz, memory_gib, usable_cpus

UNLOCKED_RTF = 1000     # target while unlocked. Gazebo ignores 0 through set_physics.


@dataclass(frozen=True)
class Clock:
    """Gazebo's simulation and real (wall) clock in seconds."""

    sim: float
    real: float


@dataclass(frozen=True)
class Scenario:
    """What a scenario checks."""

    unlock: bool
    min_rtf: float
    duration: float
    description: str


SCENARIOS = {
    'headless': Scenario(True, 10.0, 20.0,
                         'sim_bringup with gui:=false camera:=false, real-time lock lifted'),
    'full': Scenario(False, 0.999, 60.0,
                     'camera, Gazebo and RViz windows and the course stack, real-time lock on'),
}

GROUPS = (
    ('gazebo window', ('gz sim -g',)),
    ('gazebo server', ('gz sim',)),
    ('rviz', ('rviz2',)),
    ('sim drivers', ('parameter_bridge', 'mbot_sim_emulators', 'mbot_sim_gazebo/tag_markers',
                     'robot_state_publisher', 'joint_state_publisher')),
    ('course stack', ('slam_toolbox', 'nav2_', 'mbot_navigation', 'apriltag_ros', 'image_proc',
                      'amcl', 'map_server', 'lifecycle_manager')),
)


def _duration(block):
    """Seconds of a gz.msgs.Time block. Fields that are zero are left out of the text."""
    sec = re.search(r'(?<!n)sec:\s*(-?\d+)', block)
    nsec = re.search(r'nsec:\s*(-?\d+)', block)
    return (int(sec.group(1)) if sec else 0) + (int(nsec.group(1)) if nsec else 0) * 1e-9


def _block(text, name):
    m = re.search(name + r'\s*\{([^}]*)\}', text)
    return m.group(1) if m else None


def parse_clock(text):
    """Return the Clock of a world statistics message, or None."""
    sim, real = _block(text, 'sim_time'), _block(text, 'real_time')
    if sim is None or real is None:
        return None
    return Clock(sim=_duration(sim), real=_duration(real))


def parse_step(text):
    """Return the physics step in seconds of a world statistics message, or None."""
    step = _block(text, 'step_size')
    return None if step is None else _duration(step)


def rtf_between(a, b):
    """Real-time factor between two Clock samples, or None when no real time passed."""
    real = b.real - a.real
    if real <= 0:
        return None
    return (b.sim - a.sim) / real


def proc_ticks(stat_line):
    """User plus system CPU ticks from a /proc/<pid>/stat line."""
    fields = stat_line[stat_line.rfind(')') + 2:].split()
    return int(fields[11]) + int(fields[12])


def snapshot():
    """Return {pid: (cpu ticks, command line)} for every process in /proc."""
    out = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open(f'/proc/{pid}/stat') as f:
                ticks = proc_ticks(f.read())
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace').strip()
        except (OSError, IndexError, ValueError):
            continue
        out[pid] = (ticks, cmd)
    return out


def cpu_usage(before, after, seconds, hz):
    """Return [(percent of one core, pid, command)] for processes alive in both snapshots."""
    rows = []
    for pid, (ticks, cmd) in after.items():
        if pid in before and ticks > before[pid][0]:
            rows.append((100.0 * (ticks - before[pid][0]) / hz / seconds, pid, cmd))
    return sorted(rows, reverse=True)


def group_of(cmd):
    """Name the part of the system a command line belongs to."""
    for group, needles in GROUPS:
        if any(n in cmd for n in needles):
            return group
    return 'other'


def summarize_groups(rows):
    """Return [(group, percent)] summed over cpu_usage rows, largest first."""
    totals = {}
    for pct, _pid, cmd in rows:
        group = group_of(cmd)
        totals[group] = totals.get(group, 0.0) + pct
    return sorted(totals.items(), key=lambda kv: kv[1], reverse=True)


def physics_request(step, rtf):
    """Text of a gz.msgs.Physics request for /world/<w>/set_physics."""
    return f'max_step_size: {step:g} real_time_factor: {rtf:g}'


def rss_gib(pids):
    """Resident memory of the given processes in GiB."""
    page = os.sysconf('SC_PAGE_SIZE')
    total = 0
    for pid in pids:
        try:
            with open(f'/proc/{pid}/statm') as f:
                total += int(f.read().split()[1]) * page
        except (OSError, IndexError, ValueError):
            continue
    return total / 1024 ** 3


def find_world(timeout):
    worlds = re.findall(r'^/world/([^/\s]+)/stats$', _gz(['topic', '-l'], timeout), re.M)
    return worlds[0] if worlds else None


def read_stats(world, timeout):
    return _gz(['topic', '-e', '-t', f'/world/{world}/stats', '-n', '1'], timeout)


def set_physics(world, step, rtf, timeout=5.0):
    out = _gz(['service', '-s', f'/world/{world}/set_physics', '--reqtype', 'gz.msgs.Physics',
               '--reptype', 'gz.msgs.Boolean', '--timeout', '3000',
               '--req', physics_request(step, rtf)], timeout)
    return 'data: true' in out


def measure(world, duration, timeout):
    """Return (real-time factor, cpu rows) over `duration` seconds."""
    c0 = parse_clock(read_stats(world, timeout))
    p0, t0 = snapshot(), time.monotonic()
    time.sleep(duration)
    c1 = parse_clock(read_stats(world, timeout))
    p1, t1 = snapshot(), time.monotonic()
    rtf = rtf_between(c0, c1) if c0 and c1 else None
    return rtf, cpu_usage(p0, p1, t1 - t0, os.sysconf('SC_CLK_TCK')), p1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('scenario', choices=sorted(SCENARIOS))
    parser.add_argument('--duration', type=float, help='seconds to measure')
    parser.add_argument('--min-rtf', type=float, help='target real-time factor')
    lock = parser.add_mutually_exclusive_group()
    lock.add_argument('--unlock', dest='unlock', action='store_true', default=None,
                      help='lift the real-time lock while measuring')
    lock.add_argument('--locked', dest='unlock', action='store_false',
                      help='keep the real-time lock')
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parser.parse_args(argv)
    scenario = SCENARIOS[args.scenario]
    unlock = scenario.unlock if args.unlock is None else args.unlock
    min_rtf = scenario.min_rtf if args.min_rtf is None else args.min_rtf
    duration = scenario.duration if args.duration is None else args.duration

    world = find_world(args.timeout)
    if world is None:
        print('No Gazebo world found. Start the sim first, in this container.')
        return 1
    step = parse_step(read_stats(world, args.timeout)) or 0.001
    print(f'{args.scenario}: {scenario.description}')
    total_gib, _available = memory_gib()
    print(f'world {world}, physics step {step * 1000:g} ms, {usable_cpus()} CPUs, '
          f'{total_gib:.1f} GiB memory')
    if unlock and not set_physics(world, step, UNLOCKED_RTF):
        print('Could not lift the real-time lock (set_physics failed).')
        return 1
    try:
        if unlock:
            time.sleep(3.0)
        rtf, rows, procs = measure(world, duration, args.timeout)
    finally:
        if unlock:
            set_physics(world, step, 1.0)
    if rtf is None:
        print('No Gazebo statistics received.')
        return 1

    print(f'\nCPU over {duration:g} s (100 % = one core)')
    for group, pct in summarize_groups(rows):
        print(f'  {pct:6.1f} %  {group}')
    print(f'  {sum(r[0] for r in rows):6.1f} %  total')
    print('Busiest processes')
    for pct, _pid, cmd in rows[:8]:
        print(f'  {pct:6.1f} %  {cmd[:100]}')
    print(f'Memory in use by all processes: {rss_gib(procs):.1f} GiB')
    ok = rtf >= min_rtf
    lock_text = 'unlocked' if unlock else 'locked'
    print(f'\nReal-time factor ({lock_text}) {rtf:.4f}, target {min_rtf:g}: '
          f'{"PASS" if ok else "FAIL"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
