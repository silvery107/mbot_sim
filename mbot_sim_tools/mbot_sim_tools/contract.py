"""
Check the robot-facing interface against the reference contract.

    ros2 run mbot_sim_tools mbot_sim_contract                # live, 10 s
    ros2 run mbot_sim_tools mbot_sim_contract --bag <bag>    # a recorded bag

Prints a PASS/FAIL table and exits with 1 when any check fails.
"""

import argparse
from pathlib import Path
import sys

from mbot_sim_tools.checks import check_recording, format_table, passed
import yaml

PACKAGE = 'mbot_sim_tools'
DEFAULT_CONTRACT = 'maze1_contract.yaml'


def default_contract_path():
    """Return the installed contract, or the one in the source tree."""
    try:
        from ament_index_python.packages import (get_package_share_directory,
                                                 PackageNotFoundError)
        try:
            return Path(get_package_share_directory(PACKAGE)) / 'contract' / DEFAULT_CONTRACT
        except PackageNotFoundError:
            pass
    except ImportError:
        pass
    return Path(__file__).resolve().parent.parent / 'contract' / DEFAULT_CONTRACT


def load_contract(path=None):
    with open(path or default_contract_path()) as f:
        return yaml.safe_load(f)


def record(contract, bag=None, duration=10.0):
    """Collect the contract topics from a bag, or live for duration seconds."""
    if bag:
        from mbot_sim_tools.bag import load_bag_info, record_bag
        return record_bag(load_bag_info(bag), list(contract['topics']))
    from mbot_sim_tools.live import collect_live
    return collect_live(contract['topics'], duration, 'mbot_sim_contract')


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Check topics, QoS, frames, rates and scan timing against the '
                    'real-robot contract.')
    parser.add_argument('--contract', help='contract YAML (default: the installed maze1 '
                        'contract)')
    parser.add_argument('--duration', type=float, default=10.0,
                        help='live measurement window in seconds (default: 10)')
    parser.add_argument('--bag', help='check a bag (directory or .mcap/.db3 file) instead '
                        'of live topics')
    args = parser.parse_args(argv)

    contract = load_contract(args.contract)
    source = args.bag or f'live topics ({args.duration:g} s)'
    print(f'Checking {source} against {args.contract or default_contract_path()}', flush=True)
    try:
        rec = record(contract, args.bag, args.duration)
    except KeyboardInterrupt:
        print('interrupted', file=sys.stderr)
        return 130
    checks = check_recording(contract, rec)
    print(format_table(checks))
    return 0 if passed(checks) else 1


if __name__ == '__main__':
    sys.exit(main())
