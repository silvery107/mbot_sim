"""
Integration tests on the real-robot bags of mbot_ros_labs.

Skipped when rosbag2_py or the bags are not available. Set MBOT_ROSBAGS_DIR to
the mbot_rosbags directory when mbot_ros_labs is not next to mbot_sim.
"""

import os
from pathlib import Path

from mbot_sim_tools import contract, extract_contract
import pytest

pytest.importorskip('rosbag2_py')

CONTRACT = Path(__file__).resolve().parents[1] / 'contract' / 'maze1_contract.yaml'
BAGS = Path(os.environ.get(
    'MBOT_ROSBAGS_DIR',
    Path(__file__).resolve().parents[3] / 'mbot_ros_labs' / 'mbot_rosbags'))


def _bag(name):
    path = BAGS / name
    if not path.is_dir():
        pytest.skip(f'{path} not found')
    return path


def test_committed_contract_is_up_to_date(tmp_path):
    out = tmp_path / 'maze1_contract.yaml'
    assert extract_contract.main([str(_bag('maze1')), '-o', str(out)]) == 0
    assert out.read_text() == CONTRACT.read_text()


@pytest.mark.parametrize('name', ['maze1', 'slam_test'])
def test_real_robot_bags_pass(name, capsys):
    assert contract.main(['--contract', str(CONTRACT), '--bag', str(_bag(name))]) == 0
    assert 'CONTRACT PASS' in capsys.readouterr().out
