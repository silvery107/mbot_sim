"""Docstring style of the package's Python files (ament_pep257, as in mbot_sim_tools)."""

from pathlib import Path

from ament_pep257.main import main
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257():
    rc = main(argv=[str(PACKAGE_ROOT / d) for d in ('mbot_sim_gazebo', 'launch', 'test')])
    assert rc == 0, 'Found code style errors / warnings'
