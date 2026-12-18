"""Code style of the package's Python files (ament_flake8, as in mbot_sim_tools)."""

from pathlib import Path

from ament_flake8.main import main_with_errors
import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
# ament_cmake_pytest runs from the build directory, so name the sources. The
# scripts have no .py suffix and flake8 only checks files it is given.
SOURCES = ['mbot_sim_gazebo', 'launch', 'test', 'scripts/make_world', 'scripts/make_sim_urdf',
           'scripts/tag_markers']


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    rc, errors = main_with_errors(argv=[str(PACKAGE_ROOT / s) for s in SOURCES])
    assert rc == 0, f'Found {len(errors)} code style errors / warnings:\n' + '\n'.join(errors)
