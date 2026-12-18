"""
Shared fixtures. The tests need numpy and PyYAML, not Gazebo.

The robot tests run xacro on mbot_description's mbot_classic.urdf.xacro. It is
found through MBOT_DESCRIPTION_XACRO, the ament index or a sibling
mbot_ros2_ws checkout, and xacro runs through its Python module, the xacro
command or a sourced /opt/ros/<distro>. Tests that need it skip otherwise.
"""

import glob
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

XACRO_IN_PACKAGE = Path('urdf') / 'mbot_classic.urdf.xacro'


def find_mbot_xacro():
    if os.environ.get('MBOT_DESCRIPTION_XACRO'):
        return Path(os.environ['MBOT_DESCRIPTION_XACRO'])
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('mbot_description')) / XACRO_IN_PACKAGE
    except (ImportError, LookupError):
        pass
    sibling = PACKAGE_ROOT.parents[1] / 'mbot_ros2_ws' / 'mbot_description' / XACRO_IN_PACKAGE
    return sibling if sibling.is_file() else None


def run_xacro(path):
    try:
        import xacro
        return xacro.process_file(str(path)).toxml()
    except ImportError:
        pass
    commands = []
    if shutil.which('xacro'):
        commands.append(['xacro', str(path)])
    for setup in sorted(glob.glob('/opt/ros/*/setup.bash')):
        commands.append(['bash', '-c', f'source {setup} && xacro "$0"', str(path)])
    for command in commands:
        result = subprocess.run(command, capture_output=True, text=True, timeout=60)
        if result.returncode == 0:
            return result.stdout
    return None


def find_check_urdf():
    """Return a check_urdf command line prefix that actually runs, or None."""
    candidates = [shutil.which('check_urdf'), *sorted(glob.glob('/opt/ros/*/bin/check_urdf')),
                  str(Path.home() / '.local' / 'bin' / 'check_urdf')]
    for candidate in dict.fromkeys(c for c in candidates if c and os.access(c, os.X_OK)):
        probe = subprocess.run([candidate], capture_output=True, text=True, timeout=30)
        if 'Traceback' not in probe.stderr and 'not found' not in probe.stderr:
            return [candidate]
    return None


@pytest.fixture(scope='session')
def mbot_urdf():
    """Return the xacro output of mbot_classic.urdf.xacro."""
    path = find_mbot_xacro()
    if path is None or not path.is_file():
        pytest.skip('mbot_classic.urdf.xacro not found (set MBOT_DESCRIPTION_XACRO)')
    urdf = run_xacro(path)
    if urdf is None:
        pytest.skip('xacro is not available')
    return urdf


@pytest.fixture(scope='session')
def check_urdf():
    command = find_check_urdf()
    if command is None:
        pytest.skip('no working check_urdf found')
    return command


@pytest.fixture(scope='session')
def script_env():
    """Environment for running the scripts/ wrappers from the source tree."""
    env = dict(os.environ)
    env['PYTHONPATH'] = os.pathsep.join(filter(None, [str(PACKAGE_ROOT), env.get('PYTHONPATH')]))
    return env
