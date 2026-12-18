"""
Repository consistency: docs against compose.yaml, licenses, no machine paths.

These read the whole repository, so they skip when the package is tested
outside a checkout of mbot_sim.
"""

from pathlib import Path
import re
import xml.etree.ElementTree as ET

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
PACKAGES = ('mbot_sim_gazebo', 'mbot_sim_emulators', 'mbot_sim_tools')
TEXT_SUFFIXES = {'.md', '.py', '.yaml', '.yml', '.xml', '.txt', '.cfg', '.json', '.sh', '.rviz',
                 '.in', '.cpp', '.hpp'}
SKIP_DIRS = {'.git', 'build', 'install', 'log', '__pycache__'}
HOME_DIR = '/' + 'home' + '/'      # built here so this file does not match itself
COMMAND = re.compile(r'docker compose((?: +[^\s`|;&]+)+)')
SERVICE_SUBCOMMANDS = {'up', 'build', 'down', 'stop', 'start', 'restart', 'logs', 'ps', 'pull',
                       'rm', 'create'}
ONE_SERVICE_SUBCOMMANDS = {'exec', 'run'}
OPTIONS_WITH_VALUE = {'--profile', '-f', '--file', '-p', '--project-name', '--env-file', '-u',
                      '--user', '-e', '--env', '-w', '--workdir', '--name'}

pytestmark = pytest.mark.skipif(not (REPO / 'docker' / 'compose.yaml').is_file(),
                                reason='not run from a checkout of mbot_sim')


def text_files():
    """Text files of the repository, except this test (it names what it looks for)."""
    for path in REPO.rglob('*'):
        if path.is_file() and path.suffix in TEXT_SUFFIXES and \
                not SKIP_DIRS & set(path.relative_to(REPO).parts) and \
                path != Path(__file__).resolve():
            yield path


def doc_files():
    return sorted([*REPO.glob('*.md'), *(REPO / 'docs').glob('*.md'),
                   REPO / 'docker' / 'compose.yaml'])


def compose():
    return yaml.safe_load((REPO / 'docker' / 'compose.yaml').read_text())['services']


def parse_command(args):
    """Return (profiles, services) named by the arguments of one `docker compose` command."""
    tokens = [t.strip('.,)') for t in args.split()]
    profiles, services, i = [], [], 0
    while i < len(tokens) and tokens[i].startswith('-'):
        if tokens[i] == '--profile' and i + 1 < len(tokens):
            profiles.append(tokens[i + 1])
        i += 2 if tokens[i] in OPTIONS_WITH_VALUE else 1
    if i == len(tokens):
        return profiles, services
    sub, rest, j = tokens[i], tokens[i + 1:], 0
    if sub in SERVICE_SUBCOMMANDS:
        services = [t for t in rest if re.fullmatch(r'[a-z][a-z0-9-]*', t)]
    elif sub in ONE_SERVICE_SUBCOMMANDS:
        while j < len(rest) and rest[j].startswith('-'):
            j += 2 if rest[j] in OPTIONS_WITH_VALUE else 1
        services = rest[j:j + 1]
    return profiles, services


def test_parse_command():
    assert parse_command(' --profile x11 up -d sim-x11') == (['x11'], ['sim-x11'])
    assert parse_command(' exec -u root sim bash') == ([], ['sim'])
    assert parse_command(' --profile vnc build vnc,') == (['vnc'], ['vnc'])
    assert parse_command(' down') == ([], [])


def test_docs_name_only_existing_services_and_profiles():
    services = compose()
    profiles = {p for s in services.values() for p in s.get('profiles', [])}
    wrong = []
    for path in doc_files():
        for line_no, line in enumerate(path.read_text().splitlines(), 1):
            for match in COMMAND.finditer(line):
                named_profiles, named_services = parse_command(match.group(1))
                wrong += [f'{path.relative_to(REPO)}:{line_no}: profile {p}'
                          for p in named_profiles if p not in profiles]
                wrong += [f'{path.relative_to(REPO)}:{line_no}: service {s}'
                          for s in named_services if s not in services]
    assert not wrong, '\n'.join(wrong)


def test_removed_services_are_gone():
    """sim-gpu (headless GPU) and gui (windows for sim) are replaced by sim-gpu-x11 and sim-x11."""
    assert not {'sim-gpu', 'gui'} & set(compose())
    current = [p for p in text_files() if p.name != 'CHANGELOG.md']   # history may name them
    mentions = [f'{p.relative_to(REPO)}:{n}'
                for p in current for n, line in enumerate(p.read_text().splitlines(), 1)
                if re.search(r'sim-gpu(?!-x11)|--profile gui\b|profile gui\b', line)]
    assert not mentions, '\n'.join(mentions)


def test_mit_license_everywhere():
    assert (REPO / 'LICENSE').read_text().startswith('MIT License')
    for package in PACKAGES:
        root = ET.parse(REPO / package / 'package.xml').getroot()
        assert root.find('license').text == 'MIT', package
    assert "license='MIT'" in (REPO / 'mbot_sim_tools' / 'setup.py').read_text()


def test_no_machine_specific_paths():
    found = [f'{p.relative_to(REPO)}:{n}'
             for p in text_files() for n, line in enumerate(p.read_text().splitlines(), 1)
             if HOME_DIR in line]
    assert not found, '\n'.join(found)
