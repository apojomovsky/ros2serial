# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release version is written into every file that carries it, or the cut fails."""

import importlib.util
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'set_version.py'

_spec = importlib.util.spec_from_file_location('set_version', SCRIPT)
assert _spec and _spec.loader
set_version_module = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(set_version_module)


def tree(tmp_path: Path) -> Path:
    root = tmp_path / 'repo'
    (root / 'core').mkdir(parents=True)
    (root / 'cpp').mkdir(parents=True)
    (root / 'ports' / 'arduino').mkdir(parents=True)
    (root / 'gen' / 'r2s_gen').mkdir(parents=True)
    (root / 'bridge' / 'r2s_bridge').mkdir(parents=True)
    (root / 'bridge' / 'r2s_bridge_tests').mkdir(parents=True)
    (root / 'ros2serial').mkdir(parents=True)
    (root / 'VERSION').write_text('0.1.0\n')
    (root / 'gen' / 'r2s_gen' / 'version.py').write_text(
        "__version__ = '0.1.0'\nPROTOCOL_VERSION = 1\n"
    )
    (root / 'core' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_core</name>\n  <version>0.1.0</version>\n</package>\n'
    )
    (root / 'cpp' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_cpp</name>\n  <version>0.1.0</version>\n</package>\n'
    )
    arduino_manifest = root / 'ports' / 'arduino' / 'package.xml'
    arduino_manifest.write_text(
        '<package format="3">\n  <name>r2s_arduino</name>\n'
        '  <version>0.1.0</version>\n</package>\n'
    )
    (root / 'gen' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_gen</name>\n  <version>0.1.0</version>\n</package>\n'
    )
    (root / 'rosidl' / 'r2s_rosidl').mkdir(parents=True)
    (root / 'rosidl' / 'r2s_rosidl' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_rosidl</name>\n  <version>0.1.0</version>\n</package>\n'
    )
    (root / 'bridge' / 'r2s_bridge' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_bridge</name>\n  <version>0.1.0</version>\n</package>\n'
    )
    (root / 'bridge' / 'r2s_bridge_tests' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_bridge_tests</name>\n  '
        '<version>0.1.0</version>\n</package>\n'
    )
    (root / 'ros2serial' / 'package.xml').write_text(
        '<package format="3">\n  <name>ros2serial</name>\n  <version>0.1.0</version>\n</package>\n'
    )
    return root


# Packages the release never ships keep their own version, so the cut must
# name each one instead of bumping it.
NEVER_SHIPPED = {
    Path('benchmark') / 'bridge' / 'bench_pkg' / 'package.xml',
}


def bumped_manifests() -> set[Path]:
    """Every manifest scripts/set_version.py writes, relative to the tree."""
    return {
        value
        for name, value in vars(set_version_module).items()
        if name.endswith('_MANIFEST') and isinstance(value, Path)
    }


# Whole-workspace and README builds copy every manifest into build/ and
# install/, so a raw walk would mistake ament installs for tree packages.
# The guard counts tracked manifests instead, the same set the release cut
# bumps; outside a checkout it skips the colcon output directories.
GENERATED_DIRS = ('build', 'install', 'log')


def tree_manifests() -> set[Path]:
    """Every tracked package.xml in the tree, relative to it."""
    try:
        listing = subprocess.run(
            ['git', '-C', str(ROOT), 'ls-files', '-z'],
            capture_output=True,
            text=True,
            check=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError):
        return {
            path.relative_to(ROOT)
            for path in ROOT.rglob('package.xml')
            if path.is_file()
            and not any(part in GENERATED_DIRS for part in path.relative_to(ROOT).parts[:-1])
        }
    return {Path(entry) for entry in listing.split('\0') if entry.endswith('package.xml')}


def test_every_tree_package_is_bumped_or_declared_never_shipped():
    manifests = tree_manifests()
    assert manifests, 'the tree holds no package.xml at all'
    assert sorted(manifests - bumped_manifests() - NEVER_SHIPPED) == []


def set_version(root: Path, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args, str(root)], capture_output=True, text=True
    )


def test_every_carrier_gets_the_version(tmp_path):
    root = tree(tmp_path)
    result = set_version(root, '0.2.0')
    assert result.returncode == 0, result.stderr
    assert (root / 'VERSION').read_text() == '0.2.0\n'
    assert "__version__ = '0.2.0'" in (root / 'gen' / 'r2s_gen' / 'version.py').read_text()
    assert '<version>0.2.0</version>' in (root / 'core' / 'package.xml').read_text()
    assert '<version>0.2.0</version>' in (root / 'cpp' / 'package.xml').read_text()
    arduino_manifest = root / 'ports' / 'arduino' / 'package.xml'
    assert '<version>0.2.0</version>' in arduino_manifest.read_text()
    assert '<version>0.2.0</version>' in (root / 'gen' / 'package.xml').read_text()
    assert (
        '<version>0.2.0</version>' in (root / 'rosidl' / 'r2s_rosidl' / 'package.xml').read_text()
    )
    assert (
        '<version>0.2.0</version>' in (root / 'bridge' / 'r2s_bridge' / 'package.xml').read_text()
    )
    assert (
        '<version>0.2.0</version>'
        in (root / 'bridge' / 'r2s_bridge_tests' / 'package.xml').read_text()
    )
    assert '<version>0.2.0</version>' in (root / 'ros2serial' / 'package.xml').read_text()


def test_the_protocol_version_is_left_alone(tmp_path):
    root = tree(tmp_path)
    assert set_version(root, '0.2.0').returncode == 0
    assert 'PROTOCOL_VERSION = 1' in (root / 'gen' / 'r2s_gen' / 'version.py').read_text()


def test_a_version_that_is_not_semver_is_refused(tmp_path):
    root = tree(tmp_path)
    for version in ('1.2', 'v1.2.3', '1.2.3-rc1', '01.2.3', '1\u0662.2.3', '1.2.3\u0664'):
        result = set_version(root, version)
        assert result.returncode == 2 and 'not a version' in result.stderr, version
    assert (root / 'VERSION').read_text() == '0.1.0\n'


def test_a_file_without_exactly_one_place_to_write_is_reported_and_changes_nothing(tmp_path):
    root = tree(tmp_path)
    (root / 'gen' / 'package.xml').write_text(
        '<package format="3">\n  <name>r2s_gen</name>\n</package>\n'
    )
    result = set_version(root, '0.2.0')
    assert result.returncode != 0 and 'no single place' in result.stderr
    assert (root / 'VERSION').read_text() == '0.1.0\n'
    assert "__version__ = '0.1.0'" in (root / 'gen' / 'r2s_gen' / 'version.py').read_text()


def test_two_places_to_write_are_reported(tmp_path):
    root = tree(tmp_path)
    manifest = root / 'gen' / 'package.xml'
    text = manifest.read_text()
    manifest.write_text(text.replace('</package>', '  <version>0.1.0</version>\n</package>'))
    result = set_version(root, '0.2.0')
    assert result.returncode != 0 and 'no single place' in result.stderr
    assert (root / 'VERSION').read_text() == '0.1.0\n'


@pytest.mark.skipif(os.geteuid() == 0, reason='root ignores file write permissions')
def test_a_write_failure_leaves_every_carrier_alone(tmp_path):
    root = tree(tmp_path)
    package = root / 'gen' / 'r2s_gen'
    package.chmod(0o555)
    try:
        result = set_version(root, '0.2.0')
    finally:
        package.chmod(0o755)
    assert result.returncode != 0
    assert (root / 'VERSION').read_text() == '0.1.0\n'
    assert "__version__ = '0.1.0'" in (root / 'gen' / 'r2s_gen' / 'version.py').read_text()
    assert '<version>0.1.0</version>' in (root / 'gen' / 'package.xml').read_text()
    assert not list(root.rglob('*.tmp'))


def test_a_replace_failure_puts_back_the_carriers_already_replaced(tmp_path, monkeypatch):
    root = tree(tmp_path)
    real_replace = os.replace
    calls = 0

    def failing_replace(source, target):
        nonlocal calls
        calls += 1
        if calls == 2:
            raise OSError('disk full')
        real_replace(source, target)

    monkeypatch.setattr(set_version_module.os, 'replace', failing_replace)
    with pytest.raises(OSError, match='disk full'):
        set_version_module.set_version(root, '0.2.0')
    assert (root / 'VERSION').read_text() == '0.1.0\n'
    assert "__version__ = '0.1.0'" in (root / 'gen' / 'r2s_gen' / 'version.py').read_text()
    assert '<version>0.1.0</version>' in (root / 'gen' / 'package.xml').read_text()
    assert not list(root.rglob('*.tmp'))
