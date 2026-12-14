# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The colcon workspace shape: every discovered directory is a ROS package.

The repository root is one colcon workspace root, so a whole-workspace
`colcon build` (the ROS build farm, or a user building the checkout) must
see only ROS packages. Standalone CMake trees (the nightly mutation
harness, the example firmware, the posix virtual MCU) are not packages and
carry a `COLCON_IGNORE` marker instead, and keep building through their own
entry points. This mirrors colcon's discovery: a directory holding a
`COLCON_IGNORE` marker prunes its subtree, a directory holding a package
marker (`package.xml`, `CMakeLists.txt`, `setup.py`) reports as one package
without recursing, and hidden directories never report.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Standalone CMake trees that colcon must skip, with the entry point that
# still builds each one: the marker must never remove them from CI.
IGNORED_TREES = {
    'examples/cmake_minimal': 'scripts/build-examples.sh',
    'mutation/bridge': 'scripts/run-mutation.sh',
    'mutation/cpp': 'scripts/run-mutation.sh',
    'ports/posix': 'ports/posix/run.sh',
}

PACKAGE_MARKERS = ('package.xml', 'CMakeLists.txt', 'setup.py')


def discovered_packages(root=ROOT):
    """Directories `colcon list` reports for a workspace rooted at `root`."""
    found = []
    stack = [root]
    while stack:
        directory = stack.pop()
        if (directory / 'COLCON_IGNORE').is_file():
            continue
        if any((directory / marker).is_file() for marker in PACKAGE_MARKERS):
            found.append(directory)
            continue
        for child in sorted(directory.iterdir()):
            if child.is_dir() and not child.name.startswith('.'):
                stack.append(child)
    return sorted(found)


def test_every_discovered_directory_is_a_ros_package():
    offenders = [
        path.relative_to(ROOT).as_posix()
        for path in discovered_packages()
        if not (path / 'package.xml').is_file()
    ]
    assert not offenders, (
        f'colcon would build these non-ROS directories as packages: {offenders}; '
        'give each a COLCON_IGNORE marker or a package.xml manifest'
    )


def test_standalone_cmake_trees_carry_colcon_ignore():
    for tree in IGNORED_TREES:
        assert (ROOT / tree / 'COLCON_IGNORE').is_file(), (
            f'{tree} is a standalone CMake tree, so it must carry COLCON_IGNORE'
        )


def test_ignored_trees_keep_their_own_entry_points():
    for tree, entry in IGNORED_TREES.items():
        entry_path = ROOT / entry
        assert entry_path.is_file(), f'{tree} keeps building through {entry}'
        text = entry_path.read_text(encoding='utf-8')
        if entry.startswith(tree + '/'):
            assert 'cmake -S' in text, f'{entry} must still configure {tree}'
            continue
        assert tree in text, f'{entry} must still build {tree}'
