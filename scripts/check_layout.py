#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Check the repository skeleton: required paths, the rulebook links, no stray proposals.

Exits 1 with one line per problem. Run from anywhere: paths resolve from the
repository root (this file's parent directory).
"""

import os
import re
import subprocess
import sys
from pathlib import Path

REQUIRED_DIRS = [
    'spec/vectors/crc',
    'spec/vectors/rcobs',
    'spec/vectors/varint',
    'spec/vectors/frames',
    'spec/vectors/messages',
    'spec/vectors/session',
    'spec/vectors/time',
    'ros2serial',
    'core/include/r2s',
    'core/src',
    'core/tests',
    'core/fuzz',
    'cpp',
    'gen/r2s_gen',
    'rosidl/r2s_rosidl',
    'gen/tests',
    'bridge/r2s_bridge',
    'bridge/r2s_bridge_tests',
    'ports/posix',
    'ports/arduino',
    'ports/avr',
    'ports/ch32v',
    'ports/stm32',
    'ports/rp2040',
    'ports/common',
    'ports/template',
    'ports/epic-hal',
    'examples',
    'tests/e2e',
    'tests/harness',
    'tools',
    'scripts',
    'ci',
    '.github/workflows',
    '.githooks',
]
REQUIRED_FILES = [
    'LICENSE',
    'README.md',
    'SECURITY.md',
    'AGENTS.md',
    'CLAUDE.md',
    'CONTRIBUTING.md',
    '.gitignore',
    'docs/00-design.md',
    'docs/01-testing.md',
    'docs/security.md',
]
GITIGNORED = ['scratch/', '.worktrees/']
# The alias is a link, so a copy cannot drift from the rulebook it stands for.
RULEBOOK_ALIAS = 'CLAUDE.md'
RULEBOOK = 'AGENTS.md'
# common/ stages shared sources into firmware builds instead of being a
# port, so the host-test check below skips it too.
PORTS_SHARED = 'ports/common'
PORT_BUILD_SCRIPTS = ('build.sh', 'run.sh')
PORT_CONTRACT_SYMBOLS = ('r2s_port_read', 'r2s_port_tick')
# An interrupt-fed port carries no r2s_port_read: the core provides it from
# the ring, and the port feeds the ring from its receive interrupt.
PORT_RING_SYMBOLS = ('r2s_rx_push', 'r2s_port_tick')
PORT_SOURCE_SUFFIXES = ('.c', '.h', '.cpp', '.hpp')


def tracked_files(root: Path) -> set[str]:
    """Repository-relative paths of the tracked files, from the checkout's index.

    Outside a checkout there is no index, and the files present are the whole
    content, so all of them count and the rule stays meaningful in a tarball and
    in a test's throwaway tree.
    """
    try:
        listing = subprocess.run(
            ['git', '-C', str(root), 'ls-files', '-z'],
            capture_output=True,
            text=True,
            check=True,
        ).stdout
    except (OSError, subprocess.CalledProcessError):
        return {
            p.relative_to(root).as_posix()
            for p in root.rglob('*')
            if p.is_file() and '.git' not in p.parts
        }
    return {p for p in listing.split('\0') if p}


def gitkeep_problems(root: Path) -> list[str]:
    """A .gitkeep earns its place only while its directory tracks nothing else."""
    files = tracked_files(root)
    problems = []
    for path in sorted(p for p in files if p.rsplit('/', 1)[-1] == '.gitkeep'):
        directory = path.rsplit('/', 1)[0] if '/' in path else ''
        if any(
            other != path and (not directory or other.startswith(directory + '/'))
            for other in files
        ):
            problems.append(f'.gitkeep in a non-empty directory: {path}')
    return problems


def is_port_placeholder(port: Path) -> bool:
    """A directory holding only a .gitkeep is a future port, not a port yet."""
    files = [p for p in port.rglob('*') if p.is_file()]
    return bool(files) and all(p.name == '.gitkeep' for p in files)


def port_has_implementation(port: Path) -> bool:
    """One port source outside tests/ names both contract symbols. Tests
    name them too, and so does the template build script that checks for
    them, so neither counts as the implementation. A port with
    R2S_WITH_RX_RING has no r2s_port_read to name; pushing to the ring
    from its interrupt counts instead."""
    for path in sorted(port.rglob('*')):
        if not path.is_file() or path.suffix not in PORT_SOURCE_SUFFIXES:
            continue
        if 'tests' in path.relative_to(port).parts:
            continue
        try:
            text = path.read_text()
        except (OSError, UnicodeDecodeError):
            continue
        if all(symbol in text for symbol in PORT_CONTRACT_SYMBOLS):
            return True
        if all(symbol in text for symbol in PORT_RING_SYMBOLS):
            return True
    return False


def port_problems(root: Path) -> list[str]:
    """Each port proves its build script, its host test and its source."""
    problems = []
    ports = root / 'ports'
    if not ports.is_dir():
        return problems
    for port in sorted(p for p in ports.iterdir() if p.is_dir()):
        name = f'ports/{port.name}'
        if name == PORTS_SHARED or is_port_placeholder(port):
            continue
        if not any((port / script).is_file() for script in PORT_BUILD_SCRIPTS):
            problems.append(f'{name} has no build script (build.sh or run.sh)')
        if not ((port / 'run.sh').is_file() or (port / 'tests').is_dir()):
            problems.append(f'{name} has no host test (run.sh or tests/)')
        if not port_has_implementation(port):
            problems.append(
                f'{name} has no implementation (a source naming r2s_port_read and '
                'r2s_port_tick, or r2s_rx_push and r2s_port_tick)'
            )
    return problems


# A released ROS package builds from its own directory: bloom hands the
# release build only that package's directory, so a build input naming a
# sibling tree fails there or ships an incomplete artifact (#736). The bridge
# links the installed r2s_core framing library instead of compiling the
# core's sources, and gen/setup.py stages nothing from outside gen/.
# Test-only fallbacks with an existence guard (spec vectors, the e2e
# framework) stay out of this rule: they never reach a release artifact.
SELF_CONTAINED = (
    # The bridge must not name the core checkout; find_package(r2s_core)
    # provides the framing library. Spec vector paths stay allowed: they are
    # test data behind an existence guard, not build inputs.
    (
        'bridge/r2s_bridge/CMakeLists.txt',
        ('..',),
        'spec/vectors',
        'names the checkout; link the installed r2s_core package instead',
    ),
    # The generator package must stage nothing from outside its directory;
    # the firmware trees arrive through the installed shares at run time.
    ('gen/setup.py', ('..', 'HERE.parent'), None, 'stages files from outside its directory'),
)


def _code_lines(path: Path) -> list[str]:
    """The file's lines without comments, so an explanation cannot trip the rule."""
    lines = []
    for line in path.read_text().splitlines():
        stripped = line.strip()
        if stripped.startswith('#'):
            continue
        lines.append(line.split('#', 1)[0])
    return lines


def self_contained_problems(root: Path) -> list[str]:
    """A release build input that names a sibling tree instead of an install."""
    problems = []
    for rel, forbidden, permitted, message in SELF_CONTAINED:
        path = root / rel
        if not path.is_file():
            continue
        for line in _code_lines(path):
            if not any(marker in line for marker in forbidden):
                continue
            if permitted is not None and permitted in line:
                continue
            problems.append(f'{rel} {message}')
            break
    return problems


def check(root: Path) -> list[str]:  # noqa: C901
    problems = []
    for d in REQUIRED_DIRS:
        if not (root / d).is_dir():
            problems.append(f'missing directory: {d}')
    for f in REQUIRED_FILES:
        if not (root / f).is_file():
            problems.append(f'missing file: {f}')
    alias = root / RULEBOOK_ALIAS
    if alias.is_symlink():
        # realpath and not resolve: a link that points at itself is a loop
        # that resolve raises on, and the gate must report it, not crash.
        if os.path.realpath(alias) != os.path.realpath(root / RULEBOOK):
            problems.append(f'{RULEBOOK_ALIAS} is not a symlink to {RULEBOOK}')
    elif alias.exists():
        problems.append(f'{RULEBOOK_ALIAS} is not a symlink to {RULEBOOK}')
    agents = root / 'AGENTS.md'
    if agents.is_file() and 'docs/00-design.md' not in agents.read_text():
        problems.append('AGENTS.md does not link docs/00-design.md')
    contributing = root / 'CONTRIBUTING.md'
    if contributing.is_file() and 'AGENTS.md' not in contributing.read_text():
        problems.append('CONTRIBUTING.md does not defer to AGENTS.md')
    lic = root / 'LICENSE'
    if lic.is_file() and not lic.read_text().startswith('MIT License'):
        problems.append('LICENSE is not the MIT license')
    readme = root / 'README.md'
    if readme.is_file():
        readme_text = readme.read_text()
        if 'SECURITY.md' not in readme_text:
            problems.append('README.md does not link SECURITY.md')
        if 'docs/security.md' not in readme_text:
            problems.append('README.md does not link docs/security.md')
    policy = root / 'SECURITY.md'
    if policy.is_file() and 'docs/security.md' not in policy.read_text():
        problems.append('SECURITY.md does not link docs/security.md')
    quality = root / 'QUALITY_DECLARATION.md'
    if quality.is_file():
        text = quality.read_text()
        if 'SECURITY.md' not in text:
            problems.append('QUALITY_DECLARATION.md does not point at SECURITY.md')
        if 'issue tracker' in text:
            problems.append('QUALITY_DECLARATION.md still sends reporters to the issue tracker')
    ignore = root / '.gitignore'
    if ignore.is_file():
        lines = ignore.read_text().splitlines()
        for pattern in GITIGNORED:
            if pattern not in lines:
                problems.append(f'.gitignore does not ignore {pattern}')
    problems.extend(gitkeep_problems(root))
    problems.extend(port_problems(root))
    problems.extend(self_contained_problems(root))
    for p in sorted(root.glob('*.md')):
        if re.fullmatch(r'proposal-v\d+\.md|engineering-practices\.md', p.name):
            problems.append(f'superseded document still at the root: {p.name}')
    return problems


def main() -> int:
    root = Path(__file__).resolve().parent.parent
    problems = check(root)
    for p in problems:
        print(p)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
