# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Fail the farm job when our own packages print a known warning.

The OSRF farm finished green while our own packages printed deprecation,
metapackage, CMake and install-target warnings, because nothing failed on
them. `scripts/farm-test.sh` keeps the colcon build output in a log and
runs this scan over it: a warning-pattern line fails only when it names a
path or package of this repository, so the same text from third-party
output never fails the job. A bare pattern line under a colcon package
header attributes to that package, which is how a `CMake Deprecation
Warning` (a relative `CMakeLists.txt` with no package on its line) is
still caught when the package being built is ours.
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

# The four warning kinds the OSRF Rolling dev job printed for our own
# packages: the exact patterns the ticket lists, nothing more.
WARNING_PATTERNS = (
    r'Metapackage .* must buildtool_depend',
    r'CMake Deprecation Warning',
    r'-Wdeprecated-declarations',
    r'Could not run installation step',
)

WARNINGS = [re.compile(pattern) for pattern in WARNING_PATTERNS]

# Colcon attributes each package's output between these headers, so a
# pattern line with no path on it still resolves to the package built.
START = re.compile(r'^Starting >>> (\S+)')
STREAM = re.compile(r'^--- (?:stdout|stderr): (\S+)')
DONE = re.compile(r'^(?:Finished|Failed|Aborted) <<<')

FOREIGN_PATH = re.compile(r'(?:^|[\s"\'(\[=])/[A-Za-z0-9_][A-Za-z0-9_./+~-]*')


def own_package_names(root):
    """Every package name the checkout declares, from its manifests."""
    root = Path(root)
    names = set()
    for manifest in sorted(root.rglob('package.xml')):
        if any(part.startswith('.') for part in manifest.relative_to(root).parts):
            continue
        try:
            name = ET.parse(manifest).getroot().findtext('name')
        except ET.ParseError:
            continue
        if name:
            names.add(name.strip())
    return names


def own_package_dirs(root):
    """Each manifest's checkout-relative directory, for path matching."""
    root = Path(root)
    dirs = set()
    for manifest in sorted(root.rglob('package.xml')):
        if any(part.startswith('.') for part in manifest.relative_to(root).parts):
            continue
        relative = manifest.parent.relative_to(root).as_posix()
        if relative and relative != '.':
            dirs.add(relative)
    return dirs


def _own_line(line, names, dirs, root_str):
    """Strong own evidence: the checkout root, a package name, or a nested dir."""
    if root_str in line:
        return True
    for name in names:
        if re.search(r'\b' + re.escape(name) + r'\b', line):
            return True
    for directory in dirs:
        if '/' in directory and re.search(r'(?:^|/)' + re.escape(directory) + r'/', line):
            return True
    return False


def _bare_dir_line(line, dirs):
    """A checkout-relative path starting with a manifest dir, like core/.

    Words like core or gen also start third-party relative paths, so this
    alone never attributes a line: the caller still requires no absolute
    path outside the checkout.
    """
    return any(
        '/' not in directory and re.search(r'^' + re.escape(directory) + r'/', line)
        for directory in dirs
    )


def _foreign_path(line):
    """Whether an absolute path on the line comes from outside the checkout.

    The caller asks only after _own_line fails, so the line holds no
    checkout path and any absolute path on it is foreign.
    """
    return bool(FOREIGN_PATH.search(line))


def find_own_warnings(log_text, root):
    """Lines of the build log that warn for our own packages."""
    names = own_package_names(root)
    dirs = own_package_dirs(root)
    root_str = Path(root).as_posix().rstrip('/')
    hits = []
    context = None
    for line in log_text.splitlines():
        start = START.match(line)
        if start:
            context = start.group(1)
            continue
        stream = STREAM.match(line)
        if stream:
            context = stream.group(1)
            continue
        if DONE.match(line):
            context = None
            continue
        if not any(pattern.search(line) for pattern in WARNINGS):
            continue
        if _own_line(line, names, dirs, root_str):
            hits.append(line)
        elif not _foreign_path(line) and (_bare_dir_line(line, dirs) or context in names):
            hits.append(line)
    return hits


def scan(paths, root):
    """Print each own-package warning line; count them for the exit code."""
    count = 0
    for path in paths:
        try:
            text = Path(path).read_text(encoding='utf-8', errors='replace')
        except OSError as exc:
            print(f'farm_warnings: cannot read {path}: {exc}', file=sys.stderr)
            return -1
        for line in find_own_warnings(text, root):
            print(line)
            count += 1
    return count


def main(argv=None):
    """Scan one build log; exit 1 on an own-package warning, 2 on misuse."""
    args = list(sys.argv[1:] if argv is None else argv)
    root = Path(__file__).resolve().parent.parent
    while args and args[0] == '--root':
        if len(args) < 2:
            print('farm_warnings: --root needs a directory', file=sys.stderr)
            return 2
        root = Path(args[1])
        args = args[2:]
    if len(args) != 1:
        print('farm_warnings: usage: farm_warnings.py [--root DIR] LOG', file=sys.stderr)
        return 2
    count = scan(args, root)
    if count < 0:
        return 2
    if count:
        print(f'farm_warnings: {count} warning lines from our own packages', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
