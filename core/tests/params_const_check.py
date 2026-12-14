# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Reject a const parameter table at compile time.

Compiles the probe with the build's own compiler under -Werror and passes
only when the compile fails naming the qualifier. Takes the compiler, the
probe source and the core include directory.
"""

import subprocess
import sys


def main() -> int:
    """Compile the probe and judge the refusal."""
    compiler, probe, include = sys.argv[1], sys.argv[2], sys.argv[3]
    proc = subprocess.run(
        [
            compiler,
            '-fsyntax-only',
            '-pedantic',
            '-Wall',
            '-Wextra',
            '-Werror',
            '-DR2S_WITH_PARAMS',
            '-I',
            include,
            probe,
        ],
        capture_output=True,
        text=True,
    )
    if proc.returncode == 0:
        print('the const table compiled; configure must take a writable one')
        return 1
    if 'const' not in proc.stderr:
        print('the probe failed without naming the qualifier:')
        print(proc.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
