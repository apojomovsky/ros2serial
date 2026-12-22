# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Warn when R2S_MAX_FRAME leaves the CRC-16 detection envelope.

Compiles the probe with the build's own compiler under -fsyntax-only, once
at the envelope edge and once past it. Passes only when the edge build stays
silent and the past-envelope build still succeeds while warning about the
envelope. Takes the compiler, the probe source and the core include
directory.
"""

import subprocess
import sys

ENVELOPE = 4094
MARKER = 'detection envelope'


def _compile(compiler: str, probe: str, include: str, max_frame: int):
    """Syntax-check the probe under one R2S_MAX_FRAME value."""
    return subprocess.run(
        [
            compiler,
            '-fsyntax-only',
            '-Wall',
            f'-DR2S_MAX_FRAME={max_frame}',
            '-I',
            include,
            probe,
        ],
        capture_output=True,
        text=True,
    )


def main() -> int:
    """Compile the probe on both sides of the envelope and judge the warning."""
    compiler, probe, include = sys.argv[1], sys.argv[2], sys.argv[3]
    edge = _compile(compiler, probe, include, ENVELOPE)
    if edge.returncode != 0:
        print(f'a frame of {ENVELOPE} bytes must build cleanly:')
        print(edge.stderr)
        return 1
    if MARKER in edge.stderr:
        print(f'a frame of {ENVELOPE} bytes must build without the warning')
        return 1
    past = _compile(compiler, probe, include, ENVELOPE + 1)
    if past.returncode != 0:
        print(f'a frame past {ENVELOPE} bytes must warn, not fail:')
        print(past.stderr)
        return 1
    if MARKER not in past.stderr:
        print(f'a frame past {ENVELOPE} bytes emitted no warning')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
