# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The CH32V host test runs one binary per first-release part.

`ports/ch32v/run.sh` loops over the parts the matching firmware builds
define. Dropping a part from that loop would silently drop its contract
run, so this test pins the loop to the two parts
`docs/05-ch32v-family.md` section 2 ships.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RUN = ROOT / 'ports' / 'ch32v' / 'run.sh'

# The first-release tier: the V003 and the V002, static route only.
PARTS = ('CH32V003', 'CH32V002')


def loop_parts(text: str) -> list:
    """The part names the run.sh loop iterates over."""
    match = re.search(r'^parts="([^"]*)"', text, re.MULTILINE)
    assert match is not None, 'ports/ch32v/run.sh names no parts list'
    return match.group(1).split()


def test_the_host_test_runs_both_first_release_parts():
    assert loop_parts(RUN.read_text(encoding='utf-8')) == list(PARTS)
