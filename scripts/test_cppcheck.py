# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The cppcheck gate analyses every shipped core configuration.

`scripts/cppcheck.sh` checks the core under the full, minimal and
services-only flag sets, because one `-D` set leaves the code gated on
`R2S_WITH_PARAMS`, `R2S_WITH_SERVICES`, `R2S_WITH_ACTIONS` and
`R2S_WITH_CODEC` unanalysed. The fixture is a copy of `core/src/actions.c`
with an out-of-bounds write injected under `R2S_WITH_ACTIONS`: the gate
must fail on it, and a run that never defines the macro stays green, which
is exactly what the old single-configuration command did.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FIXTURE = ROOT / 'scripts' / 'cppcheck_fixtures' / 'actions_oob.c'


def run_gate(extra: Path) -> subprocess.CompletedProcess:
    env = {
        'PATH': '/usr/bin:/bin:/usr/local/bin',
        'HOME': str(extra.parent),
        'R2S_CPPCHECK_EXTRA': str(extra),
    }
    return subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'cppcheck.sh')],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
    )


def test_feature_gated_write_fails_the_gate():
    done = run_gate(FIXTURE)

    assert done.returncode == 1, done.stdout + done.stderr
    assert 'arrayIndexOutOfBounds' in done.stderr, done.stdout + done.stderr
    assert FIXTURE.name in done.stderr, done.stdout + done.stderr


def test_gate_checks_the_full_minimal_and_services_only_configurations():
    done = run_gate(FIXTURE)

    assert done.returncode == 1, done.stdout + done.stderr
    for name in ('full', 'minimal', 'services-only'):
        assert f'-- cppcheck: {name}' in done.stdout, done.stdout + done.stderr
