# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The cppcheck gate analyses every shipped core configuration.

`scripts/cppcheck.sh` checks the core under the full, minimal and
services-only flag sets, because one `-D` set leaves the code gated on
`R2S_WITH_PARAMS`, `R2S_WITH_SERVICES`, `R2S_WITH_ACTIONS` and
`R2S_WITH_CODEC` unanalysed. The fixture is built from the live
`core/src/actions.c` with an out-of-bounds write injected under
`R2S_WITH_ACTIONS`: the gate must fail on it, and a run that never
defines the macro stays green, which is exactly what the old
single-configuration command did.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LIVE = ROOT / 'core' / 'src' / 'actions.c'
FIXTURE_NAME = 'actions_oob.c'
ANCHOR = '  act.table = actions;\n'
PROBE = """  /* Must-fail probe: an out-of-bounds write the gate reports. It
   * compiles only with R2S_WITH_ACTIONS, so a run that skips the actions
   * channel never sees it. */
  {
    uint8_t probe[4];

    probe[4] = 0u;
  }
"""


def build_fixture(tmp_path: Path) -> Path:
    """Write the live actions source plus the probe to tmp_path."""
    source = LIVE.read_text()
    assert source.count(ANCHOR) == 1, f'{LIVE} changed shape: expected one anchor line {ANCHOR!r}'
    fixture = tmp_path / FIXTURE_NAME
    fixture.write_text(source.replace(ANCHOR, ANCHOR + PROBE, 1))
    return fixture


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


def test_feature_gated_write_fails_the_gate(tmp_path: Path):
    fixture = build_fixture(tmp_path)
    done = run_gate(fixture)

    assert done.returncode == 1, done.stdout + done.stderr
    assert 'arrayIndexOutOfBounds' in done.stderr, done.stdout + done.stderr
    assert fixture.name in done.stderr, done.stdout + done.stderr


def test_gate_checks_the_full_minimal_and_services_only_configurations(
    tmp_path: Path,
):
    fixture = build_fixture(tmp_path)
    done = run_gate(fixture)

    assert done.returncode == 1, done.stdout + done.stderr
    for name in ('full', 'minimal', 'services-only'):
        assert f'-- cppcheck: {name}' in done.stdout, done.stdout + done.stderr
