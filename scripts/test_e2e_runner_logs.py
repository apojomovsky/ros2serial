# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The e2e runners log every scenario launch and rerun a failed one once.

run.sh tees each launch_test into scenario-logs and reports the failed
file's tail from its own log, so a nonzero exit always names its cause.
A first-attempt failure runs the scenario once more: a recovery warns
with e2e-flake and appends the tag to flakes.txt, while two failures
report e2e-failure as before. run-avr.sh mirrors it, so the avr pair
leaves the same artifacts for the nightly upload. These tests run the
runners' own log fragments with stubbed launch commands, never a suite.
"""

import shlex
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
RUN_SH = ROOT / 'tests' / 'e2e' / 'run.sh'
RUN_AVR_SH = ROOT / 'tests' / 'e2e' / 'run-avr.sh'
HELPER = ROOT / 'tests' / 'e2e' / 'rerun-scenario.sh'

START = 'scenario_log=$build/scenario-logs/'


def log_fragment(path, occurrence=0):
    """The per-scenario log block: the scenario_log line to its closing fi."""
    lines = path.read_text().splitlines()
    starts = [i for i, line in enumerate(lines) if START in line]
    assert len(starts) > occurrence, f'no scenario log block in {path.name}'
    start = starts[occurrence]
    end = next(i for i in range(start, len(lines)) if lines[i].strip() == 'fi')
    return '\n'.join(lines[start : end + 1])


def run_fragment(path, variables, stub_code, occurrence=0):
    """The fragment's output and the files it wrote, from a blank build dir."""
    prelude = (
        f'source {shlex.quote(str(HELPER))}\n'
        'timeout() { shift; "$@"; }\n'
        f'launch_test() {{ echo "LAUNCH $*"; return {stub_code}; }}\n'
        'status=0\nfailures=""\n'
    )
    setup = ''.join(f'{name}={shlex.quote(value)}\n' for name, value in variables.items())
    setup += 'mkdir -p "$build/scenario-logs"\n'
    setup += 'flakes_log="$build/flakes.txt"\n: > "$flakes_log"\n'
    proc = subprocess.run(
        ['bash', '-c', prelude + setup + log_fragment(path, occurrence)],
        capture_output=True,
        text=True,
        cwd=variables['build'],
    )
    assert proc.returncode == 0, proc.stderr
    return proc.stdout


def run_flaky_fragment(path, variables, occurrence=0):
    """The fragment's output when the stubbed launch fails once, then passes."""
    prelude = (
        f'source {shlex.quote(str(HELPER))}\n'
        'timeout() { shift; "$@"; }\n'
        'launch_test() { echo "LAUNCH $*";'
        ' if [ -f "$build/attempted" ]; then return 0;'
        ' else touch "$build/attempted"; return 1; fi; }\n'
        'status=0\nfailures=""\n'
    )
    setup = ''.join(f'{name}={shlex.quote(value)}\n' for name, value in variables.items())
    setup += 'mkdir -p "$build/scenario-logs"\n'
    setup += 'flakes_log="$build/flakes.txt"\n: > "$flakes_log"\n'
    proc = subprocess.run(
        ['bash', '-c', prelude + setup + log_fragment(path, occurrence)],
        capture_output=True,
        text=True,
        cwd=variables['build'],
    )
    assert proc.returncode == 0, proc.stderr
    return proc.stdout


def test_every_launch_goes_through_the_rerun_helper():
    for runner in (RUN_SH, RUN_AVR_SH):
        launches = [
            line
            for line in runner.read_text().splitlines()
            if 'timeout' in line and ('launch_test' in line or '-m pytest' in line)
        ]
        assert launches, f'{runner.name} launches nothing'
        for line in launches:
            assert 'r2s_rerun_scenario' in line, f'unretried launch in {runner.name}:\n{line}'


def test_the_helper_logs_every_attempt():
    body = HELPER.read_text()
    assert '| tee "$log"' in body, 'first attempt leaves no log'
    assert '| tee -a "$log"' in body, 'rerun appends instead of replacing the first attempt'


def test_runners_create_the_log_directory():
    for runner in (RUN_SH, RUN_AVR_SH):
        assert 'mkdir -p "$build/scenario-logs"' in runner.read_text(), runner.name


@pytest.mark.parametrize(
    ('runner', 'variables', 'log_name'),
    [
        (
            RUN_SH,
            {'leg': 'static', 'rmw': 'rmw_fastrtps_cpp', 'test_file': 'test_scenario_2_posix'},
            'static.rmw_fastrtps_cpp.test_scenario_2_posix.log',
        ),
        (
            RUN_AVR_SH,
            {'board': 'uno', 'rmw': 'rmw_fastrtps_cpp', 'scenario': '2'},
            'uno.rmw_fastrtps_cpp.test_scenario_2_avr.log',
        ),
    ],
)
def test_failing_launch_names_its_file_and_keeps_its_log(tmp_path, runner, variables, log_name):
    variables = dict(variables, build=str(tmp_path))
    out = run_fragment(runner, variables, stub_code=1)
    assert 'e2e-failure:' in out
    log = tmp_path / 'scenario-logs' / log_name
    assert log.is_file(), 'failing launch left no log file'
    assert log.read_text().count('LAUNCH') == 2, 'a double failure runs the scenario twice'
    assert 'LAUNCH' in out, 'failing launch tail missing from the report'


@pytest.mark.parametrize(
    ('runner', 'variables', 'log_name'),
    [
        (
            RUN_SH,
            {'leg': 'static', 'rmw': 'rmw_fastrtps_cpp', 'test_file': 'test_scenario_2_posix'},
            'static.rmw_fastrtps_cpp.test_scenario_2_posix.log',
        ),
        (
            RUN_AVR_SH,
            {'board': 'uno', 'rmw': 'rmw_fastrtps_cpp', 'scenario': '2'},
            'uno.rmw_fastrtps_cpp.test_scenario_2_avr.log',
        ),
    ],
)
def test_passing_launch_stays_quiet_but_keeps_its_log(tmp_path, runner, variables, log_name):
    variables = dict(variables, build=str(tmp_path))
    out = run_fragment(runner, variables, stub_code=0)
    assert 'e2e-failure:' not in out
    log = tmp_path / 'scenario-logs' / log_name
    assert log.is_file()
    assert log.read_text().count('LAUNCH') == 1, 'a first-attempt pass never reruns'


@pytest.mark.parametrize(
    ('runner', 'variables', 'log_name', 'flake', 'occurrence'),
    [
        (
            RUN_SH,
            {'leg': 'static', 'rmw': 'rmw_fastrtps_cpp', 'test_file': 'test_scenario_2_posix'},
            'static.rmw_fastrtps_cpp.test_scenario_2_posix.log',
            'e2e-flake: test_scenario_2_posix leg=static rmw=rmw_fastrtps_cpp',
            0,
        ),
        (
            RUN_AVR_SH,
            {'board': 'uno', 'rmw': 'rmw_fastrtps_cpp', 'scenario': '2'},
            'uno.rmw_fastrtps_cpp.test_scenario_2_avr.log',
            'e2e-flake: test_scenario_2_avr board=uno rmw=rmw_fastrtps_cpp',
            0,
        ),
        (
            RUN_AVR_SH,
            {'board': 'mega', 'rmw': 'rmw_zenoh_cpp', 'baud': '500000'},
            'mega.rmw_zenoh_cpp.test_baud_matrix_avr@500000.log',
            'e2e-flake: test_baud_matrix_avr board=mega baud=500000 rmw=rmw_zenoh_cpp',
            1,
        ),
    ],
)
def test_scenario_failing_once_warns_and_records_the_flake(
    tmp_path, runner, variables, log_name, flake, occurrence
):
    variables = dict(variables, build=str(tmp_path))
    out = run_flaky_fragment(runner, variables, occurrence)
    assert f'::warning::{flake}' in out
    assert flake in (tmp_path / 'flakes.txt').read_text().splitlines()
    assert 'e2e-failure:' not in out
    log = tmp_path / 'scenario-logs' / log_name
    assert log.is_file(), 'recovered flake left no log file'
    assert log.read_text().count('LAUNCH') == 2, 'a recovery runs the scenario twice'


def test_two_recoveries_in_one_run_keep_both_flake_lines(tmp_path):
    """Two recovered scenarios leave two flake lines: one append per recovery."""
    build = str(tmp_path)
    fragment = log_fragment(RUN_SH)
    script = (
        f'source {shlex.quote(str(HELPER))}\n'
        'timeout() { shift; "$@"; }\n'
        'launch_test() { echo "LAUNCH $*";'
        ' count=$(cat "$build/count" 2>/dev/null || echo 0);'
        ' echo $((count + 1)) >"$build/count";'
        ' [ $((count % 2)) -eq 1 ]; }\n'
        'status=0\nfailures=""\n'
        f'build={shlex.quote(build)}\n'
        'leg=static\nrmw=rmw_fastrtps_cpp\n'
        'mkdir -p "$build/scenario-logs"\n'
        'flakes_log="$build/flakes.txt"\n: > "$flakes_log"\n'
        'test_file=test_scenario_2_posix\n' + fragment + '\n'
        'test_file=test_scenario_3_posix\n' + fragment + '\n'
    )
    proc = subprocess.run(
        ['bash', '-c', script],
        capture_output=True,
        text=True,
        cwd=build,
    )
    assert proc.returncode == 0, proc.stderr
    first = 'e2e-flake: test_scenario_2_posix leg=static rmw=rmw_fastrtps_cpp'
    second = 'e2e-flake: test_scenario_3_posix leg=static rmw=rmw_fastrtps_cpp'
    assert f'::warning::{first}' in proc.stdout
    assert f'::warning::{second}' in proc.stdout
    assert 'e2e-failure:' not in proc.stdout
    assert (tmp_path / 'flakes.txt').read_text().splitlines() == [first, second]
