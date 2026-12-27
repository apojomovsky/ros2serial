# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""scripts/rosdep-update.sh retries a busy rule host, then fails loud.

`rosdep update` downloads its rules from GitHub's raw content host, which
now and then answers 503. The farm job, the isolated job and the rosdep
audit all refresh through this helper. Each place runs here for real, with
stub rosdep, apt-get and sleep on PATH: no network, no root and no waiting.
"""

import os
import re
import sys
from pathlib import Path

import pytest
from repo_fixtures import load_workflow
from repo_fixtures import run

ROOT = Path(__file__).resolve().parent.parent
HELPER = ROOT / 'scripts' / 'rosdep-update.sh'
STEP = 'Install dependencies through rosdep'
MARKER = 'not-for-the-log'

URL = 'https://raw.example.com/rosdep/base.yaml'
BUSY = f'HTTP Error 503: Backend.max_conn reached ({URL})'
MISSING = f'HTTP Error 404: Not Found ({URL})'

ROSDEP = """#!/usr/bin/env bash
# Logs its argv. An update fails until the count passes FAIL_UNTIL, with
# the error on stderr the way rosdep reports a source it cannot load.
printf '%s\\n' "$*" >>"$STUB_DIR/rosdep.log"
if [ "$1" = resolve ]; then
    printf '#apt\\nsome-package\\n'
    exit 0
fi
[ "$1" = update ] || exit 0
echo 'reading in sources list data'
if [ "$(grep -c '^update' "$STUB_DIR/rosdep.log")" -le "$FAIL_UNTIL" ]; then
    printf 'ERROR: unable to process source:\\n\\t%s\\n' "$FAIL_TEXT" >&2
    exit 7
fi
"""

SLEEP = """#!/usr/bin/env bash
echo "$1" >>"$STUB_DIR/sleep.log"
"""


class Stubs:
    """The stub bin dir and what its programs recorded."""

    def __init__(self, tmp_path):
        self.dir = tmp_path
        self.bin = tmp_path / 'bin'
        self.bin.mkdir()
        for name, text in (
            ('rosdep', ROSDEP),
            ('sleep', SLEEP),
            ('apt-get', '#!/usr/bin/env bash\nexit 0\n'),
        ):
            stub = self.bin / name
            stub.write_text(text, encoding='utf-8')
            stub.chmod(0o755)

    def run(self, command, fail_until, text=BUSY):
        """Run one command from the checkout root with the stubs first on PATH."""
        extra = {
            'PATH': f'{self.bin}:{os.environ["PATH"]}',
            'R2S_ROSDEP': 'rosdep',
            'STUB_DIR': str(self.dir),
            'FAIL_UNTIL': str(fail_until),
            'FAIL_TEXT': text,
            'ROS_DISTRO': 'jazzy',
            'PROBE_VALUE': MARKER,
        }
        return run(command, ROOT, env_extra=extra)

    def _log(self, name):
        path = self.dir / name
        return path.read_text(encoding='utf-8').splitlines() if path.exists() else []

    @property
    def updates(self):
        return self._log('rosdep.log').count('update')

    @property
    def later_calls(self):
        """The rosdep calls that read the refreshed cache."""
        return [line for line in self._log('rosdep.log') if line != 'update']

    @property
    def pauses(self):
        return self._log('sleep.log')


@pytest.fixture
def stubs(tmp_path):
    return Stubs(tmp_path)


def workflow_step(name):
    """One workflow's dependency step, run as the runner runs it in a container."""
    jobs = load_workflow(ROOT / '.github' / 'workflows' / name)['jobs']
    found = [
        step['run']
        for job in jobs.values()
        for step in job.get('steps', ())
        if step.get('name') == STEP
    ]
    assert len(found) == 1, f'{name} must hold one "{STEP}" step'
    return ['sh', '-e', '-c', found[0]]


PLACES = {
    'farm': lambda: workflow_step('farm.yml'),
    'isolated': lambda: workflow_step('isolated-package-build.yml'),
    'audit': lambda: [sys.executable, 'tools/rosdep_audit.py'],
}


@pytest.fixture(params=PLACES)
def place(request):
    """The command each place that refreshes the rosdep cache runs."""
    return PLACES[request.param]()


def test_each_place_rides_out_two_busy_answers(stubs, place):
    result = stubs.run(place, fail_until=2)
    assert result.returncode == 0, result.stdout + result.stderr
    assert stubs.updates == 3
    assert stubs.pauses == ['5', '15']
    assert stubs.later_calls, 'nothing used the refreshed cache'


def test_each_place_fails_loud_when_the_host_stays_busy(stubs, place):
    result = stubs.run(place, fail_until=99)
    assert result.returncode != 0
    assert stubs.updates == 3, 'the attempts were not bounded at 3'
    assert stubs.pauses == ['5', '15'], 'no pause belongs after the last attempt'
    assert not stubs.later_calls, 'the job went on without its rules'
    assert BUSY in result.stdout + result.stderr, "rosdep's own error never reached the log"


def test_each_place_fails_at_once_on_any_other_error(stubs, place):
    result = stubs.run(place, fail_until=99, text=MISSING)
    assert result.returncode != 0
    assert stubs.updates == 1, 'a real failure was retried'
    assert stubs.pauses == []
    assert not stubs.later_calls
    assert MISSING in result.stdout + result.stderr


def test_the_helper_logs_each_attempt_and_keeps_the_exit_code(stubs):
    result = stubs.run(['bash', str(HELPER)], fail_until=99)
    assert result.returncode == 7
    for attempt in (1, 2, 3):
        assert f'attempt {attempt}/3 failed' in result.stderr
    assert MARKER not in result.stdout + result.stderr


def test_the_helper_is_quiet_when_the_first_attempt_works(stubs):
    result = stubs.run(['bash', str(HELPER)], fail_until=0)
    assert result.returncode == 0
    assert stubs.updates == 1
    assert result.stdout == 'reading in sources list data\n'
    assert result.stderr == ''


@pytest.mark.parametrize(
    'text',
    [
        '<urlopen error [Errno 104] Connection reset by peer>',
        '<urlopen error [Errno 111] Connection refused>',
        '<urlopen error [Errno 101] Network is unreachable>',
        '<urlopen error [Errno 110] Connection timed out>',
        '<urlopen error [Errno -3] Temporary failure in name resolution>',
        '<urlopen error timed out>',
        'The read operation timed out',
        'Remote end closed connection without response',
    ],
)
def test_a_dropped_connection_is_retried(stubs, text):
    result = stubs.run(['bash', str(HELPER)], fail_until=1, text=text)
    assert result.returncode == 0, result.stderr
    assert stubs.updates == 2


@pytest.mark.parametrize(
    'text',
    [
        MISSING,
        'HTTP Error 500: Internal Server Error',
        '<urlopen error [SSL: CERTIFICATE_VERIFY_FAILED] certificate verify failed>',
        '<urlopen error [Errno -2] Name or service not known>',
        'no data sources in /etc/ros/rosdep/sources.list.d',
        'rosdep data from [https://raw.example.com/503.yaml] is not a YAML dictionary',
    ],
)
def test_a_real_failure_is_never_retried(stubs, text):
    result = stubs.run(['bash', str(HELPER)], fail_until=1, text=text)
    assert result.returncode == 7
    assert stubs.updates == 1
    assert 'not retryable' in result.stderr


BARE_UPDATE = re.compile(r'rosdep[^\w-]{1,4}update\b', re.IGNORECASE)


def test_no_place_refreshes_the_cache_without_the_helper():
    files = [ROOT / 'Dockerfile', ROOT / 'Makefile', ROOT / 'Taskfile.yml']
    for tree in ('.github', 'docker', 'scripts', 'tools'):
        files += [path for path in (ROOT / tree).rglob('*') if path.is_file()]
    offenders = []
    for path in files:
        if path == HELPER or path.name.startswith('test_') or path.suffix == '.pyc':
            continue
        lines = path.read_text(encoding='utf-8', errors='replace').splitlines()
        for number, line in enumerate(lines, 1):
            if BARE_UPDATE.search(line) and not line.lstrip().startswith('#'):
                offenders.append(f'{path.relative_to(ROOT)}:{number}: {line.strip()}')
    assert not offenders, 'call scripts/rosdep-update.sh instead:\n' + '\n'.join(offenders)
