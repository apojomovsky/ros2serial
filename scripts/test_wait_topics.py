# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The walkthrough checks judge a topic list only once it is complete.

Regression test for #1283: the checks stopped at the first list holding one
topic and judged every other topic on that same list, so a topic discovered
a moment later failed the job. These tests run the real check scripts in a
scratch tree where a fake `ros2` plays back scripted topic lists and every
build step is a stub: no ROS, no compiler, no wall-clock waiting.
"""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
HELPER = ROOT / 'scripts' / 'wait-topics.sh'

IDLE = ['/parameter_events', '/rosout']
BATTERY = ['/battery', '/cmd_vel', '/diagnostics', *IDLE]
TUTORIAL = ['/count', '/diagnostics', '/led', *IDLE]

# Each `topic list` call prints the next snapshot; the last one repeats. The
# trace records the order of the lists and the launches.
FAKE_ROS2 = """#!/bin/bash
case "$1 $2" in
  "topic list")
    n=$(($(cat "$FAKE_DIR/calls" 2>/dev/null || echo 0) + 1))
    echo "$n" >"$FAKE_DIR/calls"
    echo "list $n" >>"$FAKE_DIR/trace"
    [ -f "$FAKE_DIR/list-$n" ] || n=last
    if [ -f "$FAKE_DIR/broken-$n" ]; then echo "daemon is down" >&2; exit 1; fi
    cat "$FAKE_DIR/list-$n" ;;
  "topic echo")
    case "$3" in /button | /led) echo "data: true" ;; *) echo "data: 7" ;; esac ;;
  "launch "*)
    echo "launch" >>"$FAKE_DIR/trace"
    echo "bridge log line"
    exec tail -f /dev/null ;;
  "run "*)
    while [ $# -gt 0 ]; do
      if [ "$1" = "--out" ]; then mkdir -p "$2"; touch "$2/arduino_tutorial.ino.elf"; fi
      shift
    done ;;
esac
exit 0
"""

# The one-second pause between two lists costs nothing here; the shorter
# pauses wait on real stub processes, so they stay real.
FAKE_SLEEP = """#!/bin/bash
[ "$1" = 1 ] && exit 0
exec {sleep} "$@"
"""

FAKE_PYTHON = """#!/bin/bash
[ "$1 $2" = "-m pip" ] && exit 0
exec {python} "$@"
"""

FAKE_COLCON = """#!/bin/bash
while [ $# -gt 0 ]; do
  if [ "$1" = "--install-base" ]; then mkdir -p "$2"; : >"$2/setup.bash"; fi
  shift
done
"""

HARNESS_BUILD = """#!/bin/bash
mkdir -p "$R2S_BUILD_DIR/harness/simavr"
cat >"$R2S_BUILD_DIR/harness/simavr/r2s_simavr" <<'SIM'
#!/bin/bash
echo "r2s_simavr: pty=/dev/fake"
exec tail -f /dev/null
SIM
chmod +x "$R2S_BUILD_DIR/harness/simavr/r2s_simavr"
"""

POSIX_BUILD = """#!/bin/bash
mkdir -p "$R2S_BUILD_DIR/ports/posix"
cat >"$R2S_BUILD_DIR/ports/posix/r2s_posix_firmware" <<'FW'
#!/bin/bash
echo "r2s_posix: ready"
exec tail -f /dev/null
FW
chmod +x "$R2S_BUILD_DIR/ports/posix/r2s_posix_firmware"
"""

REAL_FILES = (
    'README.md',
    'docs/without-hardware.md',
    'docs/tutorial.md',
    'ports/posix/pty_pair.py',
    'scripts/check-readme.sh',
    'scripts/check-tutorial.sh',
    'scripts/kill-tree.sh',
    'scripts/wait-topics.sh',
    'scripts/with-retry.sh',
)


def write_script(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


def without(topics, *gone):
    """The list as discovery shows it before the gone topics arrive."""
    return [topic for topic in topics if topic not in gone]


class World:
    """A scratch tree plus a fake ROS whose graph is a list of snapshots."""

    def __init__(self, tmp_path, lists, broken=()):
        self.tree = tmp_path / 'tree'
        self.fake = tmp_path / 'fake'
        self.bin = tmp_path / 'bin'
        self.fake.mkdir()
        for number, topics in enumerate(lists, start=1):
            text = ''.join(f'{topic}\n' for topic in topics)
            (self.fake / f'list-{number}').write_text(text)
            (self.fake / 'list-last').write_text(text)
        for number in broken:
            (self.fake / f'broken-{number}').touch()
        write_script(self.bin / 'ros2', FAKE_ROS2)
        write_script(self.bin / 'sleep', FAKE_SLEEP.format(sleep=shutil.which('sleep')))
        write_script(self.bin / 'python3', FAKE_PYTHON.format(python=sys.executable))
        write_script(self.bin / 'colcon', FAKE_COLCON)
        write_script(self.bin / 'r2s-gen', '#!/bin/bash\n')
        self.env = {
            'PATH': f'{self.bin}:{os.environ["PATH"]}',
            'HOME': str(tmp_path),
            'FAKE_DIR': str(self.fake),
            'ROS_DISTRO': 'fake',
            'AMENT_PREFIX_PATH': '/nonexistent',
            'R2S_README_LEASED': '1',
            'R2S_TUTORIAL_LEASED': '1',
            'R2S_TUTORIAL_LOCKED': '1',
            'R2S_E2E_DOMAIN_ID': '89',
        }

    def stage_tree(self):
        """Copy the scripts under test and stub every build they start."""
        for name in REAL_FILES:
            if (ROOT / name).exists():
                (self.tree / name).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(ROOT / name, self.tree / name)
        write_script(self.tree / 'ports/posix/run.sh', POSIX_BUILD)
        write_script(self.tree / 'ports/arduino/build.sh', '#!/bin/bash\n')
        write_script(self.tree / 'tests/harness/simavr/run.sh', HARNESS_BUILD)
        write_script(self.tree / 'tools/test_tutorial_files.py', '')
        write_script(self.tree / 'examples/arduino_tutorial/host_talk.py', '')

    def run(self, *command):
        return subprocess.run(
            ['bash', *map(str, command)],
            capture_output=True,
            text=True,
            env=self.env,
            timeout=120,
        )

    def check(self, name):
        self.stage_tree()
        return self.run(self.tree / 'scripts' / name)

    def lists_taken(self):
        return int((self.fake / 'calls').read_text())

    def trace(self):
        return (self.fake / 'trace').read_text().splitlines()


@pytest.mark.parametrize(
    'lists',
    [
        pytest.param([without(BATTERY, '/cmd_vel'), BATTERY, IDLE, BATTERY], id='uno'),
        pytest.param([BATTERY, IDLE, without(BATTERY, '/cmd_vel'), BATTERY], id='posix'),
    ],
)
def test_the_readme_check_waits_for_a_late_topic(tmp_path, lists):
    """A list holding /battery but not yet /cmd_vel is asked for again."""
    result = World(tmp_path, lists).check('check-readme.sh')
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'check-readme: posix walkthrough is green' in result.stdout


def test_the_tutorial_check_waits_for_a_late_topic(tmp_path):
    """A list holding /count but not yet /led is asked for again."""
    world = World(tmp_path, [without(TUTORIAL, '/led'), TUTORIAL])
    result = world.check('check-tutorial.sh')
    assert result.returncode == 0, result.stdout + result.stderr


def test_a_leftover_uno_bridge_cannot_pass_the_posix_part(tmp_path):
    """The Uno bridge's lingering topics never vouch for the posix bridge."""
    lists = [BATTERY, BATTERY, IDLE, without(BATTERY, '/cmd_vel')]
    world = World(tmp_path, lists)
    result = world.check('check-readme.sh')
    assert result.returncode != 0, 'the leftover topics passed for the posix bridge'
    assert 'missing topics: /cmd_vel\n' in result.stderr, result.stderr
    trace = world.trace()
    second_launch = [i for i, line in enumerate(trace) if line == 'launch'][1]
    assert trace.index('list 3') < second_launch, trace


def test_a_uno_bridge_that_never_leaves_fails_by_name(tmp_path):
    """A graph that stays dirty stops the check before the posix launch."""
    world = World(tmp_path, [BATTERY])
    result = world.check('check-readme.sh')
    assert result.returncode != 0
    assert 'leftover topics: /battery /cmd_vel /diagnostics\n' in result.stderr, result.stderr
    assert world.trace().count('launch') == 1


def wait(world, tmp_path, *args):
    """Run the helper alone, with a bridge log to quote."""
    log = tmp_path / 'bridge.log'
    log.write_text('the bridge said this\n')
    return world.run(HELPER, '--label', 'probe', '--log', log, *args)


def test_a_topic_that_never_appears_fails_after_sixty_lists(tmp_path):
    """The failure names every missing topic and shows the list and the log."""
    world = World(tmp_path, [without(BATTERY, '/cmd_vel', '/diagnostics')])
    result = wait(world, tmp_path, '--', *BATTERY)
    assert result.returncode == 1
    assert world.lists_taken() == 60
    assert 'missing topics: /cmd_vel /diagnostics\n' in result.stderr, result.stderr
    assert '/battery\n/parameter_events\n/rosout\n' in result.stderr, result.stderr
    assert 'the bridge said this' in result.stderr, result.stderr


def test_a_longer_name_does_not_pass_for_the_topic(tmp_path):
    """Names match whole lines: /led_state is not /led."""
    result = wait(World(tmp_path, [['/led_state']]), tmp_path, '--', '/led')
    assert result.returncode == 1


def test_a_complete_list_is_printed_and_stops_the_wait(tmp_path):
    world = World(tmp_path, [BATTERY])
    result = wait(world, tmp_path, '--', *BATTERY)
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == BATTERY
    assert world.lists_taken() == 1


def test_a_failed_list_does_not_prove_the_topics_left(tmp_path):
    """An empty answer from a broken `ros2` is not a clean graph."""
    world = World(tmp_path, [[], IDLE], broken=[1])
    result = wait(world, tmp_path, '--gone', '--', '/battery')
    assert result.returncode == 0, result.stderr
    assert world.lists_taken() == 2


@pytest.mark.parametrize('args', [[], ['--'], ['--label', 'x', '--', '/led'], ['/led']])
def test_a_bad_call_is_a_usage_error(tmp_path, args):
    world = World(tmp_path, [IDLE])
    assert world.run(HELPER, *args).returncode == 2
