# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""bridge-test.sh with R2S_SANITIZE=thread builds the threaded bridge tests.

A stub colcon records its invocations and the suppressions it saw; only a
build call may appear under --build-only, it must carry the thread switch
and the TSan suppressions, and it must build in its own workspace beside
the ASan one. A second test pins the ctest filter to the five threaded
tests, so the leg cannot drift onto the other gtests.
"""

import os
import re
import stat
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

COLCON_STUB = """#!/usr/bin/env bash
echo "$@" >> "$R2S_COLCON_LOG"
echo "TSAN_OPTIONS=$TSAN_OPTIONS" >> "$R2S_COLCON_LOG"
exit 0
"""

THREADED_TESTS = {
    'test_link_waitable',
    'test_server_waker',
    'test_core_port',
    'test_session',
    'test_router',
}


def run_bridge_test(extra_env, *args):
    bindir = extra_env['_tmp'] / 'bin'
    bindir.mkdir(exist_ok=True)
    (bindir / 'colcon').write_text(COLCON_STUB)
    (bindir / 'colcon').chmod(
        stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH | (bindir / 'colcon').stat().st_mode
    )
    log = extra_env['_tmp'] / 'colcon.log'
    env = {
        'PATH': os.pathsep.join([str(bindir), '/usr/bin', '/bin']),
        'HOME': str(extra_env['_tmp']),
        'R2S_CACHE_DIR': str(extra_env['_tmp']),
        'R2S_BUILD_DIR': str(extra_env['_tmp'] / 'build'),
        'R2S_COLCON_LOG': str(log),
        'ROS_DISTRO': 'jazzy',
        'AMENT_PREFIX_PATH': '/stub',
    }
    env.update({k: v for k, v in extra_env.items() if not k.startswith('_')})
    result = subprocess.run(
        ['bash', 'scripts/bridge-test.sh', *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
        env=env,
    )
    text = log.read_text() if log.exists() else ''
    return result, text


def test_tsan_build_only_passes_the_thread_switch(tmp_path):
    result, text = run_bridge_test({'_tmp': tmp_path, 'R2S_SANITIZE': 'thread'}, '--build-only')
    assert result.returncode == 0, result.stdout + result.stderr
    assert '-DR2S_SANITIZE=thread' in text, 'thread build did not pass the switch:\n' + text
    assert 'tsan_suppressions.txt' in text, 'thread build set no suppressions:\n' + text
    assert '/bridge/tsan/build' in text, 'thread build missed its own workspace:\n' + text
    assert '/bridge/sanitize' not in text, 'thread build used the ASan workspace:\n' + text
    assert (ROOT / 'bridge' / 'tsan_suppressions.txt').exists()


def test_asan_and_tsan_together_are_rejected(tmp_path):
    result, _ = run_bridge_test(
        {'_tmp': tmp_path, 'R2S_BRIDGE_SANITIZE': '1', 'R2S_SANITIZE': 'thread'},
        '--build-only',
    )
    assert result.returncode == 2, result.stdout + result.stderr


def test_an_unknown_sanitize_value_is_rejected(tmp_path):
    result, _ = run_bridge_test(
        {'_tmp': tmp_path, 'R2S_SANITIZE': 'address'},
        '--build-only',
    )
    assert result.returncode == 2, result.stdout + result.stderr


def tsan_filter():
    script = (ROOT / 'scripts' / 'bridge-test.sh').read_text(encoding='utf-8')
    match = re.search(r"^tsan_tests='([^']*)'$", script, re.MULTILINE)
    assert match, 'bridge-test.sh names no tsan_tests filter'
    return re.compile(match.group(1))


def bridge_gtests():
    cmake = (ROOT / 'bridge' / 'r2s_bridge' / 'CMakeLists.txt').read_text(encoding='utf-8')
    return set(re.findall(r'ament_add_gtest\((\w+)', cmake))


def test_the_tsan_filter_selects_only_the_threaded_tests():
    pattern = tsan_filter()
    assert {name for name in bridge_gtests() if pattern.match(name)} == THREADED_TESTS
