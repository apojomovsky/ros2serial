# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The posix isolation pair overlaps for real on separate build dirs.

Both legs run tests/e2e/run.sh, whose build lock is held for the whole
run: sharing one R2S_BUILD_DIR would run the legs one after the other
and prove nothing about concurrent suites. A leg whose output nobody
reads does the same: it stops once its pipe is full. These tests load the
pair's own helpers and check both, without a suite.
"""

import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ISOLATION = ROOT / 'tests' / 'e2e' / 'test_isolation.py'
MODULE_NAME = 'isolation_pair_probe'


def load_pair(monkeypatch, build_dir):
    """The isolation module with R2S_BUILD_DIR set or unset."""
    if build_dir is None:
        monkeypatch.delenv('R2S_BUILD_DIR', raising=False)
    else:
        monkeypatch.setenv('R2S_BUILD_DIR', build_dir)
    sys.modules.pop(MODULE_NAME, None)
    spec = importlib.util.spec_from_file_location(MODULE_NAME, ISOLATION)
    module = importlib.util.module_from_spec(spec)
    sys.modules[MODULE_NAME] = module
    spec.loader.exec_module(module)
    return module


def test_the_pair_builds_in_separate_directories(monkeypatch):
    pair = load_pair(monkeypatch, None)
    assert pair.pair_build_dir('a') != pair.pair_build_dir('b')


def test_an_explicit_build_dir_stays_separate(monkeypatch, tmp_path):
    pair = load_pair(monkeypatch, str(tmp_path / 'build'))
    first, second = pair.pair_build_dir('a'), pair.pair_build_dir('b')
    assert first != second, 'both pair legs share one build directory'
    assert str(tmp_path) in first and str(tmp_path) in second


def test_the_pairs_start_from_the_repository_root(monkeypatch):
    pair = load_pair(monkeypatch, None)
    assert (pair.ROOT / 'tests' / 'e2e' / 'run.sh').is_file(), pair.ROOT
    assert (pair.ROOT / 'tests' / 'e2e' / 'run-avr.sh').is_file(), pair.ROOT


# One leg of a fake pair: it prints more than a pipe holds, marks itself
# past that point, then waits there for the other leg to arrive.
RENDEZVOUS = """
import sys, time
from pathlib import Path
mine, other = Path(sys.argv[1]), Path(sys.argv[2])
print('x' * (1 << 20), flush=True)
mine.touch()
deadline = time.monotonic() + 20
while not other.exists():
    if time.monotonic() > deadline:
        sys.exit('the other leg never got here')
    time.sleep(0.01)
print('met', mine.name)
"""


def test_the_legs_overlap_past_a_full_pipe(monkeypatch, tmp_path):
    pair = load_pair(monkeypatch, None)
    monkeypatch.setenv('R2S_CACHE_DIR', str(tmp_path / 'cache'))
    a, b = str(tmp_path / 'a'), str(tmp_path / 'b')
    results = pair.run_side_by_side(
        [
            ('leg-a', [sys.executable, '-c', RENDEZVOUS, a, b], None),
            ('leg-b', [sys.executable, '-c', RENDEZVOUS, b, a], None),
        ]
    )
    assert [output.split()[-2:] for _, output in results] == [['met', 'a'], ['met', 'b']]
    assert [code for code, _ in results] == [0, 0]
    logs = tmp_path / 'cache' / 'e2e-section-logs'
    assert sorted(log.name for log in logs.iterdir()) == ['leg-a.log', 'leg-b.log']
