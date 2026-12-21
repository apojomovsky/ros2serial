# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Bridge gtests run shuffled with a printed seed, replayable from one seed.

The bridge suites share process-global state, so bridge-test.sh shuffles
every gtest binary (GTEST_SHUFFLE=1), seeds it from the shared R2S_TEST_SEED,
prints the seed with its replay, and shuffles the ctest order too.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def bridge_test():
    """The bridge-test.sh text."""
    return (ROOT / 'scripts' / 'bridge-test.sh').read_text()


def test_bridge_shuffles_every_gtest_binary():
    assert 'GTEST_SHUFFLE=1' in bridge_test()


def test_bridge_seeds_gtest_from_the_shared_seed():
    assert 'GTEST_RANDOM_SEED' in bridge_test()
    assert 'R2S_TEST_SEED' in bridge_test()


def test_bridge_rejects_a_zero_seed():
    assert 'positive integer' in bridge_test()
    assert re.search(r'\*\[!0\]\*', bridge_test())


def test_bridge_prints_its_seed_with_the_replay():
    assert re.search(r'replay with R2S_TEST_SEED=', bridge_test())


def test_bridge_shuffles_the_ctest_order():
    assert '--schedule-random' in bridge_test()


def test_the_shared_seed_reaches_the_dev_image():
    names = (ROOT / 'scripts' / 'pass-vars.list').read_text().splitlines()
    assert 'R2S_TEST_SEED' in names
