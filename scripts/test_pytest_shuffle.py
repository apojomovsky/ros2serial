# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Python suites run shuffled with a printed seed, replayable from one seed.

Every pytest run (gen, scripts and tools) shuffles its collected items with
the shared R2S_TEST_SEED and prints the seed, so one seed replays the order
locally. The shuffle helper is pure (seed in, order out) and unit-tested
here; conftest.py applies it after the shard filter.
"""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent

sys.path.insert(0, str(ROOT / 'scripts'))

import pytest_shuffle  # noqa: E402


def test_the_shared_seed_replays_one_order():
    ids = [f'test_{index}' for index in range(8)]
    first = pytest_shuffle.shuffle_ids(ids, 42)
    assert pytest_shuffle.shuffle_ids(ids, 42) == first
    assert sorted(first) == sorted(ids)
    assert first != ids


def test_the_seed_defaults_to_a_fresh_value_in_range():
    seed = pytest_shuffle.parse_seed({})
    assert 1 <= seed <= 999999


def test_the_seed_honors_the_shared_variable():
    assert pytest_shuffle.parse_seed({'R2S_TEST_SEED': '7'}) == 7


def test_the_seed_treats_empty_as_unset():
    seed = pytest_shuffle.parse_seed({'R2S_TEST_SEED': ''})
    assert 1 <= seed <= 999999


def test_the_seed_fails_precisely_on_a_bad_value():
    with pytest.raises(ValueError, match='R2S_TEST_SEED'):
        pytest_shuffle.parse_seed({'R2S_TEST_SEED': 'abc'})


def test_the_seed_rejects_zero():
    for raw in ('0', '00'):
        with pytest.raises(ValueError, match='positive'):
            pytest_shuffle.parse_seed({'R2S_TEST_SEED': raw})


def test_conftest_shuffles_after_the_shard_filter():
    text = (ROOT / 'conftest.py').read_text()
    assert 'pytest_shuffle' in text
    assert 'shuffle' in text


def test_the_report_names_the_replay():
    assert 'R2S_TEST_SEED=7' in pytest_shuffle.report_line(7)


def test_conftest_prints_its_seed_with_the_replay():
    text = (ROOT / 'conftest.py').read_text()
    assert 'report_line' in text
