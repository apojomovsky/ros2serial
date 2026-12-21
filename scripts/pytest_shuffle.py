# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""One seed for every shuffled Python suite: parse it, print it, shuffle with it.

conftest.py applies this after the shard filter, so CI shards keep their
deterministic membership and shuffle only their order. R2S_TEST_SEED replays
an order locally; unset or empty, each run draws a fresh seed and prints it.
"""

import os
import random

MAX_SEED = 999999


def parse_seed(env=None):
    """The order seed: R2S_TEST_SEED when set, else a fresh random one."""
    raw = (env if env is not None else os.environ).get('R2S_TEST_SEED')
    if raw is None or raw == '':
        return random.SystemRandom().randint(1, MAX_SEED)
    if not raw.isdigit() or int(raw) < 1:
        raise ValueError(f'R2S_TEST_SEED must be a positive integer, got {raw!r}')
    return int(raw)


def shuffle_ids(ids, seed):
    """A shuffled copy of ids from the seed alone, so one seed replays it."""
    order = list(ids)
    random.Random(seed).shuffle(order)
    return order


def report_line(seed):
    """The printed seed line, naming the replay for the next run."""
    return f'== pytest shuffle seed {seed} (replay with R2S_TEST_SEED={seed})'
