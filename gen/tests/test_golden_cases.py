# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The golden cases stay shared: no orphan and no missing golden file."""

import re
from pathlib import Path

import golden_cases
from r2s_gen import bundle

GOLDEN = Path(__file__).parent / 'golden'


def test_every_golden_file_is_named_by_the_cases():
    actual = sorted(str(path.relative_to(GOLDEN)) for path in GOLDEN.rglob('*') if path.is_file())

    assert actual == list(golden_cases.golden_files())


def test_no_case_names_a_missing_golden_file():
    missing = [name for name in golden_cases.golden_files() if not (GOLDEN / name).is_file()]

    assert missing == []


def test_the_shared_frame_matches_the_golden_config():
    text = (GOLDEN / 'bundle' / 'r2s_config.h').read_text(encoding='utf-8')
    match = re.search(r'#define R2S_MAX_FRAME (\d+)u', text)

    assert match is not None
    assert golden_cases.bundle_frame() == int(match.group(1))


def test_the_shared_distros_match_the_bundle():
    assert sorted(bundle.DISTROS) == ['jazzy', 'lyrical', 'rolling']

    for distro in bundle.DISTROS:
        assert f'limits/{distro}.txt' in golden_cases.golden_files()
