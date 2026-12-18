# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The bridge tests spin through the owned-executor helper.

`rclcpp::spin_some(node)` is deprecated on Rolling in favour of an
executor the caller owns, so every bridge test spins its nodes through
`spin_node` in `test/support/spin_helper.hpp`. A new call site using the
deprecated free function stays green on Jazzy and fails the farm on
Rolling, so this test pins the migration here.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TEST_DIR = ROOT / 'bridge' / 'r2s_bridge' / 'test'
HELPER = TEST_DIR / 'support' / 'spin_helper.hpp'


def test_the_spin_helper_exists():
    assert HELPER.is_file(), 'bridge tests spin through test/support/spin_helper.hpp'


def test_no_bridge_test_uses_the_deprecated_free_spin():
    candidates = sorted(
        path for path in TEST_DIR.rglob('*') if path.is_file() and path.suffix in ('.cpp', '.hpp')
    )
    offenders = sorted(
        path.relative_to(ROOT).as_posix()
        for path in candidates
        if 'rclcpp::spin_some' in path.read_text(encoding='utf-8')
    )
    assert not offenders, (
        'bridge tests must spin through spin_node in '
        f'test/support/spin_helper.hpp, not rclcpp::spin_some: {offenders}'
    )
