# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The shared C line wrapping: greedy packing that matches uncrustify."""

import pytest
from r2s_gen import formatting
from r2s_gen.msgs import MessageError


def test_a_nested_call_packing_onto_its_line():
    """A nested call that fits joins the open line instead of flushing it."""
    assert formatting._fill(
        '  R2S_FOO(', '    ', ['bar', ('R2S_BAR', ['x' * 30], ')')], ');', 40
    ) == [
        '  R2S_FOO(bar, R2S_BAR(',
        '    ' + 'x' * 30 + ')));',
    ]


def test_an_overflowing_call_head_without_a_paren_is_an_error():
    with pytest.raises(MessageError) as caught:
        formatting.call_lines('r2s_publish_' + 'x' * 100, ['battery'], ');')

    assert str(caught.value) == (
        'formatting.call_lines: the overflowing head does not end with an opening paren;'
        ' regenerate the sources'
    )


def test_a_short_switch_call_stays_on_one_line():
    """A switch on a call that fits keeps its closes hugging the last argument."""
    assert formatting.switch_call_lines('switch (f(', ['x'], 100) == ['switch (f(x)) {']


def test_a_member_split_skips_an_argument_holding_a_paren():
    """An overflowing argument with a paren is not a member access to split."""
    assert formatting._fill('  R2S_FOO(', '    ', ['&r2s_rx_buf.msg(x)', 'battery'], ');', 28) == [
        '  R2S_FOO(',
        '    &r2s_rx_buf.msg(x),',
        '    battery);',
    ]


def test_an_alphanumeric_tail_splits_off_one_character():
    """A string row with no word break keeps the longest prefix but one."""
    assert formatting.string_row('    ', 'x' * 33, '},', 40) == [
        '    "' + 'x' * 32 + '"',
        '    "x"},',
    ]
