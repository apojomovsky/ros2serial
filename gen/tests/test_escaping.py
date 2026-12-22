# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Output escaping: every external text reaches C through one helper."""

from r2s_gen import escaping


def test_c_string_leaves_plain_names_untouched():
    assert escaping.c_string('battery') == '"battery"'
    assert escaping.c_string('std_msgs/msg/Float32') == '"std_msgs/msg/Float32"'


def test_c_string_escapes_quotes():
    assert escaping.c_string('a"b') == '"a\\"b"'


def test_c_string_escapes_backslash():
    assert escaping.c_string('a\\b') == '"a\\\\b"'


def test_c_string_escapes_question_mark():
    assert escaping.c_string('a?b') == '"a\\?b"'


def test_c_string_escapes_newline():
    assert escaping.c_string('a\nb') == '"a\\nb"'


def test_c_string_escapes_carriage_return():
    assert escaping.c_string('a\rb') == '"a\\rb"'


def test_c_string_escapes_tab():
    assert escaping.c_string('a\tb') == '"a\\tb"'


def test_c_string_escapes_other_control_bytes_as_octal():
    assert escaping.c_string('a\x01b') == '"a\\001b"'
    assert escaping.c_string('a\x7fb') == '"a\\177b"'


def test_c_string_escapes_bell_backspace_and_vertical_tab():
    assert escaping.c_string('a\ab') == '"a\\ab"'
    assert escaping.c_string('a\bb') == '"a\\bb"'
    assert escaping.c_string('a\vb') == '"a\\vb"'
    assert escaping.c_string('a\fb') == '"a\\fb"'


def test_c_string_escapes_non_ascii_as_utf8_octal():
    assert escaping.c_string('caf\u00e9') == '"caf\\303\\251"'


def test_c_identifier_joins_segments_with_underscores():
    assert escaping.c_identifier('sensors/battery') == 'sensors_battery'
    assert escaping.c_identifier('battery') == 'battery'


def test_c_comment_text_leaves_plain_names_untouched():
    assert escaping.c_comment_text('battery') == 'battery'


def test_c_comment_text_neutralises_comment_close():
    assert escaping.c_comment_text('a*/b') == 'a* /b'


def test_c_comment_text_neutralises_comment_open():
    assert escaping.c_comment_text('a/*b') == 'a/ *b'


def test_c_comment_text_folds_newlines():
    assert escaping.c_comment_text('a\nb') == 'a b'
    assert escaping.c_comment_text('a\rb') == 'a b'
