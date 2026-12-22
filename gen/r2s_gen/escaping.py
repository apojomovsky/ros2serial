# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""C output escaping: one helper for every external text the generator emits.

Generated C and C++ are build artefacts, so every interpolation of external
text goes through here: names become string literals through `c_string`,
identifiers through `c_identifier`, and comment text through
`c_comment_text`. Valid names escape to themselves, so the goldens pin the
change.
"""

from __future__ import annotations

_SHORT_ESCAPES = {
    0x07: r'\a',
    0x08: r'\b',
    0x09: r'\t',
    0x0A: r'\n',
    0x0B: r'\v',
    0x0C: r'\f',
    0x0D: r'\r',
}


def c_identifier(name: str) -> str:
    """Spell a topic, service or action name as a C identifier.

    :param name: the ROS name with slash-separated segments.
    :return: the name with each slash as an underscore.
    """
    return name.replace('/', '_')


def c_string(text: str) -> str:
    """Spell text as a C string literal, with quotes included.

    Backslash, double quote and question mark take their symbolic escape so
    no trigraph forms; the C0 controls with a short escape take it, and every
    other byte outside printable ASCII takes a three-digit octal escape.
    Printable ASCII besides those three passes through unchanged.

    :param text: the text to quote.
    :return: the quoted and escaped literal.
    """
    parts = ['"']
    for char in text:
        code = ord(char)
        if char == '"':
            parts.append('\\"')
        elif char == '\\':
            parts.append('\\\\')
        elif char == '?':
            parts.append('\\?')
        elif code in _SHORT_ESCAPES:
            parts.append(_SHORT_ESCAPES[code])
        elif 0x20 <= code <= 0x7E:
            parts.append(char)
        else:
            for byte in char.encode('utf-8'):
                parts.append(f'\\{byte:03o}')
    parts.append('"')
    return ''.join(parts)


def c_comment_text(text: str) -> str:
    """Make external text safe to interpolate into a C comment.

    Newlines fold to spaces so a name cannot break the comment's line, and
    the comment open and close become harmless. Valid names pass through
    unchanged.

    :param text: the text to sanitize.
    :return: the text with no line breaks and no comment open or close.
    """
    folded = text.replace('\r\n', ' ').replace('\r', ' ').replace('\n', ' ')
    return folded.replace('*/', '* /').replace('/*', '/ *')
