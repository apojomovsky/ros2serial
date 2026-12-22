# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Primitives: the one table every primitive mapping derives from.

Each row holds one `.msg` primitive with its codec kind from
spec/protocol.md section 9.2, its C type, its element size, its integer
range and its ROS type description id. The other modules derive their own
maps from these rows instead of repeating the facts, so a primitive changes
in one row and a kind or mode that drifts from `r2s_codec.h` fails
`test_primitives.py`.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Primitive:
    """One `.msg` primitive and every fact the pipeline needs about it."""

    name: str
    codec: str | None
    kind: int | None
    c_type: str | None
    width: int | None
    family: str | None
    ros_type_id: int | None
    integer_range: tuple[int, int] | None


PRIMITIVES = (
    Primitive('bool', 'R2S_CODEC_BOOL', 0, 'uint8_t', 1, 'bool', 15, None),
    Primitive('byte', 'R2S_CODEC_U8', 1, 'uint8_t', 1, 'uint', 16, (0, 255)),
    Primitive('char', 'R2S_CODEC_U8', 1, 'uint8_t', 1, 'uint', 3, (0, 255)),
    Primitive('uint8', 'R2S_CODEC_U8', 1, 'uint8_t', 1, 'uint', 3, (0, 255)),
    Primitive('int8', 'R2S_CODEC_I8', 2, 'int8_t', 1, 'int', 2, (-128, 127)),
    Primitive('uint16', 'R2S_CODEC_U16', 3, 'uint16_t', 2, 'uint', 5, (0, 65535)),
    Primitive('int16', 'R2S_CODEC_I16', 4, 'int16_t', 2, 'int', 4, (-32768, 32767)),
    Primitive('uint32', 'R2S_CODEC_U32', 5, 'uint32_t', 4, 'uint', 7, (0, 4294967295)),
    Primitive('int32', 'R2S_CODEC_I32', 6, 'int32_t', 4, 'int', 6, (-2147483648, 2147483647)),
    Primitive('uint64', 'R2S_CODEC_U64', 7, 'uint64_t', 8, 'uint', 9, (0, 18446744073709551615)),
    Primitive(
        'int64',
        'R2S_CODEC_I64',
        8,
        'int64_t',
        8,
        'int',
        8,
        (-9223372036854775808, 9223372036854775807),
    ),
    Primitive('float32', 'R2S_CODEC_F32', 9, 'float', 4, 'float', 10, None),
    Primitive('float64', 'R2S_CODEC_F64', 10, 'double', 8, 'float', 11, None),
    Primitive('string', 'R2S_CODEC_STR', 11, None, None, 'string', 17, None),
    Primitive('wchar', None, None, None, None, None, None, None),
    Primitive('wstring', None, None, None, None, None, None, None),
)

NEST_CODEC = 'R2S_CODEC_NEST'
NEST_KIND = 12

SCALAR_MODE = 0
FIXED_MODE = 1
BOUNDED_MODE = 2
COUNT16_FLAG = 0x80

WIRE = tuple(primitive for primitive in PRIMITIVES if primitive.codec is not None)

NAMES = frozenset(primitive.name for primitive in PRIMITIVES)

WIDE = frozenset(primitive.name for primitive in PRIMITIVES if primitive.codec is None)

CODEC_KINDS = {primitive.name: primitive.kind for primitive in WIRE if primitive.kind is not None}

CODEC_SYMBOLS = {primitive.name: primitive.codec for primitive in WIRE}

KIND_SYMBOLS = {
    primitive.kind: primitive.codec for primitive in WIRE if primitive.codec is not None
}
KIND_SYMBOLS[NEST_KIND] = NEST_CODEC

C_TYPES = {primitive.name: primitive.c_type for primitive in WIRE if primitive.c_type is not None}

ELEMENT_BYTES = {
    primitive.name: primitive.width for primitive in WIRE if primitive.width is not None
}

INTEGER_RANGES = {
    primitive.name: primitive.integer_range
    for primitive in WIRE
    if primitive.integer_range is not None
}

ROS_TYPE_IDS = {
    primitive.name: primitive.ros_type_id
    for primitive in WIRE
    if primitive.ros_type_id is not None
}

SIGNED_WIDTHS = {
    primitive.name: primitive.width
    for primitive in WIRE
    if primitive.family == 'int' and primitive.width is not None
}

UNSIGNED_WIDTHS = {
    primitive.name: primitive.width
    for primitive in WIRE
    if primitive.family == 'uint' and primitive.width is not None
}

FLOAT_WIDTHS = {
    primitive.name: primitive.width
    for primitive in WIRE
    if primitive.family == 'float' and primitive.width is not None
}

MODE_SYMBOLS = {
    SCALAR_MODE: 'R2S_CODEC_SCALAR',
    FIXED_MODE: 'R2S_CODEC_FIXED',
    BOUNDED_MODE: 'R2S_CODEC_BOUNDED',
}


def kind_symbol(kind: int) -> str:
    """Return the `R2S_CODEC_*` name of the descriptor kind `kind`.

    Args:
        kind: the numeric kind the descriptor entry holds.

    Returns:
        The symbolic name the generated table spells it with.

    Raises:
        KeyError: if the kind names no primitive and is not nested.
    """
    return KIND_SYMBOLS[kind]


def mode_symbol(mode: int) -> str:
    """Return how the generated table spells the descriptor mode `mode`.

    Args:
        mode: the numeric mode the descriptor entry holds.

    Returns:
        The symbolic name, or the bounded name or-ed with the count flag.

    Raises:
        ValueError: if the mode is not a scalar, fixed or bounded array.
    """
    if mode == BOUNDED_MODE | COUNT16_FLAG:
        return '(R2S_CODEC_BOUNDED | R2S_CODEC_COUNT16)'
    if mode in MODE_SYMBOLS:
        return MODE_SYMBOLS[mode]
    raise ValueError(f'{mode:#04x} is not a descriptor mode')
