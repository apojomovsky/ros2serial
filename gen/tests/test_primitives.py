# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""One primitive table behind every mapping, checked against the core header."""

import re

import pytest
from r2s_gen import bounds
from r2s_gen import descriptors
from r2s_gen import emit
from r2s_gen import msgs
from r2s_gen import primitives
from r2s_gen import typehash
from r2s_gen.reference import messages as reference_messages
from support import require_core_tree
from support import write_message


def _table(tmp_path):
    """A descriptor table with every array shape: scalar, fixed, bounded and wide."""
    root = tmp_path / 'messages'
    write_message(
        root,
        'pkg/msg/One',
        'float32 scalar\nint16[<=300] wide\nuint8[4] fixed\nint8[<=4] narrow\n',
    )
    repository = msgs.MessageRepository(msg_paths=[root])
    resolved = bounds.resolve(repository, ['pkg/msg/One'])
    return descriptors.build(resolved, ['pkg/msg/One'])


def _header_defines():
    """The R2S_CODEC_* values the core header fixes, as integers."""
    header = (require_core_tree('include') / 'r2s' / 'r2s_codec.h').read_text(encoding='utf-8')
    return {
        name: int(value.rstrip('u'), 0)
        for name, value in re.findall(r'#define (R2S_CODEC_\w+) ([0-9a-fA-Fx]+)u', header)
    }


def test_the_header_agrees_with_the_primitive_kinds_and_modes():
    # covers: DSC-13, DSC-14
    defines = _header_defines()
    for primitive in primitives.PRIMITIVES:
        if primitive.codec is None:
            continue
        assert defines[primitive.codec] == primitive.kind, primitive.name
    assert defines[primitives.NEST_CODEC] == primitives.NEST_KIND
    assert defines['R2S_CODEC_SCALAR'] == primitives.SCALAR_MODE
    assert defines['R2S_CODEC_FIXED'] == primitives.FIXED_MODE
    assert defines['R2S_CODEC_BOUNDED'] == primitives.BOUNDED_MODE
    assert defines['R2S_CODEC_COUNT16'] == primitives.COUNT16_FLAG


def test_every_mapping_derives_from_the_table():
    wire = [primitive for primitive in primitives.PRIMITIVES if primitive.codec is not None]
    by_kind: dict[int, str] = {}
    for primitive in wire:
        assert by_kind.setdefault(primitive.kind, primitive.codec) == primitive.codec, (
            primitive.name
        )
    assert msgs.PRIMITIVES == {primitive.name for primitive in primitives.PRIMITIVES}
    assert msgs.WIDE_TYPES == {
        primitive.name for primitive in primitives.PRIMITIVES if primitive.codec is None
    }
    assert msgs._INTEGER_RANGES == {
        primitive.name: primitive.integer_range
        for primitive in wire
        if primitive.integer_range is not None
    }
    assert emit._SCALARS == {
        primitive.name: primitive.c_type for primitive in wire if primitive.c_type is not None
    }
    assert descriptors.KINDS == {primitive.name: primitive.kind for primitive in wire}
    assert descriptors._ELEMENT_BYTES == {
        primitive.name: primitive.width for primitive in wire if primitive.width is not None
    }
    assert typehash._PRIMITIVE_TYPE_IDS == {
        primitive.name: primitive.ros_type_id for primitive in wire
    }
    assert reference_messages._SIGNED == {
        primitive.name: primitive.width for primitive in wire if primitive.family == 'int'
    }
    assert reference_messages._UNSIGNED == {
        primitive.name: primitive.width for primitive in wire if primitive.family == 'uint'
    }
    assert reference_messages._FLOATS == {
        primitive.name: primitive.width for primitive in wire if primitive.family == 'float'
    }


def test_an_unknown_kind_or_mode_is_an_error():
    with pytest.raises(KeyError):
        primitives.kind_symbol(13)
    with pytest.raises(ValueError):
        primitives.mode_symbol(0x43)


def test_generated_entries_use_symbolic_kind_and_mode_names(tmp_path):
    # covers: DSC-13, DSC-14
    lines = descriptors.entry_lines(_table(tmp_path))
    assert [line.strip() for line in lines[0::8]] == [
        'R2S_CODEC_F32,',
        'R2S_CODEC_I16,',
        'R2S_CODEC_U8,',
        'R2S_CODEC_I8,',
    ]
    assert [line.strip() for line in lines[1::8]] == [
        'R2S_CODEC_SCALAR,',
        '(R2S_CODEC_BOUNDED | R2S_CODEC_COUNT16),',
        'R2S_CODEC_FIXED,',
        'R2S_CODEC_BOUNDED,',
    ]
