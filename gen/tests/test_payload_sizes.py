# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Worst-case payload and frame sizes against the reference codec.

A hypothesis strategy builds random message graphs covering every primitive
and every array mode, with bounds on both sides of each varint length. Each
case fills every field to its bound and checks the reference encoding lands
exactly on `wire.payload_size`, through both float widths, then encodes the
same fill through the generated descriptor tables and checks the decoded
frame fits `wire.frame_need`. A service wrap draws whether the graph also
travels as a call, so the per-opcode headers stay in the need.
"""

import itertools
import os
from pathlib import Path

from hypothesis import HealthCheck
from hypothesis import example
from hypothesis import given
from hypothesis import seed
from hypothesis import settings
from hypothesis import strategies as st
from hypothesis.database import DirectoryBasedExampleDatabase
from r2s_gen import bounds
from r2s_gen import descriptors
from r2s_gen import msgs
from r2s_gen import wire
from r2s_gen.reference import frames
from r2s_gen.reference import messages
from support import SEED
from support import walk_encode
from support import write_message
from support import write_service

PR_EXAMPLES = 30

# Failing examples persist here, committed, and replay on every run.
EXAMPLE_DB = Path(__file__).resolve().parent / 'payload_sizes_db'

ROOT = 'test_msgs/msg/Root'
INNER = 'test_msgs/msg/Inner'
SERVICE = 'demo_srvs/srv/Sized'

PRIMITIVES = [
    'bool',
    'byte',
    'char',
    'int8',
    'uint8',
    'int16',
    'uint16',
    'int32',
    'uint32',
    'int64',
    'uint64',
    'float32',
    'float64',
    'string',
]

# Every bound sits on a varint length change (VAR-1): 127 is the last
# one-byte length, 16383 the last two-byte one.
COUNT_BOUNDS = [1, 2, 127, 128, 255, 256, 16383, 16384]
STRING_BOUNDS = [1, 5, 127, 128, 255, 256, 16383, 16384]
FIXED_LENGTHS = [1, 2, 3, 4]
NESTED_BOUNDS = [1, 2, 3]

# A drawn graph stays emittable: its minimum struct size keeps under the
# descriptor limit (DSC-22), so the tables always build.
STRUCT_BUDGET = 60000

# The nested type bounds its strings small: boundary bounds are covered at
# the root, and a nested 16384-count would multiply them past any budget.
INNER_STRING_BOUND = 64

_MAX_VALUE = {
    'bool': True,
    'byte': 255,
    'char': 255,
    'int8': 127,
    'uint8': 255,
    'int16': 32767,
    'uint16': 65535,
    'int32': 2147483647,
    'uint32': 4294967295,
    'int64': 9223372036854775807,
    'uint64': 18446744073709551615,
    'float32': 1.5,
    'float64': 1.5,
}

_ELEMENT_BYTES = {
    'bool': 1,
    'byte': 1,
    'char': 1,
    'int8': 1,
    'uint8': 1,
    'int16': 2,
    'uint16': 2,
    'int32': 4,
    'uint32': 4,
    'float32': 4,
    'int64': 8,
    'uint64': 8,
    'float64': 8,
}

# Minimum struct bytes of the nested type: every scalar plus the string bound.
_INNER_MIN = sum(_ELEMENT_BYTES[prim] for prim in PRIMITIVES if prim != 'string')
_INNER_MIN += INNER_STRING_BOUND + 1


def _payload_examples() -> int:
    """Examples to run: R2S_PAYLOAD_EXAMPLES, or the PR default of 30."""
    raw = os.environ.get('R2S_PAYLOAD_EXAMPLES')
    if raw is None:
        return PR_EXAMPLES
    if not raw.isdigit() or int(raw) < 1:
        raise ValueError(f'R2S_PAYLOAD_EXAMPLES must be a positive integer, got {raw!r}')
    return int(raw)


def _payload_seed() -> int:
    """Seed to run with: R2S_PAYLOAD_SEED, or the fixed gen suite seed."""
    raw = os.environ.get('R2S_PAYLOAD_SEED')
    if raw is None:
        return SEED
    if not raw.isdigit():
        raise ValueError(f'R2S_PAYLOAD_SEED must be a non-negative integer, got {raw!r}')
    return int(raw)


def _tiny_field(name: str, draw) -> tuple[str, object, int]:
    """Draw a one-byte field: the fallback when the budget holds no boundary."""
    prim = draw(st.sampled_from(['bool', 'byte', 'char', 'int8', 'uint8']))
    return f'{prim} {name}', _MAX_VALUE[prim], 1


def _string_field(name: str, remaining: int, draw) -> tuple[str, object, int]:
    """Draw a string field in any mode, within `remaining` struct bytes."""
    mode = draw(st.sampled_from(['scalar', 'fixed', 'sequence']))
    if mode == 'scalar':
        bound = draw(st.sampled_from([b for b in STRING_BOUNDS if b + 1 <= remaining]))
        return f'string<={bound} {name}', b'a' * bound, bound + 1
    if mode == 'fixed':
        length = draw(st.sampled_from([n for n in FIXED_LENGTHS if n * 2 <= remaining]))
        bound = draw(st.sampled_from([b for b in STRING_BOUNDS if length * (b + 1) <= remaining]))
        return f'string<={bound}[{length}] {name}', [b'a' * bound] * length, length * (bound + 1)
    count = draw(st.sampled_from([c for c in COUNT_BOUNDS if c * 2 + 2 <= remaining]))
    bound = draw(st.sampled_from([b for b in STRING_BOUNDS if count * (b + 1) + 2 <= remaining]))
    return f'string<={bound}[<={count}] {name}', [b'a' * bound] * count, count * (bound + 1) + 2


def _prim_field(name: str, remaining: int, draw) -> tuple[str, object, int]:
    """Draw a primitive field in any mode, within `remaining` struct bytes."""
    prim = draw(st.sampled_from([p for p in PRIMITIVES if p != 'string']))
    size = _ELEMENT_BYTES[prim]
    value = _MAX_VALUE[prim]
    mode = draw(st.sampled_from(['scalar', 'fixed', 'sequence']))
    if mode == 'scalar':
        return f'{prim} {name}', value, size
    if mode == 'fixed':
        length = draw(st.sampled_from([n for n in FIXED_LENGTHS if n * size <= remaining]))
        return f'{prim}[{length}] {name}', [value] * length, length * size
    count = draw(st.sampled_from([c for c in COUNT_BOUNDS if c * size + 2 <= remaining]))
    return f'{prim}[<={count}] {name}', [value] * count, count * size + 2


def _nested_field(name: str, remaining: int, draw) -> tuple[str, object, int]:
    """Draw a nested field in any mode, within `remaining` struct bytes."""
    mode = draw(st.sampled_from(['scalar', 'fixed', 'sequence']))
    if mode == 'scalar':
        return f'{INNER} {name}', _inner_values(), _INNER_MIN
    if mode == 'fixed':
        length = draw(st.sampled_from([n for n in NESTED_BOUNDS if n * _INNER_MIN <= remaining]))
        return f'{INNER}[{length}] {name}', [_inner_values()] * length, length * _INNER_MIN
    length = draw(st.sampled_from([n for n in NESTED_BOUNDS if n * _INNER_MIN + 2 <= remaining]))
    return f'{INNER}[<={length}] {name}', [_inner_values()] * length, length * _INNER_MIN + 2


def _inner_field(prim: str) -> str:
    """Name the inner field holding one primitive: never a reserved word."""
    return f'{prim}_field'


def _inner_values() -> dict:
    """Max fill for the inner type: every primitive once, scalars only."""
    values = {_inner_field(prim): value for prim, value in _MAX_VALUE.items()}
    values[_inner_field('string')] = b'a' * INNER_STRING_BOUND
    return values


def _inner_definition() -> str:
    """The inner type definition: every primitive once, scalars only."""
    lines = []
    for prim in PRIMITIVES:
        if prim == 'string':
            lines.append(f'string<={INNER_STRING_BOUND} {_inner_field(prim)}\n')
        else:
            lines.append(f'{prim} {_inner_field(prim)}\n')
    return ''.join(lines)


@st.composite
def message_graph(draw) -> dict:
    """Draw a message graph: random fields within the struct budget, plus a service flag."""
    fields: list[tuple[str, object]] = []
    spent = 0
    for index in range(draw(st.integers(min_value=1, max_value=6))):
        name = f'f{index}'
        remaining = STRUCT_BUDGET - spent
        if remaining < 16:
            line, value, cost = _tiny_field(name, draw)
        elif remaining >= _INNER_MIN + 2 and draw(st.booleans()):
            line, value, cost = _nested_field(name, remaining, draw)
        elif draw(st.booleans()):
            line, value, cost = _string_field(name, remaining, draw)
        else:
            line, value, cost = _prim_field(name, remaining, draw)
        fields.append((line, value))
        spent += cost
    return {
        'lines': [line for line, _ in fields],
        'values': {f'f{index}': value for index, (_, value) in enumerate(fields)},
        'service': draw(st.booleans()),
    }


def _repository(tmp_path: Path, graph: dict) -> msgs.MessageRepository:
    """Build a repository holding the drawn graph, as a service or a topic type."""
    root = tmp_path / 'messages'
    write_message(root, INNER, _inner_definition())
    text = ''.join(f'{line}\n' for line in graph['lines'])
    if graph['service']:
        write_service(root, SERVICE, f'{text}---\nint32 code\n')
    else:
        write_message(root, ROOT, text)
    return msgs.MessageRepository(msg_paths=[root])


def _fills(graph: dict) -> list[tuple[str, dict]]:
    """Each entry-point type with its max-fill values."""
    if graph['service']:
        return [
            (f'{SERVICE}_Request', dict(graph['values'])),
            (f'{SERVICE}_Response', {'code': 1}),
        ]
    return [(ROOT, graph['values'])]


_CASES = itertools.count()


def _settings() -> settings:
    """Hypothesis settings: bounded examples, no deadline, committed database."""
    return settings(
        max_examples=_payload_examples(),
        deadline=None,
        database=DirectoryBasedExampleDatabase(str(EXAMPLE_DB)),
        derandomize=False,
        suppress_health_check=[HealthCheck.too_slow, HealthCheck.function_scoped_fixture],
    )


def _case_dir(tmp_path: Path) -> Path:
    """A fresh definition directory per example: tmp_path lives for the whole test."""
    case = tmp_path / f'case-{next(_CASES)}'
    case.mkdir(parents=True, exist_ok=True)
    return case


_PRINTED_RUN = False


def _print_run() -> None:
    """Print the example count and seed once, so a failure replays from the seed alone."""
    global _PRINTED_RUN
    if not _PRINTED_RUN:
        _PRINTED_RUN = True
        print(f'payload sizes: {_payload_examples()} examples, seed {_payload_seed()}')


def _check_graph(case: Path, lines: list[str], values: dict, service: bool) -> None:
    """Check one max-filled graph: sizes match, tables agree, frames fit the need."""
    repository = _repository(case, {'lines': lines, 'values': values, 'service': service})
    fills = _fills({'lines': lines, 'values': values, 'service': service})
    roots = [type_name for type_name, _ in fills]
    resolved = bounds.resolve(repository, roots, bounds={})
    table = descriptors.build(resolved, roots)
    if service:
        need = wire.frame_need('n', [], [(SERVICE, 's')], [], resolved)
        call = wire.SVC_CALL_FIXED + max(
            wire.payload_size(resolved, root, wide, {}) for root in roots for wide in (False, True)
        )
        announce = (
            wire.SVC_DECLARE_FIXED
            + wire.string_wire_size(SERVICE)
            + wire.string_wire_size('s')
            + wire.FRAME_OVERHEAD
        )
    else:
        need = wire.frame_need('n', [(ROOT, 't', False)], [], [], resolved)
        announce = (
            wire.TOPIC_FIXED
            + wire.string_wire_size(ROOT)
            + wire.string_wire_size('t')
            + wire.FRAME_OVERHEAD
        )
    assert need <= wire.FRAME_LIMIT
    for narrow in (False, True):
        for type_name, entry in fills:
            payload = messages.encode(repository, type_name, entry, narrow=narrow)
            formula = wire.payload_size(resolved, type_name, narrow, {})
            assert len(payload) == formula, (
                f'{type_name} narrow={narrow}: {len(payload)} encoded bytes, '
                f'formula says {formula}'
            )
            assert walk_encode(table, resolved, type_name, entry, narrow) == payload, (
                f'{type_name} narrow={narrow}: the generated tables encode other bytes'
            )
            frame = frames.encode(16, 7, payload)
            assert len(frame) == len(payload) + wire.FRAME_OVERHEAD
            assert frames.decode(frames.encode_wire(16, 7, payload))[2] == payload
            if not service:
                call = wire.payload_size(resolved, ROOT, narrow, {})
            assert len(frame) <= need
            assert need >= call + wire.FRAME_OVERHEAD
    hello = wire.HELLO_FIXED + wire.string_wire_size('n') + wire.FRAME_OVERHEAD
    assert need >= hello
    assert need >= announce


# covers: ENC-1, ENC-2, ENC-3, ENC-4, ENC-5, ENC-7, ENC-8, ENC-9, ENC-11, ENC-13
# covers: FRM-2, FRM-9
# The fixed seed never draws 16383, the last two-byte varint, so these
# examples pin it in both the topic and the service shape.
@example(
    graph={
        'lines': ['uint8[<=16383] a', 'string<=16383 b'],
        'values': {'a': [1] * 16383, 'b': b'a' * 16383},
        'service': False,
    }
)
@example(
    graph={
        'lines': ['uint8[<=16383] a', 'string<=16383 b'],
        'values': {'a': [1] * 16383, 'b': b'a' * 16383},
        'service': True,
    }
)
@given(graph=message_graph())
@seed(_payload_seed())
@settings(_settings())
def test_random_graph_sizes_match_the_codec(tmp_path, graph) -> None:
    _print_run()
    _check_graph(_case_dir(tmp_path), graph['lines'], graph['values'], graph['service'])


def _seed_cases() -> list:
    """Checked-in regression graphs: every boundary bound, mode and primitive."""
    string_fields = []
    string_values: dict = {}
    sequence_fields = []
    sequence_values: dict = {}
    for index, bound in enumerate(COUNT_BOUNDS):
        string_fields.append(f'string<={bound} s{index}')
        string_values[f's{index}'] = b'a' * bound
        sequence_fields.append(f'uint8[<={bound}] q{index}')
        sequence_values[f'q{index}'] = [255] * bound
    primitive_lines = [
        'bool flag',
        'byte b',
        'char c',
        'int8 i8',
        'uint8 u8',
        'int16 i16',
        'uint16 u16',
        'int32 i32',
        'uint32 u32',
        'int64 i64',
        'uint64 u64',
        'float32 f32',
        'float64 f64',
        'int32[3] fixed',
        'float64[<=5] seq',
        'string<=16[2] names',
        'string<=16[<=4] tags',
        'test_msgs/msg/Inner nested',
        'test_msgs/msg/Inner[2] nested_fixed',
        'test_msgs/msg/Inner[<=2] nested_seq',
    ]
    primitive_values: dict = {
        'flag': True,
        'b': 255,
        'c': 255,
        'i8': 127,
        'u8': 255,
        'i16': 32767,
        'u16': 65535,
        'i32': 2147483647,
        'u32': 4294967295,
        'i64': 9223372036854775807,
        'u64': 18446744073709551615,
        'f32': 1.5,
        'f64': 1.5,
        'fixed': [1, 2, 3],
        'seq': [1.5] * 5,
        'names': [b'a' * 16] * 2,
        'tags': [b'a' * 16] * 4,
        'nested': _inner_values(),
        'nested_fixed': [_inner_values()] * 2,
        'nested_seq': [_inner_values()] * 2,
    }
    return [
        ('boundary-strings', string_fields, string_values, False),
        ('boundary-sequences', sequence_fields, sequence_values, False),
        ('primitives', primitive_lines, primitive_values, False),
        (
            'service',
            ['string<=16384 text', 'uint8[<=16384] blob'],
            {'text': b'a' * 16384, 'blob': [255] * 16384},
            True,
        ),
    ]


# covers: ENC-1, ENC-2, ENC-3, ENC-4, ENC-5, ENC-7, ENC-8, ENC-9, ENC-11, ENC-13
# covers: FRM-2, FRM-9
def test_seed_graph_sizes_match_the_codec(tmp_path) -> None:
    for name, lines, values, service in _seed_cases():
        _check_graph(tmp_path / name, lines, values, service)
