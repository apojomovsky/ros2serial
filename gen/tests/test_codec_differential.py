# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The C codec against the reference over random message definitions.

A hypothesis strategy draws a random definition (every primitive, strings,
fixed and bounded arrays, two nesting levels, bounds on both sides of each
varint length), fills it with random values, and checks the real C codec
round-trips the reference payload byte-identically through generated tables
compiled on the host. A narrow NaN canonicalizes on its way back, so that
case settles for a stable fixpoint with matching semantics instead.
"""

import itertools
import os
import random
import shutil
import subprocess
from pathlib import Path

import pytest
from hypothesis import HealthCheck
from hypothesis import assume
from hypothesis import example
from hypothesis import given
from hypothesis import seed
from hypothesis import settings
from hypothesis import strategies as st
from hypothesis.database import DirectoryBasedExampleDatabase
from r2s_gen import bounds
from r2s_gen import descriptors
from r2s_gen import emit as gen_emit
from r2s_gen import msgs
from r2s_gen.reference import messages
from support import SEED
from support import matches
from support import require_core_tree
from support import write_message

PR_EXAMPLES = 30

# Failing examples persist here, committed, and replay on every run.
EXAMPLE_DB = Path(__file__).resolve().parent / 'codec_diff_db'

HARNESS = Path(__file__).resolve().parent / 'codec_diff_harness.c'

ROOT = 'test_msgs/msg/Root'
MIDDLE = 'test_msgs/msg/Middle'
INNER = 'test_msgs/msg/Inner'

CORE_SOURCES = ['codec.c', 'float.c', 'tx.c', 'rcobs.c', 'crc.c', 'varint.c']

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
# one-byte length, 128 the first two-byte one. Nested sequences stay small:
# a large inner type times a boundary count would pass the 65535-byte
# struct limit (DSC-22), so boundary counts apply to primitive fields only.
COUNT_BOUNDS = [1, 2, 127, 128, 255, 256]
STRING_BOUNDS = [1, 5, 127, 128, 255, 256]
FIXED_LENGTHS = [1, 2, 3]
NESTED_BOUNDS = [1, 2, 3]


def _diff_examples() -> int:
    """Examples to run: R2S_CODEC_DIFF_EXAMPLES, or the PR default of 30."""
    raw = os.environ.get('R2S_CODEC_DIFF_EXAMPLES')
    if raw is None:
        return PR_EXAMPLES
    if not raw.isdigit() or int(raw) < 1:
        raise ValueError(f'R2S_CODEC_DIFF_EXAMPLES must be a positive integer, got {raw!r}')
    return int(raw)


def _diff_seed() -> int:
    """Seed to run with: R2S_CODEC_DIFF_SEED, or the fixed gen suite seed."""
    raw = os.environ.get('R2S_CODEC_DIFF_SEED')
    if raw is None:
        return SEED
    if not raw.isdigit():
        raise ValueError(f'R2S_CODEC_DIFF_SEED must be a non-negative integer, got {raw!r}')
    return int(raw)


def draw_scalar(draw, name: str) -> str:
    """Draw a scalar primitive field line; strings take a bound."""
    prim = draw(st.sampled_from(PRIMITIVES))
    if prim == 'string':
        return f'string<={draw(st.sampled_from(STRING_BOUNDS))} {name}'
    return f'{prim} {name}'


@st.composite
def definition(draw) -> dict:
    """Draw a definition: an inner and middle type plus a root using both."""
    inner = [draw_scalar(draw, f'i{index}') for index in range(draw(st.integers(1, 3)))]
    inner.append(f'string<={draw(st.sampled_from(STRING_BOUNDS))} name')
    middle = [draw_scalar(draw, f'm{index}') for index in range(draw(st.integers(1, 2)))]
    middle.append(f'{INNER} inner')
    if draw(st.booleans()):
        middle.append(f'{INNER}[{draw(st.sampled_from(FIXED_LENGTHS))}] inners')
    else:
        middle.append(f'{INNER}[<={draw(st.sampled_from(NESTED_BOUNDS))}] inners')
    root = []
    for index in range(draw(st.integers(1, 6))):
        shape = draw(
            st.sampled_from(
                ['scalar', 'string', 'fixed', 'sequence', 'nested', 'nested_seq', 'middle']
            )
        )
        name = f'f{index}'
        prim = draw(st.sampled_from([p for p in PRIMITIVES if p != 'string']))
        if shape == 'scalar':
            root.append(f'{prim} {name}')
        elif shape == 'string':
            root.append(f'string<={draw(st.sampled_from(STRING_BOUNDS))} {name}')
        elif shape == 'fixed':
            root.append(f'{prim}[{draw(st.sampled_from(FIXED_LENGTHS))}] {name}')
        elif shape == 'sequence':
            root.append(f'{prim}[<={draw(st.sampled_from(COUNT_BOUNDS))}] {name}')
        elif shape == 'nested':
            root.append(f'{INNER} {name}')
        elif shape == 'nested_seq':
            root.append(f'{INNER}[<={draw(st.sampled_from(NESTED_BOUNDS))}] {name}')
        else:
            root.append(f'{MIDDLE} {name}')
    return {
        'inner': inner,
        'middle': middle,
        'root': root,
        'value_seed': draw(st.integers(min_value=0, max_value=2**32 - 1)),
    }


_INT_RANGES = {
    'int8': (-128, 127),
    'uint8': (0, 255),
    'byte': (0, 255),
    'char': (0, 255),
    'int16': (-(2**15), 2**15 - 1),
    'uint16': (0, 2**16 - 1),
    'int32': (-(2**31), 2**31 - 1),
    'uint32': (0, 2**32 - 1),
    'int64': (-(2**63), 2**63 - 1),
    'uint64': (0, 2**64 - 1),
}
_FLOAT_WIDTHS = {'float32': 4, 'float64': 8}


def _element_values(rng: random.Random, resolved: dict, field) -> object:
    """Draw one value of `field`, within its bounds: counts and lengths never exceed them."""
    kind = field.type_name
    if kind == 'bool':
        return rng.choice([True, False])
    if kind in _INT_RANGES:
        low, high = _INT_RANGES[kind]
        return rng.choice([low, high, 0 if low <= 0 else low, rng.randrange(low, high + 1)])
    if kind in _FLOAT_WIDTHS:
        # Bit patterns reach every float there is, subnormals and NaNs included.
        width = 8 * _FLOAT_WIDTHS[kind]
        pattern = rng.choice(
            [
                rng.getrandbits(width),
                0,
                1 << (width - 1),
                1,
                (1 << width) - 1,
                (1 << (width - 1)) | (1 << (width - 2)),
            ]
        )
        return {'bits': f'{pattern:0{width // 4}x}'}
    if kind == 'string':
        bound = field.string_bound or 0
        length = rng.choice([0, 1, bound, rng.randint(0, bound)])
        return bytes(rng.choice([0x01, 0x7F, 0x80, 0xFF]) for _ in range(length))
    nested = _message_values(rng, resolved, kind)
    return nested


def _message_values(rng: random.Random, resolved: dict, type_name: str) -> dict:
    """Draw a message of `type_name` with every count and length within bounds."""
    values = {}
    for field in resolved[type_name].fields:
        if field.is_array:
            if field.is_sequence:
                bound = field.array_bound or 0
                count = rng.choice([0, 1, bound, rng.randint(0, bound)])
            else:
                count = field.array_bound
            values[field.name] = [_element_values(rng, resolved, field) for _ in range(count)]
        else:
            values[field.name] = _element_values(rng, resolved, field)
    return values


def _element_upper(resolved, field) -> int:
    """A conservative upper bound for one field's struct storage, in bytes."""
    kind = field.type_name
    if kind in ('bool', 'byte', 'char', 'int8', 'uint8'):
        size = 1
    elif kind in ('int16', 'uint16'):
        size = 2
    elif kind in ('int32', 'uint32', 'float32'):
        size = 4
    elif kind in ('int64', 'uint64', 'float64'):
        size = 8
    elif kind == 'string':
        size = (field.string_bound or 0) + 1
    else:
        size = _type_upper(resolved, kind)
    if not field.is_array:
        return size
    if field.is_sequence:
        return field.array_bound * size + 2
    return field.array_bound * size


def _type_upper(resolved, type_name: str) -> int:
    """A conservative upper bound for one type's struct size, in bytes.

    Every field adds its storage plus 8 bytes of alignment slack, and the
    struct adds 8 more for its tail: no message field aligns past 8 bytes,
    so the estimate never falls short.
    """
    message = resolved[type_name]
    return sum(_element_upper(resolved, field) for field in message.fields) + 8 * (
        len(message.fields) + 1
    )


def _settings() -> settings:
    """Hypothesis settings: bounded examples, no deadline, committed database."""
    return settings(
        max_examples=_diff_examples(),
        deadline=None,
        database=DirectoryBasedExampleDatabase(str(EXAMPLE_DB)),
        derandomize=False,
        suppress_health_check=[HealthCheck.too_slow, HealthCheck.function_scoped_fixture],
    )


_PRINTED_RUN = False


def _print_run() -> None:
    """Print the example count and seed once, so a failure replays from the seed alone."""
    global _PRINTED_RUN
    if not _PRINTED_RUN:
        _PRINTED_RUN = True
        print(f'codec differential: {_diff_examples()} examples, seed {_diff_seed()}')


@pytest.fixture(scope='session')
def diff_objects(tmp_path_factory):
    """The core codec objects, built once: every example links them."""
    if shutil.which('gcc') is None:
        pytest.skip('no gcc here; an isolated build skips the C differential')
    core = require_core_tree()
    build = tmp_path_factory.mktemp('codec_diff')
    objects = []
    for source in CORE_SOURCES:
        target = build / f'{source[:-2]}.o'
        subprocess.run(
            [
                'gcc',
                '-std=c99',
                '-O1',
                '-Wall',
                '-Wextra',
                '-Werror',
                '-I',
                str(core / 'include'),
                '-DR2S_MAX_NEST=8',
                '-DR2S_MAX_FRAME=512',
                '-c',
                str(core / 'src' / source),
                '-o',
                str(target),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        objects.append(target)
    return core, objects


def _repository(case: Path, graph: dict) -> msgs.MessageRepository:
    """Build a repository holding the drawn definition."""
    root = case / 'messages'
    write_message(root, INNER, '\n'.join(graph['inner']) + '\n')
    write_message(root, MIDDLE, '\n'.join(graph['middle']) + '\n')
    write_message(root, ROOT, '\n'.join(graph['root']) + '\n')
    return msgs.MessageRepository(msg_paths=[root])


def _generated(table: descriptors.DescriptorTable, resolved: dict) -> str:
    """The structs, tables and table symbol one example compiles."""
    structs = gen_emit.emit_types(resolved, max_nest=table.max_nest)
    tables = descriptors.emit_c(table).replace('#include "r2s_generated.h"\n', '')
    return (
        f'{structs}\n{tables}\n'
        'const r2s_codec_table_t R2S_DIFF_TABLE = {\n'
        '  r2s_type_records, R2S_TYPE_COUNT, r2s_field_entries, R2S_FIELD_COUNT,\n'
        '};\n'
    )


def _compile(case: Path, core: Path, objects: list, table, resolved: dict, out_cap: int) -> Path:
    """Compile the generated tables with the harness against the core objects."""
    words = (max(_type_upper(resolved, name) for name in table.index_of) + 7) // 8
    (case / 'gen_tables.c').write_text(_generated(table, resolved), encoding='utf-8')
    binary = case / 'codec_diff_harness'
    subprocess.run(
        [
            'gcc',
            '-std=c99',
            '-O1',
            '-Wall',
            '-Wextra',
            '-Werror',
            '-I',
            str(core / 'include'),
            f'-DSTORAGE_WORDS={words}',
            f'-DOUT_CAP={out_cap}',
            str(case / 'gen_tables.c'),
            str(HARNESS),
            *[str(obj) for obj in objects],
            '-o',
            str(binary),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return binary


def _check_round_trip(
    binary: Path,
    case: Path,
    repository,
    root_index: int,
    type_name: str,
    values: dict,
    narrow: bool,
) -> None:
    """The C codec decodes the reference payload and re-encodes its bytes."""
    payload = messages.encode(repository, type_name, values, narrow=narrow)
    assume(len(payload) <= 65535)
    payload_file = case / f'payload_{1 if narrow else 0}.bin'
    payload_file.write_bytes(payload)
    out2 = case / f'out2_{1 if narrow else 0}.bin'
    out3 = case / f'out3_{1 if narrow else 0}.bin'
    run = subprocess.run(
        [
            str(binary),
            str(root_index),
            '1' if narrow else '0',
            str(payload_file),
            str(out2),
            str(out3),
        ],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert run.returncode == 0, f'narrow={narrow}: harness says {run.stderr.strip()}'
    if out2.read_bytes() == payload:
        return
    assert narrow, f'narrow={narrow}: the C re-encode differs from the reference payload'
    decoded = messages.decode(repository, type_name, out2.read_bytes(), narrow=narrow)
    assert matches(repository, type_name, values, decoded, narrow=narrow), (
        values,
        decoded,
    )
    assert out3.read_bytes() == out2.read_bytes(), 'the C re-encode is no fixpoint'


_CASES = itertools.count()


def _case_dir(tmp_path: Path) -> Path:
    """A fresh definition directory per example: tmp_path lives for the whole test."""
    case = tmp_path / f'case-{next(_CASES)}'
    case.mkdir(parents=True, exist_ok=True)
    return case


# covers: ENC-1, ENC-2, ENC-3, ENC-4, ENC-5, ENC-7, ENC-8, ENC-9, ENC-11, ENC-13
@example(
    graph={
        'inner': ['int32 code', 'string<=16 label'],
        'middle': ['uint8 tag', 'test_msgs/msg/Inner inner', 'test_msgs/msg/Inner[<=2] inners'],
        'root': [
            'uint8[<=127] counts',
            'string<=128 name',
            'float64 measure',
            'test_msgs/msg/Inner single',
            'test_msgs/msg/Middle wrapped',
        ],
        'value_seed': SEED,
    }
)
@given(graph=definition())
@seed(_diff_seed())
@settings(_settings())
def test_c_codec_round_trips_random_definitions(tmp_path, diff_objects, graph) -> None:
    _print_run()
    core, objects = diff_objects
    case = _case_dir(tmp_path)
    repository = _repository(case, graph)
    resolved = bounds.resolve(repository, [ROOT], bounds={})
    table = descriptors.build(resolved, [ROOT])
    values = _message_values(random.Random(graph['value_seed']), resolved, ROOT)
    payloads = {
        narrow: messages.encode(repository, ROOT, values, narrow=narrow)
        for narrow in (False, True)
    }
    assume(all(len(payload) <= 65535 for payload in payloads.values()))
    binary = _compile(
        case, core, objects, table, resolved, max(len(payload) for payload in payloads.values())
    )
    for narrow in (False, True):
        _check_round_trip(binary, case, repository, table.index_of[ROOT], ROOT, values, narrow)
