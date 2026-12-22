# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
C emission: the topic table, publish wrappers, dispatch and limits.

`emit` holds the structs and `descriptors` the codec tables; this module holds
everything the topic list adds. User topic IDs run from 16 in configuration
order, each topic names its type by the descriptor index the depth-first walk
fixed, and the frame limit is the wire need `generate` shares with `bundle`.
`generate` composes all three into the firmware's header and source pair.
"""

from __future__ import annotations

import hashlib
import os
from collections.abc import Mapping
from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING

from r2s_gen import descriptors
from r2s_gen import emit
from r2s_gen import escaping
from r2s_gen import msgs
from r2s_gen import typehash
from r2s_gen import wire
from r2s_gen.bounds import ResolvedMessage
from r2s_gen.escaping import c_identifier
from r2s_gen.msgs import MessageError
from r2s_gen.msgs import canonical_type_name
from r2s_gen.version import __version__

if TYPE_CHECKING:
    from r2s_gen.config import Config
    from r2s_gen.msgs import MessageRepository

FIRST_USER_TOPIC_ID = 16
LAST_USER_TOPIC_ID = 255
MAX_USER_TOPICS = LAST_USER_TOPIC_ID - FIRST_USER_TOPIC_ID + 1
DEFAULT_TOPIC_MAX_COUNT = 16

_DIRECTION_FLAGS = {'pub': 0x00, 'sub': 0x01}
_QOS_FLAGS = {'best_effort': 0x00, 'keep_latest': 0x04, 'reliable': 0x08}
_NARROW_FLAG = 0x02


@dataclass(frozen=True)
class TopicEntry:
    """One row of the topic table: the topic and the facts the firmware announces."""

    name: str
    type_name: str
    direction: str
    c_name: str
    topic_id: int
    type_index: int
    flags: int
    type_hash: bytes


@dataclass(frozen=True)
class TopicTable:
    """The node's topic table: its entries, the frame limit, and the need it guards."""

    node: str
    entries: tuple[TopicEntry, ...]
    max_frame: int
    frame_need: int


_TAKEN = frozenset(
    {
        # The generated file's own publish helper, which a wrapper would
        # otherwise redefine.
        'one',
        # A C keyword is no identifier in the receive union, so no topic
        # takes one even when only its publish wrapper would compile. The
        # underscore keywords sit with the rest: _Bool, _Complex and
        # _Imaginary are C99, the others C11, and _Pragma is an operator.
        'auto',
        'break',
        'case',
        'char',
        'const',
        'continue',
        'default',
        'do',
        'double',
        'else',
        'enum',
        'extern',
        'float',
        'for',
        'goto',
        'if',
        'inline',
        'int',
        'long',
        'register',
        'restrict',
        'return',
        'short',
        'signed',
        'sizeof',
        'static',
        'struct',
        'switch',
        'typedef',
        'union',
        'unsigned',
        'void',
        'volatile',
        'while',
        '_Alignas',
        '_Alignof',
        '_Atomic',
        '_Bool',
        '_Complex',
        '_Generic',
        '_Imaginary',
        '_Noreturn',
        '_Pragma',
        '_Static_assert',
        '_Thread_local',
    }
)


def check_collisions(
    names: Sequence[str], source: str, section: str = 'topics', kind: str = 'topic'
) -> None:
    """Reject names that map onto the same C identifier, naming both entries."""
    seen: dict[str, str] = {}
    for index, name in enumerate(names):
        ident = c_identifier(name)
        key = ident.upper()
        if key in seen:
            if seen[key] != name:
                raise MessageError(
                    f'{source}: {section}[{index}].name',
                    f"{kind} name '{name}' collides with '{seen[key]}' as C identifier '{ident}'",
                    f'rename one of the {kind}s',
                )
        else:
            seen[key] = name
        if kind == 'topic' and ident in _TAKEN:
            raise MessageError(
                f'{source}: {section}[{index}].name',
                f"topic name '{name}' has no C identifier the generated file can use "
                f"('{ident}' is taken)",
                'rename the topic',
            )


def check_non_empty(names: Sequence[str], source: str) -> None:
    """Reject an empty topic list: a node with no topics has nothing to announce."""
    if not names:
        raise MessageError(
            f'{source}: topics',
            'a node with no topics has nothing to announce',
            'add at least one topic',
        )


def build(
    config: Config,
    resolved: Mapping[str, ResolvedMessage],
    repository: MessageRepository,
    table: descriptors.DescriptorTable | None = None,
    source: str = 'r2s.yaml',
) -> TopicTable:
    """
    Build the topic table for `config`: IDs, flags, hashes and the frame limit.

    :param config: the validated configuration.
    :param resolved: the resolved messages.
    :param repository: the messages to resolve from.
    :param table: the descriptor table, built when missing.
    :param source: the file the errors name.
    :return: the topic table.
    :raises MessageError: if a topic breaks a rule named above.
    """
    names = [topic.name for topic in config.topics]
    check_non_empty(names, source)
    check_collisions(names, source)
    if len(names) > MAX_USER_TOPICS:
        raise MessageError(
            f'{source}: topics',
            f'{len(names)} topics exceed the {MAX_USER_TOPICS} user topic IDs'
            f' ({FIRST_USER_TOPIC_ID} to {LAST_USER_TOPIC_ID})',
            'remove some topics',
        )
    roots = [canonical_type_name(topic.type_name) for topic in config.topics]
    if table is None:
        table = descriptors.build(resolved, roots)
    entries = tuple(
        TopicEntry(
            name=topic.name,
            type_name=canonical_type_name(topic.type_name),
            direction=topic.direction,
            c_name=c_identifier(topic.name),
            topic_id=FIRST_USER_TOPIC_ID + position,
            type_index=table.index_of[canonical_type_name(topic.type_name)],
            flags=_flags(topic.direction, topic.qos, topic.narrow_float64),
            type_hash=_hash(repository, topic.type_name),
        )
        for position, topic in enumerate(config.topics)
    )
    need = wire.frame_need(
        config.node,
        [(entry.type_name, entry.name, entry.flags & _NARROW_FLAG != 0) for entry in entries],
        [(canonical_type_name(service.type_name), service.name) for service in config.services],
        [(canonical_type_name(action.type_name), action.name) for action in config.actions],
        resolved,
    )
    return TopicTable(
        node=config.node,
        entries=entries,
        max_frame=_max_frame(config, need, source),
        frame_need=need,
    )


def _flags(direction: str, qos: str, narrow: bool) -> int:
    """Return the announced CTL-4 flags without the bit the build forces (ENC-12)."""
    flags = _DIRECTION_FLAGS[direction] | _QOS_FLAGS[qos]
    if narrow:
        flags |= _NARROW_FLAG
    return flags


def _hash(repository: MessageRepository, type_name: str) -> bytes:
    """Return the first 8 bytes of the type's RIHS01 hash, as CTL-12 carries them."""
    digest = typehash.type_hash(repository, type_name)
    return bytes.fromhex(digest[len('RIHS01_') :])[:8]


def _max_frame(config: Config, need: int, source: str) -> int:
    """Return the build's frame limit: the override wins once it covers the need."""
    if need > wire.FRAME_LIMIT:
        raise MessageError(
            f'{source}: topics',
            f'the configuration needs a max_frame of {need}, past the protocol limit '
            f'of {wire.FRAME_LIMIT}',
            'shrink a bound or split the topics',
        )
    override = config.max_frame
    if override is None:
        return need
    if override > wire.FRAME_LIMIT:
        raise MessageError(
            f'{source}: limits.max_frame',
            f'max_frame {override} exceeds the protocol limit of {wire.FRAME_LIMIT}',
            'lower it',
        )
    if override < need:
        raise MessageError(
            f'{source}: limits.max_frame',
            f'max_frame {override} is below the {need} the configuration needs',
            'raise it',
        )
    return override


def _indent_of(line: str) -> str:
    """Return the leading spaces of a line."""
    return line[: len(line) - len(line.lstrip(' '))]


def _cont_for(first: str) -> str:
    """Return the continuation indent uncrustify uses: one level past the line."""
    return _indent_of(first) + '  '


def _arg_text(arg) -> str:
    """Render the source of an argument: plain text, or head(inner)tail for a call."""
    if isinstance(arg, str):
        return arg
    head, sub, tail = arg
    return f'{head}({", ".join(sub)}){tail}'


def _flush(lines: list, line: str) -> None:
    """Append a built line, unless it holds nothing but its indent."""
    if line.strip():
        lines.append(line)


def _split_member(arg: str) -> tuple | None:
    """Split an address-of-member argument as (receiver, member), else None."""
    head, dot, member = arg.partition('.')
    if not dot or not head.startswith('&') or not member:
        return None
    if '(' in arg or ')' in arg:
        return None
    return head, member


def _fill(start: str, cont: str, args: list, last: str, limit: int) -> list:
    """Greedy bin-pack of args; a member access splits when it fits nowhere whole."""
    lines: list = []
    line = start
    fresh = True
    for position, arg in enumerate(args):
        comma = ',' if position < len(args) - 1 else ''
        rest = last if position == len(args) - 1 else ''
        text = _arg_text(arg) + comma
        gap = '' if fresh else ' '
        if len(line) + len(gap) + len(text) + len(rest) <= limit:
            line += gap + text + rest
            fresh = False
            continue
        if len(cont) + len(text) + len(rest) <= limit:
            _flush(lines, line)
            line = cont + text + rest
            fresh = False
            continue
        member = _split_member(arg) if isinstance(arg, str) else None
        if member is not None:
            if line.endswith('(') or fresh or cont == '    ':
                if not line.endswith('('):
                    _flush(lines, line)
                    lines.append(cont + member[0] + '.')
                else:
                    lines.append(line + member[0] + '.')
                line = cont + member[1] + comma + rest
            else:
                _flush(lines, line)
                lines.append(cont + member[0] + '.')
                line = cont + '  ' + member[1] + comma + rest
            fresh = False
            continue
        if not isinstance(arg, str):
            head, sub, tail = arg
            opener = head + '('
            if not fresh and len(line) + 1 + len(opener) <= limit:
                head_start = line + ' ' + opener
            else:
                _flush(lines, line)
                head_start = cont + opener
            inner = _call_lines(head_start, sub, ')' + tail + comma + rest, limit, cont)
            lines.extend(inner[:-1])
            line = inner[-1]
            fresh = False
            continue
        _flush(lines, line)
        line = cont + text + rest
        fresh = False
    lines.append(line)
    return lines


def _call_lines(first: str, args: list, last: str, limit: int = 100, cont=None) -> list:
    """
    Wrap a call the way uncrustify wraps one.

    A single line when it fits, else broken after the paren with the
    arguments packed greedily one level past the line. A head that alone
    overflows splits between the name and the paren instead.
    """
    if cont is None:
        cont = _cont_for(first)
    single = first + ', '.join(_arg_text(arg) for arg in args) + last
    if len(single) <= limit:
        return [single]
    if len(first) > limit:
        if not first.endswith('('):
            raise MessageError(
                'topics._call_lines',
                'the overflowing head does not end with an opening paren',
                'regenerate the sources',
            )
        new_first = _indent_of(first) + '('
        return [first[:-1], *_fill(new_first, cont, args, last, limit)]
    return [first, *_fill(cont, cont, args, last, limit)]


def _switch_call_lines(first: str, args: list, limit: int = 100) -> list:
    """
    Wrap a switch on a call the way uncrustify wraps one.

    A single line when it fits, else the call packed like _call_lines with
    its closes hugging the last argument and the brace on its own line.
    """
    single = first + ', '.join(_arg_text(arg) for arg in args) + ')) {'
    if len(single) <= limit:
        return [single]
    cont = _cont_for(first)
    return [first, *_fill(cont, cont, args, '))', limit), _indent_of(first) + '{']


def _decl_lines(ret: str, name: str, params: str, last: str, limit: int = 100) -> list:
    """
    Wrap a declaration the way uncrustify wraps one.

    A single line when it fits, else broken after the paren with the
    parameters one level past the line. A head that alone overflows keeps
    the name on its own line with the paren opening the parameters.
    """
    if len(f'{ret} {name}({params}){last}') <= limit:
        return [f'{ret} {name}({params}){last}']
    head = f'{ret} {name}('
    if len(head) <= limit:
        return [head, f'  {params}){last}']
    if len(f'{name}(') <= limit:
        return [ret, f'{name}(', f'  {params}){last}']
    return [ret, name, f'  ({params}){last}']


def _assign_lines(indent: str, lhs: str, head: str, arg: str, last: str, limit: int = 100) -> list:
    """
    Wrap an assignment the way uncrustify wraps one.

    Unbroken, then after the equals sign, then after the call paren.
    """
    if len(f'{indent}{lhs} = {head}{arg}{last}') <= limit:
        return [f'{indent}{lhs} = {head}{arg}{last}']
    cont = indent + '  '
    return [f'{indent}{lhs} =', *_call_lines(f'{cont}{head}', [arg], last, limit, cont)]


def _reset_lines(c_name: str, ctype: str, limit: int = 100) -> list[str]:
    """
    Wrap a dispatch slot reset the way uncrustify wraps one.

    A single line when it fits, else the member access split after its
    dot with the equals sign and the value one level past the line.
    """
    single = f'        r2s_rx_buf.{c_name} = ({ctype}) {{0}};'
    if len(single) <= limit:
        return [single]
    return [
        '        r2s_rx_buf.',
        f'        {c_name}',
        '          =',
        f'          ({ctype}) {{0}};',
    ]


def _member_lines(indent: str, kind: str, name: str, last: str = ';', limit: int = 100) -> list:
    """Wrap a struct member the way uncrustify wraps one: after the type."""
    if len(f'{indent}{kind} {name}{last}') <= limit:
        return [f'{indent}{kind} {name}{last}']
    return [f'{indent}{kind}', f'{indent}  {name}{last}']


def _string_chunks(content: str, cap: int) -> list:
    """
    Split content into string pieces.

    Longest prefix ending after a non-alphanumeric.
    """
    piece = content[:cap]
    cut = len(piece)
    for at in range(len(piece), 0, -1):
        if not piece[at - 1].isalnum():
            cut = at
            break
    if cut >= len(content):
        cut = min(len(content) - 1, cap)
    return [content[:cut], content[cut:]]


def _string_row(indent: str, content: str, last: str, limit: int = 100) -> list:
    """Split a table string row across lines: never touch the literal text."""
    literal = escaping.c_string(content)
    if len(f'{indent}{literal}{last}') <= limit:
        return [f'{indent}{literal}{last}']
    cap = limit - len(indent) - 2
    final = cap - len(last)
    chunks: list = []
    rest = content
    while len(rest) > final:
        head, rest = _string_chunks(rest, cap)
        chunks.append(head)
    chunks.append(rest)
    escaped = [escaping.c_string(chunk)[1:-1] for chunk in chunks]
    rows = [f'{indent}"{escaped[0]}"']
    rows.extend(f'{indent}"{chunk}"' for chunk in escaped[1:-1])
    rows.append(f'{indent}"{escaped[-1]}"{last}')
    return rows


def _define_lines(name: str, value: str, limit: int = 100) -> list:
    """
    Emit a define: one line within the limit, else the value on its own line.

    A head past the limit breaks after the define first.
    """
    if len(f'#define {name} {value}') <= limit:
        return [f'#define {name} {value}']
    if len(f'#define {name}') > limit:
        return ['#define \\', f'  {name} \\', f'  {value}']
    return [f'#define {name} \\', f'  {value}']


def _comment_lines(first: str, cont: str, last: str, text: str, limit: int = 100) -> list:
    """Greedy word fill of a comment paragraph, first word always placed."""
    words = text.split(' ')
    rows: list = []
    line = first
    fresh = True
    for position, word in enumerate(words):
        ending = last if position == len(words) - 1 else ''
        if fresh:
            line += word
            fresh = False
        elif len(line) + 1 + len(word) + len(ending) <= limit:
            line += ' ' + word
        else:
            rows.append(line)
            line = cont + word
    rows.append(line + last)
    return rows


def _doc_lines(template: list, text: str, limit: int = 100) -> list:
    """
    Refill a doc comment greedily when the template overflows.

    Uncrustify leaves comments alone, so the refill is stable wherever the
    comment lands.
    """
    if all(len(row) <= limit for row in template):
        return template
    return _comment_lines('/* ', ' * ', ' */', text, limit)


def emit_h(table: TopicTable) -> str:
    """Emit the topic section of the generated header: limits, IDs, the table and the wrappers."""
    lines = [
        '/* Topics in configuration order: user IDs run from 16 (FRM-3), each',
        ' * topic names its type by the descriptor index the depth-first walk',
        ' * fixed (DSC-11), and the flags carry direction, narrow, keep-latest',
        ' * and reliable (CTL-4) without the narrow bit the build forces. */',
        '',
        f'#define R2S_TOPIC_COUNT {len(table.entries)}u',
        '#ifndef R2S_MAX_FRAME',
        f'#define R2S_MAX_FRAME {table.max_frame}u',
        '#endif',
        '/* A stray build flag below the configuration need fails here naming',
        ' * R2S_FRAME_NEED, instead of silently dropping what does not fit. */',
        f'#define R2S_FRAME_NEED {table.frame_need}u',
        '#if R2S_MAX_FRAME < R2S_FRAME_NEED',
        '#error R2S_MAX_FRAME is below R2S_FRAME_NEED',
        '#endif',
    ]
    if len(table.entries) > DEFAULT_TOPIC_MAX_COUNT:
        lines.extend(
            [
                '#ifndef R2S_TOPIC_MAX_COUNT',
                f'#define R2S_TOPIC_MAX_COUNT {len(table.entries)}u',
                '#endif',
            ]
        )
    lines.extend(
        [
            '',
            '#include "r2s/r2s_codec.h"',
            '#include "r2s/r2s_port.h"',
            '#include "r2s/r2s_session.h"',
            '#include "r2s/r2s_topics.h"',
            '',
        ]
    )
    for entry in table.entries:
        lines.extend(_define_lines(f'R2S_TOPIC_{entry.c_name.upper()}_ID', f'{entry.topic_id}u'))
    for entry in table.entries:
        lines.extend(
            _define_lines(f'R2S_TOPIC_{entry.c_name.upper()}_TYPE', f'{entry.type_index}u')
        )
    for entry in table.entries:
        if entry.direction == 'pub':
            name = escaping.c_comment_text(entry.name)
            lines.extend(
                [
                    '',
                    *_doc_lines(
                        [
                            f'/* Publishes on {name}. Fails with the not-connected error while',
                            ' * announcing, with the rejected error when the host did not accept',
                            ' * the topic, and with the bounds error when the message does not',
                            ' * fit, sending nothing in each case. */',
                        ],
                        f'Publishes on {name}. Fails with the not-connected error while '
                        'announcing, with the rejected error when the host did not accept '
                        'the topic, and with the bounds error when the message does not '
                        'fit, sending nothing in each case.',
                    ),
                    *_decl_lines(
                        'r2s_status_t',
                        f'r2s_publish_{entry.c_name}',
                        f'const {emit._c_name(entry.type_name)} *msg',
                        ';',
                    ),
                ]
            )
    for entry in table.entries:
        if entry.direction == 'sub':
            name = escaping.c_comment_text(entry.name)
            lines.extend(
                [
                    '',
                    *_doc_lines(
                        [
                            f'/* Handles {name}; the application implements it. Dispatch calls',
                            ' * it from r2s_spin_some(), never from inside a publish. */',
                        ],
                        f'Handles {name}; the application implements it. Dispatch calls '
                        'it from r2s_spin_some(), never from inside a publish.',
                    ),
                    *_decl_lines(
                        'void',
                        f'r2s_on_{entry.c_name}',
                        f'const {emit._c_name(entry.type_name)} *msg',
                        ';',
                    ),
                ]
            )
    lines.extend(
        [
            '',
            '/* The announced topics and the descriptor table the wrappers encode',
            ' * with; a board that renames topics at launch copies this table. */',
            'extern const r2s_topic_t R2S_FLASH r2s_topics[R2S_TOPIC_COUNT];',
            'extern const r2s_codec_table_t r2s_generated_table;',
        ]
    )
    return '\n'.join(lines)


def emit_c(table: TopicTable) -> str:
    """Emit the topic section of the generated source: the tables, the wrappers and dispatch."""
    lines = [
        '',
        '#include <float.h>',
        '',
        '#include "r2s/r2s.h"',
        '#include "r2s/r2s_error.h"',
        '#include "r2s/r2s_framer.h"',
        '#include "r2s/r2s_session.h"',
        '#include "r2s/r2s_tx.h"',
        '',
        '/* A build whose double is 32 bits travels narrow on every topic (ENC-12). */',
        '#if DBL_MANT_DIG == FLT_MANT_DIG',
        '#define R2S_NARROW_FLAG 0x02u',
        '#else',
        '#define R2S_NARROW_FLAG 0x00u',
        '#endif',
        '',
        '/* The announced topics (CTL-4, CTL-12): the hashes are the first 8 bytes',
        " * of each type's RIHS01 hash, and R2S_NARROW_FLAG carries ENC-12. */",
        'const r2s_topic_t R2S_FLASH r2s_topics[R2S_TOPIC_COUNT] = {',
    ]
    for entry in table.entries:
        digest = ', '.join(f'0x{byte:02x}u' for byte in entry.type_hash)
        head = f'  {{R2S_TOPIC_{entry.c_name.upper()}_ID,'
        body = [
            f'    (uint8_t)(0x{entry.flags:02x}u | R2S_NARROW_FLAG),',
            f'    {{{digest}}},',
            *_string_row('    ', entry.type_name, ','),
        ]
        if len(head) <= 100:
            lines.extend([head, *body, *_string_row('    ', entry.name, '},')])
        else:
            lines.extend(
                ['  {', f'    R2S_TOPIC_{entry.c_name.upper()}_ID,', *body]
                + _string_row('    ', entry.name, '')
                + ['  },']
            )
    lines.extend(
        [
            '};',
            '',
            'const r2s_codec_table_t r2s_generated_table = {',
            '  r2s_type_records,',
            '  R2S_TYPE_COUNT,',
            '  r2s_field_entries,',
            '  R2S_FIELD_COUNT,',
            '};',
        ]
    )
    if any(entry.direction == 'pub' for entry in table.entries):
        lines.extend(
            [
                '',
                '/* One publish path for every wrapper: measures the payload, reserves',
                ' * its wire form, then streams it, so a failed publish writes nothing. */',
                'static r2s_status_t r2s_publish_one(uint8_t topic_id, uint8_t '
                'index, uint16_t type, const void *msg)',
                '{',
                '  r2s_codec_out_t out = {NULL, 0u, 0u, 0u};',
                '  uint8_t narrow;',
                '  uint8_t field = 0xFFu;',
                '  uint8_t seq;',
                '  int8_t rc;',
                '',
                '  if (r2s_connected() == 0u) {',
                '    r2s_error_note(R2S_ERROR_NOT_CONNECTED, topic_id, 0xFFu, 1u);',
                '    return R2S_ERR_NOT_CONNECTED;',
                '  }',
                '  if (index == 0xFFu) {',
                '    return R2S_ERR_NOT_REGISTERED;',
                '  }',
                '  if (r2s_session_topic_status(index) != 0u) {',
                '    return R2S_ERR_TOPIC_REJECTED;',
                '  }',
                '  narrow = (uint8_t)(r2s_session_topic_flags(index) & 0x02u);',
                '  rc = r2s_codec_encode(&r2s_generated_table, type, msg, narrow, &out, &field);',
                '  if (rc != R2S_OK) {',
                '    return rc;',
                '  }',
                '  seq = r2s_session_tx_seq(index);',
                '  rc = r2s_tx_begin(topic_id, seq, out.len);',
                '  if (rc != R2S_OK) {',
                '    if (rc == R2S_ERR_TX_BUSY) {',
                '      r2s_error_note(R2S_ERROR_TX_BUSY, topic_id, 0xFFu, 1u);',
                '    }',
                '    return rc;',
                '  }',
                '  r2s_session_advance_tx_seq(index);',
                '  out.to_tx = 1u;',
                '  out.len = 0u;',
                '  (void)r2s_codec_encode(&r2s_generated_table, type, msg, narrow, &out, &field);',
                '  (void)r2s_tx_end();',
                '  return R2S_OK;',
                '}',
            ]
        )
    for entry in table.entries:
        if entry.direction == 'pub':
            lines.extend(
                [
                    '',
                    *_decl_lines(
                        'r2s_status_t',
                        f'r2s_publish_{entry.c_name}',
                        f'const {emit._c_name(entry.type_name)} *msg',
                        '',
                    ),
                    '{',
                    *_call_lines(
                        '  return r2s_publish_one(',
                        [
                            f'R2S_TOPIC_{entry.c_name.upper()}_ID',
                            (
                                'r2s_session_find_topic',
                                [f'R2S_TOPIC_{entry.c_name.upper()}_ID'],
                                '',
                            ),
                            f'R2S_TOPIC_{entry.c_name.upper()}_TYPE',
                            'msg',
                        ],
                        ');',
                    ),
                    '}',
                ]
            )
    subs = [entry for entry in table.entries if entry.direction == 'sub']
    if subs:
        lines.extend(
            [
                '',
                '/* One receive buffer shared by every subscription: only one dispatch',
                ' * runs at a time, so one slot is enough. */',
                'typedef union r2s_rx_buf {',
            ]
        )
        for entry in subs:
            lines.extend(_member_lines('  ', emit._c_name(entry.type_name), entry.c_name))
        lines.extend(
            [
                '} r2s_rx_buf_t;',
                '',
                'static r2s_rx_buf_t r2s_rx_buf;',
                '',
                '/* Decodes the subscribed topics into the buffer above and calls the',
                " * handler of the frame's topic; the slot resets before each decode,",
                ' * so a shorter message reads clean; anything else is refused and counted. */',
                'void r2s_codec_dispatch(uint8_t topic_id, uint8_t seq, const uint8_t '
                '*payload, uint16_t len)',
                '{',
                '  uint8_t index;',
                '  uint8_t narrow;',
                '  uint8_t field = 0xFFu;',
                '',
                '  switch (topic_id) {',
            ]
        )
        for entry in subs:
            macro = entry.c_name.upper()
            case_head = f'    case R2S_TOPIC_{macro}_ID: {{'
            case_lines = (
                [case_head]
                if len(case_head) <= 100
                else ['    case', f'      R2S_TOPIC_{macro}_ID', '      : {']
            )
            lines.extend(
                [
                    *case_lines,
                    *_assign_lines(
                        '        ',
                        'index',
                        'r2s_session_find_topic(',
                        f'R2S_TOPIC_{macro}_ID',
                        ');',
                    ),
                    '        if (index == 0xFFu || r2s_session_topic_status(index) != 0u) {',
                    '          r2s_framer_count_refused();',
                    '          return;',
                    '        }',
                    '        narrow = (uint8_t)(r2s_session_topic_flags(index) & 0x02u);',
                    '        (void)r2s_session_note_rx_seq(index, seq);',
                    *_reset_lines(entry.c_name, emit._c_name(entry.type_name)),
                    *_switch_call_lines(
                        '        switch (r2s_codec_decode(',
                        [
                            '&r2s_generated_table',
                            f'R2S_TOPIC_{macro}_TYPE',
                            'payload',
                            'len',
                            'narrow',
                            f'&r2s_rx_buf.{entry.c_name}',
                            '&field',
                        ],
                    ),
                    '          case R2S_OK:',
                    '            break;',
                    '          case R2S_ERR_BOUNDS:',
                    '            r2s_error_note(R2S_ERROR_BOUND, topic_id, field, 1u);',
                    '            r2s_framer_count_refused();',
                    '            return;',
                    '          default:',
                    '            r2s_framer_count_refused();',
                    '            return;',
                    '        }',
                    '        r2s_dispatch_enter();',
                    *_call_lines(
                        f'        r2s_on_{entry.c_name}(',
                        [f'&r2s_rx_buf.{entry.c_name}'],
                        ');',
                    ),
                    '        r2s_dispatch_exit();',
                    '        return;',
                    '      }',
                ]
            )
        lines.extend(
            [
                '    default: {',
                '        if (r2s_session_find_topic(topic_id) == 0xFFu) {',
                '          r2s_error_note(R2S_ERROR_UNKNOWN_TOPIC, topic_id, 0xFFu, 1u);',
                '        }',
                '        r2s_framer_count_refused();',
                '        return;',
                '      }',
                '  }',
                '}',
            ]
        )
    else:
        lines.extend(
            [
                '',
                '/* No subscriptions: every user frame is refused and counted, and a frame',
                ' * for no configured topic names an unknown id. */',
                'void r2s_codec_dispatch(uint8_t topic_id, uint8_t seq, const uint8_t '
                '*payload, uint16_t len)',
                '{',
                '  (void)seq;',
                '  (void)payload;',
                '  (void)len;',
                '  if (r2s_session_find_topic(topic_id) == 0xFFu) {',
                '    r2s_error_note(R2S_ERROR_UNKNOWN_TOPIC, topic_id, 0xFFu, 1u);',
                '  }',
                '  r2s_framer_count_refused();',
                '}',
            ]
        )
    lines.append('')
    return '\n'.join(lines)


def config_hash(loaded: Config, sources: Mapping[str, msgs.TypeSource] | None = None) -> str:
    """16 hex characters over the whole validated config, so any edit moves it."""
    lines = [
        loaded.node,
        loaded.distro,
        loaded.handshake,
        loaded.tier,
        ' '.join(loaded.features),
    ]
    lines += [
        f'{topic.name} {topic.type_name} {topic.direction} {topic.qos} {int(topic.narrow_float64)}'
        for topic in loaded.topics
    ]
    lines += [f'{service.name} {service.type_name} {service.role}' for service in loaded.services]
    lines += [f'{action.name} {action.type_name}' for action in loaded.actions]
    lines += [f'{key} {loaded.bounds[key]}' for key in sorted(loaded.bounds)]
    lines.append(str(loaded.max_frame))
    # The banner names a config, so a definition the ambient prefixes shadow
    # must move it: each resolved type joins with where it came from.
    entries = sources or {}
    for name in sorted(entries):
        source = entries[name]
        lines.append(f'{name} {source.kind} {source.package} {source.sha256}')
    return hashlib.sha256('\n'.join(lines).encode('utf-8')).hexdigest()[:16]


SOURCES_MANIFEST = 'r2s_sources.txt'


def render_manifest(stamp: str, sources: Mapping[str, msgs.TypeSource]) -> str:
    """Render the type sources manifest: the stamp plus one row per resolved type."""
    lines = [stamp, 'type kind package sha256']
    for name in sorted(sources):
        source = sources[name]
        lines.append(f'{name} {source.kind} {source.package} {source.sha256}')
    return '\n'.join(lines) + '\n'


def display_source(
    source: str, source_root: str | None = None, source_label: str | None = None
) -> str:
    """Name the config for a banner: the label, a root-relative path, or the basename.

    Banners carry no absolute checkout layout, so the same config generates
    byte-identical files from any directory. A label wins verbatim as the
    caller's explicit choice; a root names the config relative to it, falling
    back to the basename outside it.

    :param source: the config path the errors name.
    :param source_root: the directory the banner shows the config relative to.
    :param source_label: the name the banner shows for the config.
    :return: the text the banner names.
    """
    if source_label:
        return source_label
    if source_root:
        relative = os.path.relpath(source, source_root)
        if relative != os.pardir and not relative.startswith(os.pardir + os.sep):
            return relative
    return os.path.basename(source)


def banner(prefix: str, source: str, digest: str) -> str:
    """Render the file banner naming the generator version, the source config and its hash."""
    safe = escaping.c_comment_text(source)
    return (
        f'{prefix} Generated by r2s-gen {__version__} from {safe} (config {digest}); do not edit.'
    )


def _stamped(text: str, source: str, digest: str) -> str:
    """Stamp the emitted file with its banner naming the config it came from."""
    first, rest = text.split('\n', 1)
    if not first.startswith('/* Generated by r2s-gen '):
        raise MessageError(
            source,
            'the stamped text does not start with the generated banner',
            'regenerate the sources',
        )
    return banner('/*', source, digest) + ' */\n' + rest


def generate(
    config: Config,
    resolved: Mapping[str, ResolvedMessage],
    repository: MessageRepository,
    source: str = 'r2s.yaml',
    *,
    source_root: str | None = None,
    source_label: str | None = None,
    sources: Mapping[str, msgs.TypeSource] | None = None,
) -> tuple[str, str]:
    """Generate the firmware's header and source pair for `config`, descriptors first.

    The banner names the display form of the config path, so the same config
    generates byte-identical files from any directory; errors name the path.
    The digest covers where each resolved type came from, which the sources
    manifest records.

    :param source_root: the directory the banner shows the config relative to.
    :param source_label: the name the banner shows for the config.
    :param sources: the per-type sources, resolved from the roots when omitted.
    """
    from r2s_gen import actions
    from r2s_gen import services

    roots = [canonical_type_name(topic.type_name) for topic in config.topics]
    roots.extend(services.roots(config))
    roots.extend(actions.roots(config))
    if sources is None:
        sources = repository.closure_sources(roots)
    table = descriptors.build(resolved, roots)
    topic_table = build(config, resolved, repository, table, source)
    service_h, service_c = '', ''
    if config.services:
        service_table = services.build(config, resolved, repository, table, source)
        service_h, service_c = services.emit_h(service_table), services.emit_c(service_table)
    action_h, action_c = '', ''
    if config.actions:
        action_table = actions.build(config, resolved, repository, table, source)
        action_h, action_c = actions.emit_h(action_table), actions.emit_c(action_table)
    digest = config_hash(config, sources)
    display = display_source(source, source_root, source_label)
    base = _stamped(emit.emit_types(resolved, max_nest=table.max_nest), display, digest)
    closing = '#endif\n'
    if not base.endswith(closing):
        raise MessageError(
            source,
            "the emitted header does not end with the '#endif' closing",
            'regenerate the sources',
        )
    # A C++ sketch includes this header plainly: the guard below gives the
    # declarations C linkage, so no sketch writes its own extern "C" block.
    anchor = '#include <stdint.h>\n'
    anchors = base.count(anchor)
    if anchors != 1:
        raise MessageError(
            source,
            f'the anchor splice found {anchors} stdint includes, expected 1',
            'regenerate the sources',
        )
    guard_open = anchor + '\n#ifdef __cplusplus\nextern "C" {\n#endif\n'
    close = '\n#ifdef __cplusplus\n}\n#endif\n'
    middle = emit_h(topic_table)
    if service_h:
        middle += '\n' + service_h
    if action_h:
        middle += '\n' + action_h
    body = base[: -len(closing)] + middle + '\n' + close + '\n' + closing
    header = body.replace(anchor, guard_open, 1)
    body_c = descriptors.emit_c(table) + emit_c(topic_table)
    if service_c:
        body_c += '\n' + service_c
    if action_c:
        body_c += '\n' + action_c
    return header, _stamped(
        body_c,
        display,
        digest,
    )
