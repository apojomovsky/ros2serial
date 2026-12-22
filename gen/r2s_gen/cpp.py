# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
C++ emission: the per-message headers a C++ sketch includes.

A header carries one message's C++ struct, the checks that tie it to the C
struct the bundle's descriptors describe, and the trait the runtime layer asks
for the type's table, its index and its hash.

The descriptors themselves are not copied here: the trait names the table the
C bundle holds for the type's closure, so the bytes the codec reads are the
ones the C bundle emits, once, in the library.
"""

from __future__ import annotations

import re
from collections.abc import Mapping

from r2s_gen import descriptors
from r2s_gen import emit
from r2s_gen import escaping
from r2s_gen import typehash
from r2s_gen import wire
from r2s_gen.bounds import ResolvedMessage
from r2s_gen.msgs import MessageRepository

INDENT = '  '

# The C bundle's header: the C structs, the limits and the per-type index.
BUNDLED_HEADER = 'r2s_bundled.h'


def _split(type_name: str) -> tuple[str, str, str]:
    if '/action/' in type_name:
        package, _, name = type_name.partition('/action/')
        return package, 'action', name
    if '/srv/' in type_name:
        package, _, name = type_name.partition('/srv/')
        return package, 'srv', name
    package, _, name = type_name.partition('/msg/')
    return package, 'msg', name


def action_name(type_name: str) -> str:
    """
    Map a goal, result or feedback type to its action.

    `pkg/action/Name_Goal` to `pkg/action/Name`.

    :param type_name: the action part type.
    :return: the action type.
    :raises ValueError: if the type is not an action type.
    """
    package, kind, name = _split(type_name)
    if kind != 'action':
        raise ValueError(f'{type_name} is not an action type')
    for suffix_text in ('_Goal', '_Result', '_Feedback'):
        if name.endswith(suffix_text):
            return f'{package}/action/{name[: -len(suffix_text)]}'
    return type_name


def message_path(type_name: str) -> str:
    """Return a canonical type as the rclcpp header path, services at `pkg/srv/name.hpp`."""
    package, kind, name = _split(type_name)
    if kind == 'action':
        base = (
            action_name(type_name).split('/')[-1] if type_name != action_name(type_name) else name
        )
        return f'{package}/action/{_snake(base)}.hpp'
    # A part reads `Trigger_Request`, not `trigger__request`: the separator a
    # part suffix and an underscore in a name each bring stays single, as
    # rclcpp spells the file.
    return f'{package}/{kind}/{_snake(name).replace("__", "_")}.hpp'


def suffix(type_name: str) -> str:
    """
    Return a canonical type as the bundle's suffix.

    The kind stays in the name, so the spelling is injective: `std_msgs/msg/Float32`
    to `std_msgs_msg_Float32`, matching the bundle's own mangling.
    """
    package, kind, name = _split(type_name)
    return f'{package}_{kind}_{name}'


def service_path(service_name: str) -> str:
    """
    Return a canonical service as its header path.

    `std_srvs/srv/Trigger` to `std_srvs/srv/trigger.hpp`.
    """
    package, _, name = service_name.partition('/srv/')
    return f'{package}/srv/{_snake(name)}.hpp'


def _service_facts(
    resolved: Mapping[str, ResolvedMessage],
    service_name: str,
    repository: MessageRepository,
) -> tuple[str, str, str, int]:
    """Return the request name, the hash bytes, the short name and the worst part payload."""
    request_name = f'{service_name}_Request'
    response_name = f'{service_name}_Response'
    for needed in (request_name, response_name):
        if needed not in resolved:
            raise ValueError(f'{needed} is not resolved')
    digest = typehash.service_hash(repository, service_name)
    hash_text = ', '.join(f'0x{byte:02x}u' for byte in bytes.fromhex(digest[len('RIHS01_') :])[:8])
    _, _, short = service_name.partition('/srv/')
    worst = max(
        _widest_payload(resolved, f'{service_name}{part}') for part in ('_Request', '_Response')
    )
    return request_name, hash_text, short, worst


def _service_struct(service_name: str, short: str, hash_text: str) -> list[str]:
    """Emit the service struct: the pair name, the wire name and the hash bytes."""
    return [
        '/* The service the request and response parts belong to: the struct',
        ' * names the pair, the wire name and the first eight bytes of the',
        " * service's RIHS01 hash, as the DECLARE frame carries them. */",
        f'namespace {service_name.partition("/srv/")[0]}',
        '{',
        'namespace srv',
        '{',
        '',
        f'struct {short}',
        '{',
        f'  using Request = {short}_Request;',
        f'  using Response = {short}_Response;',
        '',
        '  static const char * service_name()',
        '  {',
        f'    return {escaping.c_string(service_name)};',
        '  }',
        '',
        '  static const uint8_t * type_hash()',
        '  {',
        f'    static const uint8_t hash[] = {{{hash_text}}};',
        '    return hash;',
        '  }',
        '};',
        '',
        '} // namespace srv',
        f'}} // namespace {service_name.partition("/srv/")[0]}',
        '',
    ]


def _service_traits(
    service_name: str,
    request_name: str,
    response_name: str,
    worst: int,
) -> list[str]:
    """Emit the srv_traits specialization, with the largest part payload both sides check."""
    return [
        'namespace r2s',
        '{',
        '',
        '/* The primary template the service layer declares; the generated',
        ' * service header specializes it on the request type, so a sketch',
        ' * names a request and never a table. */',
        'template<typename T>',
        'struct srv_traits;',
        '',
        'template<>',
        f'struct srv_traits<{cpp_type(request_name)}>',
        '{',
        f'  using Service = {cpp_type(service_name)};',
        f'  using Request = {cpp_type(request_name)};',
        f'  using Response = {cpp_type(response_name)};',
        '',
        '  static const char * service_name()',
        '  {',
        f'    return {cpp_type(service_name)}::service_name();',
        '  }',
        '',
        '  static const uint8_t * type_hash()',
        '  {',
        f'    return {cpp_type(service_name)}::type_hash();',
        '  }',
        '',
        '  /* The largest part payload, in either float64 width: the client',
        '   * and server declaration checks compare it. */',
        '  static constexpr uint16_t max_payload()',
        '  {',
        f'    return {worst}u;',
        '  }',
        '};',
        '',
        '} // namespace r2s',
        '',
        '#endif',
        '',
    ]


def emit_service_hpp(
    resolved: Mapping[str, ResolvedMessage],
    service_name: str,
    repository: MessageRepository,
    banner: str,
) -> str:
    """Emit one service header: the service struct with its request and response aliases."""
    request_name, hash_text, short, worst = _service_facts(resolved, service_name, repository)
    response_name = f'{service_name}_Response'
    guard = 'R2S_' + re.sub(r'\W', '_', service_name).upper() + '_HPP'
    lines = [
        f'/* {banner} */',
        f'#ifndef {guard}',
        f'#define {guard}',
        '',
        '#include <stddef.h>',
        '#include <stdint.h>',
        '',
        f'#include "{message_path(request_name)}"',
        f'#include "{message_path(response_name)}"',
        '',
        *_service_struct(service_name, short, hash_text),
        *_service_traits(service_name, request_name, response_name, worst),
    ]
    return '\n'.join(lines)


def cpp_type(type_name: str) -> str:
    """
    Return a canonical type as its C++ name.

    `std_msgs/msg/Float32` to `std_msgs::msg::Float32`.
    """
    package, kind, name = _split(type_name)
    return f'{package}::{kind}::{name}'


def _snake(name: str) -> str:
    """
    Spell a type name as the rclcpp file name spells it.

    `JointState` to `joint_state`. A leading acronym stays one word, as rclcpp
    spells it: `TFMessage` to `tf_message`, not `t_f_message`. The first split
    breaks before a word starting uppercase, the second before an uppercase
    after lowercase.
    """
    word = re.sub(r'(.)([A-Z][a-z]+)', r'\1_\2', name)
    return re.sub(r'([a-z0-9])([A-Z])', r'\1_\2', word).lower()


def emit_message_hpp(
    resolved: Mapping[str, ResolvedMessage],
    type_name: str,
    repository: MessageRepository,
    banner: str,
) -> str:
    """Emit the C++ header of one message: its struct, the layout checks and the trait."""
    message = resolved[type_name]
    table = descriptors.build(resolved, [type_name])
    name = suffix(type_name)
    guard = 'R2S_' + re.sub(r'\W', '_', type_name).upper() + '_HPP'
    lines = [
        f'/* {banner} */',
        f'#ifndef {guard}',
        f'#define {guard}',
        '',
        '#include <stddef.h>',
        '#include <stdint.h>',
        '',
        '#include "r2s/r2s_arch.h"',
        '#include "r2s/r2s_codec.h"',
        '',
        '/* The C structs, the limits and the per-type index the bundle holds:',
        ' * the C++ struct below must hold the same bytes, and the codec reads',
        ' * the offsets from the C ones. */',
        f'#include "{BUNDLED_HEADER}"',
    ]
    nested = sorted(_nested_types(resolved, message))
    if nested:
        lines.append('')
        for other in nested:
            lines.append(f'#include "{message_path(other)}"')
    lines.append('')
    lines.extend(_struct(message))
    lines.append('')
    lines.extend(_layout_checks(message))
    lines.append('')
    lines.extend(_trait(resolved, message, name, table, repository))
    lines.extend(['', '#endif', ''])
    return '\n'.join(lines)


def emit_action_hpp(
    resolved: Mapping[str, ResolvedMessage],
    action_name_text: str,
    repository: MessageRepository,
    banner: str,
) -> str:
    """Emit one action header at the rclcpp path: the parts, the action entity and its trait."""
    canonical = action_name_text
    goal_name = f'{canonical}_Goal'
    result_name = f'{canonical}_Result'
    feedback_name = f'{canonical}_Feedback'
    for needed in (goal_name, result_name, feedback_name):
        if needed not in resolved:
            raise ValueError(f'{needed} is not resolved')
    table = descriptors.build(resolved, [goal_name, result_name, feedback_name])
    guard = 'R2S_' + re.sub(r'\W', '_', canonical).upper() + '_HPP'
    lines = [
        f'/* {banner} */',
        f'#ifndef {guard}',
        f'#define {guard}',
        '',
        '#include <stddef.h>',
        '#include <stdint.h>',
        '',
        '#include "r2s/r2s_arch.h"',
        '#include "r2s/r2s_codec.h"',
        '',
        '/* The C structs, the limits and the per-type index the bundle holds:',
        ' * the C++ structs below must hold the same bytes, and the codec reads',
        ' * the offsets from the C ones. */',
        f'#include "{BUNDLED_HEADER}"',
    ]
    nested: set[str] = set()
    for part in (goal_name, result_name, feedback_name):
        nested |= _nested_types(resolved, resolved[part])
    nested -= {goal_name, result_name, feedback_name}
    if nested:
        lines.append('')
        for other in sorted(nested):
            lines.append(f'#include "{message_path(other)}"')
    for part in (goal_name, result_name, feedback_name):
        lines.append('')
        lines.extend(_struct(resolved[part]))
        lines.append('')
        lines.extend(_layout_checks(resolved[part]))
        lines.append('')
        lines.extend(_trait(resolved, resolved[part], suffix(part), table, repository))
    lines.append('')
    lines.extend(_action_entity(canonical, repository))
    lines.append('')
    lines.extend(_action_trait(resolved, canonical))
    lines.extend(['', '#endif', ''])
    return '\n'.join(lines)


def _action_entity(action_type: str, repository: MessageRepository) -> list[str]:
    """
    Emit the action struct the server template reads.

    The parts travel as nested aliases, so a sketch names one action and
    never the three messages. The entity carries the wire name and the
    hash, which are the action's own: no part's header holds either.
    """
    package, _, short = _split(action_type)
    digest = typehash.action_hash(repository, action_type)
    hash_text = ', '.join(f'0x{byte:02x}u' for byte in bytes.fromhex(digest[len('RIHS01_') :])[:8])
    return [
        f'namespace {package}',
        '{',
        'namespace action',
        '{',
        '',
        f'struct {short}',
        '{',
        f'  using Goal = {short}_Goal;',
        f'  using Result = {short}_Result;',
        f'  using Feedback = {short}_Feedback;',
        '',
        '  static const char * type_name()',
        '  {',
        f'    return {escaping.c_string(action_type)};',
        '  }',
        '',
        '  static const uint8_t * type_hash()',
        '  {',
        f'    static const uint8_t hash[] = {{{hash_text}}};',
        '    return hash;',
        '  }',
        '};',
        '',
        '} // namespace action',
        f'}} // namespace {package}',
    ]


def _action_trait(resolved: Mapping[str, ResolvedMessage], action_type: str) -> list[str]:
    """
    Emit the trait `r2s::action::Server<T>` reads, spelled on the action.

    The action name stays the sketch's: one type can be served under two
    names, so the server takes it as a constructor argument.
    """
    package, _, short = _split(action_type)
    worst = max(
        _widest_payload(resolved, f'{action_type}{part}')
        for part in ('_Goal', '_Result', '_Feedback')
    )
    return [
        'namespace r2s',
        '{',
        'namespace action',
        '{',
        '',
        '/* The primary template the action layer declares; the action header',
        ' * specializes it, so a sketch names an action and never its parts. */',
        'template<typename T>',
        'struct traits;',
        '',
        'template<>',
        f'struct traits<{package}::action::{short}>',
        '{',
        '  static const char * type_name()',
        '  {',
        f'    return {package}::action::{short}::type_name();',
        '  }',
        '',
        '  static const uint8_t * type_hash()',
        '  {',
        f'    return {package}::action::{short}::type_hash();',
        '  }',
        '',
        '  /* The largest part payload, in either float64 width: the server',
        '   * declaration check compares it. */',
        '  static constexpr uint16_t max_payload()',
        '  {',
        f'    return {worst}u;',
        '  }',
        '};',
        '',
        '} // namespace action',
        '} // namespace r2s',
    ]


def _nested_types(resolved: Mapping[str, ResolvedMessage], message: ResolvedMessage) -> set[str]:
    """Collect the message types the fields of `message` nest."""
    return {field.type_name for field in message.fields if field.type_name in resolved}


def _struct(message: ResolvedMessage) -> list[str]:
    """Emit the C++ struct of a message, member for member the C struct holds."""
    package, kind, name = _split(message.type_name)
    lines = [
        f'namespace {package}',
        '{',
        f'namespace {kind}',
        '{',
        '',
        f'struct {name}',
        '{',
    ]
    for field in message.fields:
        lines.extend(_field(field))
    if not message.fields:
        # C99 has no empty struct and C++ no empty class, and an empty .msg
        # is valid.
        lines.append(f'{INDENT}uint8_t structure_needs_at_least_one_member;')
    lines.extend(
        [
            '',
            '  /* A value-initialized copy: a message declared without an',
            '   * initializer is indeterminate, so this spells the zeroed one.',
            '   * A static member keeps the struct an aggregate. */',
            f'  static {name} zeroed()',
            '  {',
            f'    {name} out{{}};',
            '',
            '    return out;',
            '  }',
        ]
    )
    lines.extend(['};', '', f'}} // namespace {kind}', '} // namespace ' + package])
    return lines


def _field(field) -> list[str]:
    """Emit one field as the C emission writes it, with the nested type as its C++ name."""
    if not field.is_sequence:
        return emit.field_members(field, cpp_type)
    lines = [f'{INDENT}struct {field.name}_sequence', f'{INDENT}{{']
    lines.extend(emit.sequence_members(field, cpp_type))
    lines.append(f'{INDENT}}};')
    lines.append(f'{INDENT}{field.name}_sequence {field.name};')
    return lines


def _one_per_line(head: str, args: list, last: str, limit: int = 100) -> list:
    """
    Format a check invocation uncrustify keeps.

    One line within the limit, else one argument per line one level past the
    head.
    """
    single = f'{head}{", ".join(args)}{last}'
    if len(single) <= limit:
        return [single]
    lines = [f'{head}{args[0]},']
    lines.extend(f'  {arg},' for arg in args[1:-1])
    lines.append(f'  {args[-1]}{last}')
    return lines


def _same_offset(cpp: str, c_name: str, field: str) -> list[str]:
    """
    Format a layout check uncrustify keeps.

    One line within 100 columns, otherwise one argument per line.
    """
    return _one_per_line('R2S_CPP_SAME_OFFSET(', [cpp, c_name, field], ');')


def _same_size(cpp: str, c_name: str) -> list[str]:
    """
    Format a size check uncrustify keeps.

    One line within 100 columns, otherwise one argument per line.
    """
    return _one_per_line('R2S_CPP_SAME_SIZE(', [cpp, c_name], ');')


def _layout_checks(message: ResolvedMessage) -> list[str]:
    """Emit the checks that the C++ struct holds what the C struct the codec writes into holds."""
    c_name = emit.c_name(message.type_name)
    cpp = cpp_type(message.type_name)
    lines = [
        "/* The codec writes into the C struct's bytes at the offsets the",
        ' * descriptors give, so the C++ struct must hold them at the same',
        ' * offsets and the same size. */',
        '#define R2S_CPP_SAME_SIZE(cpp_type, c_type) static_assert(sizeof(cpp_type) '
        '== sizeof(c_type), \\',
        '    #cpp_type)',
        '#define R2S_CPP_SAME_OFFSET(cpp_type, c_type, field) \\',
        '  static_assert(offsetof(cpp_type, field) == offsetof(c_type, field), '
        '#cpp_type "." #field)',
        '',
        *_same_size(cpp, c_name),
    ]
    for field in message.fields:
        lines.extend(_same_offset(cpp, c_name, field.name))
        if field.is_sequence:
            lines.extend(_same_offset(cpp, c_name, f'{field.name}.data'))
            lines.extend(_same_offset(cpp, c_name, f'{field.name}.size'))
    lines.extend(['', '#undef R2S_CPP_SAME_SIZE', '#undef R2S_CPP_SAME_OFFSET'])
    return lines


def _widest_payload(resolved: Mapping[str, ResolvedMessage], type_name: str) -> int:
    """Return the largest encoded payload of `type_name`, in either float64 width."""
    memo: dict = {}
    return max(wire.payload_size(resolved, type_name, narrow, memo) for narrow in (False, True))


def _trait(
    resolved: Mapping[str, ResolvedMessage],
    message: ResolvedMessage,
    name: str,
    table: descriptors.DescriptorTable,
    repository: MessageRepository,
) -> list[str]:
    """Emit the trait the runtime layer asks for a type's table, index, name and hash."""
    type_name = message.type_name
    index = table.index_of[type_name]
    hash_text = ', '.join(f'0x{byte:02x}u' for byte in hash_bytes(repository, type_name))
    return [
        'namespace r2s',
        '{',
        '',
        "/* The table the C bundle holds for this type's closure: the bytes the",
        ' * codec reads are the ones the C bundle emits. */',
        'extern "C" {',
        f'extern const r2s_codec_table_t r2s_bundled_table_{name};',
        '}',
        '',
        '/* The primary template the runtime layer declares; a message header',
        ' * specializes it, so a sketch names a type and never a table. */',
        'template<typename T>',
        'struct msg_traits;',
        '',
        'template<>',
        f'struct msg_traits<{cpp_type(type_name)}>',
        '{',
        '  static const r2s_codec_table_t * table()',
        '  {',
        f'    return &r2s_bundled_table_{name};',
        '  }',
        '',
        '  static uint16_t type_index()',
        '  {',
        f'    return {index}u;',
        '  }',
        '',
        '  static const char * type_name()',
        '  {',
        f'    return {escaping.c_string(type_name)};',
        '  }',
        '',
        '  static const uint8_t * type_hash()',
        '  {',
        f'    static const uint8_t hash[] = {{{hash_text}}};',
        '    return hash;',
        '  }',
        '',
        '  /* The largest encoded payload, in either float64 width: the',
        '   * declaration check in the runtime layer compares it. */',
        '  static constexpr uint16_t max_payload()',
        '  {',
        f'    return {_widest_payload(resolved, type_name)}u;',
        '  }',
        '};',
        '',
        '} // namespace r2s',
    ]


def hash_bytes(repository: MessageRepository, type_name: str) -> bytes:
    """Return the first 8 bytes of the type's RIHS01 hash, as the topic table announces them."""
    digest = typehash.type_hash(repository, type_name)
    return bytes.fromhex(digest[len('RIHS01_') :])[:8]
