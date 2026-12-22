# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
Message loading: .msg, .srv and .action definitions from the search paths and snapshots.

A repository resolves a canonical `package/msg/Type`, `package/srv/Name` or
`package/action/Name` name to the first matching file and parses it into
fields and constants. Nested types are loaded on demand, and the search order
is the message paths, the sourced ROS prefixes, then the snapshot for the
configured distro.
"""

from __future__ import annotations

import hashlib
import os
import re
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from r2s_gen import primitives

PRIMITIVES = primitives.NAMES
WIDE_TYPES = primitives.WIDE

SNAPSHOTS = Path(__file__).resolve().parent / 'snapshots'

# The definition walkers recurse once per nesting level, so deeper than this
# is refused with a MessageError instead of a RecursionError.
MAX_DEPTH = 100

_CONSTANT = re.compile(r'^(?P<type>\S+)\s+(?P<name>[A-Za-z_][A-Za-z0-9_]*)\s*=\s*(?P<value>.*)$')
_FIELD_NAME = re.compile(r'^(?!.*__)(?!.*_$)[a-z][a-z0-9_]*$')
_PACKAGE_NAME = re.compile(r'^(?!.*__)(?!.*_$)[a-z][a-z0-9_]*$')
_MESSAGE_NAME = re.compile(r'^[A-Z][A-Za-z0-9]*$')
_CONSTANT_NAME = re.compile(r'^[A-Z]([A-Z0-9_]?[A-Z0-9]+)*$')
_LENGTH = re.compile(r'[0-9]+')
_INT_DECIMAL = re.compile(r'[+-]?[0-9]+')
_INT_BASED = re.compile(r'[+-]?(0[xX][0-9a-fA-F]+|0[oO][0-7]+|0[bB][01]+|0[0-7]*)')

# A field becomes a C and a C++ member, so a keyword of either language is
# refused: the C99 keywords with the C11 additions, and the C++ keywords.
_RESERVED = frozenset(
    {
        'alignas',
        'alignof',
        'and',
        'and_eq',
        'asm',
        'auto',
        'bitand',
        'bitor',
        'bool',
        'break',
        'case',
        'catch',
        'char',
        'char16_t',
        'char32_t',
        'char8_t',
        'class',
        'compl',
        'concept',
        'const',
        'consteval',
        'constexpr',
        'constinit',
        'const_cast',
        'continue',
        'co_await',
        'co_return',
        'co_yield',
        'decltype',
        'default',
        'delete',
        'do',
        'double',
        'dynamic_cast',
        'else',
        'enum',
        'explicit',
        'export',
        'extern',
        'false',
        'float',
        'for',
        'friend',
        'goto',
        'if',
        'inline',
        'int',
        'long',
        'mutable',
        'namespace',
        'new',
        'noexcept',
        'not',
        'not_eq',
        'nullptr',
        'operator',
        'or',
        'or_eq',
        'private',
        'protected',
        'public',
        'register',
        'reinterpret_cast',
        'requires',
        'restrict',
        'return',
        'short',
        'signed',
        'sizeof',
        'static',
        'static_assert',
        'static_cast',
        'struct',
        'switch',
        'template',
        'this',
        'thread_local',
        'throw',
        'true',
        'try',
        'typedef',
        'typeid',
        'typename',
        'union',
        'unsigned',
        'using',
        'virtual',
        'void',
        'volatile',
        'wchar_t',
        'while',
        'xor',
        'xor_eq',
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

# The suffixes a message name may carry: a service or action part reads as its
# bare name with the suffix stripped, the way rosidl_adapter checks it.
_PART_SUFFIXES = ('_Request', '_Response', '_Goal', '_Result', '_Feedback')

_INTEGER_RANGES = dict(primitives.INTEGER_RANGES)


class MessageError(Exception):
    """
    A definition that cannot be loaded or resolved.

    `where` names the file, line, type or field.
    """

    def __init__(self, where: str, problem: str, fix: str):
        """
        Record where the definition broke and how to fix it.

        :param where: the file, line, type, or field.
        :param problem: what is wrong.
        :param fix: what to do about it.
        """
        super().__init__(f'{where}: {problem}; {fix}')
        self.where = where
        self.problem = problem
        self.fix = fix


@dataclass(frozen=True)
class Constant:
    """One named constant of a message definition."""

    name: str
    type_name: str
    value: str


@dataclass(frozen=True)
class Field:
    """One field of a message definition."""

    name: str
    type_name: str
    is_array: bool = False
    array_length: int | None = None
    array_bound: int | None = None
    string_bound: int | None = None
    default: str | None = None


@dataclass(frozen=True)
class Message:
    """One parsed .msg definition."""

    type_name: str
    fields: tuple[Field, ...]
    constants: tuple[Constant, ...]
    path: Path

    def field(self, name: str) -> Field:
        """
        Return the field called `name`.

        :param name: the field name to look up.
        :return: the field.
        :raises KeyError: if no field is called `name`.
        """
        for field in self.fields:
            if field.name == name:
                return field
        raise KeyError(name)


@dataclass(frozen=True)
class Action:
    """One parsed .action definition: goal, result, and feedback."""

    type_name: str
    goal: Message
    result: Message
    feedback: Message
    path: Path


@dataclass(frozen=True)
class TypeSource:
    """Which definition one type name resolved to: its kind, package and hash."""

    kind: str
    package: str
    sha256: str


ACTION_SUFFIXES = ('_Goal', '_Result', '_Feedback')


def read_definition(path: Path) -> str:
    """
    Read one definition file as UTF-8 text.

    :param path: the definition file to read.
    :return: the file text.
    :raises MessageError: if the file is not UTF-8 or cannot be read.
    """
    try:
        return Path(path).read_text(encoding='utf-8')
    except UnicodeDecodeError as error:
        raise MessageError(
            str(path), f'cannot read the definition ({error})', 'save the file as UTF-8'
        ) from error
    except OSError as error:
        raise MessageError(
            str(path), f'cannot read the definition ({error})', 'check the path'
        ) from error


def check_depth(depth: int, where: str) -> None:
    """
    Refuse a walk that nested past MAX_DEPTH levels.

    :param depth: how many message levels the walk has descended.
    :param where: the type the walk reached at that depth.
    :raises MessageError: if the depth is past the limit.
    """
    if depth > MAX_DEPTH:
        raise MessageError(
            where,
            f'nested deeper than {MAX_DEPTH} levels',
            'flatten the chain of nested types',
        )


@dataclass(frozen=True)
class Service:
    type_name: str
    request: Message
    response: Message
    path: Path


SERVICE_SUFFIXES = ('_Request', '_Response')


def _action_base(type_name: str) -> str | None:
    for suffix in ACTION_SUFFIXES:
        if type_name.endswith(suffix):
            return type_name[: -len(suffix)]
    return None


def _check_package_name(package: str, where: str) -> None:
    """Refuse a package name rosidl would refuse, naming the name itself."""
    if _PACKAGE_NAME.fullmatch(package) is None:
        raise MessageError(
            where,
            f"'{package}' is not a package name",
            'use lowercase letters, digits and single underscores, starting with a letter',
        )


def _check_message_name(name: str, where: str) -> None:
    """Refuse a type short name rosidl would refuse, after its part suffix."""
    short = name
    # rosidl_adapter strips its own Sample_ test prefix before checking.
    if short.startswith('Sample_'):
        short = short[len('Sample_') :]
    for suffix in _PART_SUFFIXES:
        if short.endswith(suffix):
            short = short[: -len(suffix)]
    if _MESSAGE_NAME.fullmatch(short) is None:
        raise MessageError(
            where,
            f"'{name}' is not a message name",
            'start with an uppercase letter and use letters and digits only',
        )


def _check_constant_name(name: str, where: str) -> None:
    """Refuse a constant name rosidl would refuse, naming the name itself."""
    if _CONSTANT_NAME.fullmatch(name) is None:
        raise MessageError(
            where,
            f"'{name}' is not a constant name",
            'use uppercase letters, digits and single underscores, starting with a letter',
        )


def canonical_type_name(type_name: str) -> str:
    """
    Return the canonical `package/msg/Type`, `package/srv/Name` or `package/action/Name` form.

    :param type_name: the type in any accepted form.
    :return: the canonical form.
    :raises MessageError: if the type has no accepted form, or a name breaks the rosidl rules.
    """
    parts = type_name.split('/')
    if len(parts) == 2:
        _check_package_name(parts[0], type_name)
        _check_message_name(parts[1], type_name)
        return f'{parts[0]}/msg/{parts[1]}'
    if len(parts) == 3 and parts[1] in ('msg', 'action', 'srv'):
        _check_package_name(parts[0], type_name)
        _check_message_name(parts[2], type_name)
        return type_name
    raise MessageError(
        type_name,
        "expected a type as 'package/Type', 'package/msg/Type', "
        "'package/srv/Type' or 'package/action/Type'",
        'check the type name',
    )


def _canonical_reference(reference: str, package: str, where: str) -> str:
    # A canonical spelling in field position names the same type, even though
    # rosidl_adapter wants the short form there.
    parts = reference.split('/')
    if len(parts) == 1:
        _check_message_name(reference, where)
        return f'{package}/msg/{reference}'
    if len(parts) == 2:
        _check_package_name(parts[0], where)
        _check_message_name(parts[1], where)
        return f'{parts[0]}/msg/{parts[1]}'
    if len(parts) == 3 and parts[1] in ('msg', 'srv', 'action'):
        _check_package_name(parts[0], where)
        _check_message_name(parts[2], where)
        return reference
    raise MessageError(
        where,
        f"'{reference}' is not a type",
        "write a primitive type, a same-package type, or 'package/Type'",
    )


def _length(text: str, where: str) -> int:
    # ASCII digits only: int() would also take underscores, signs and
    # non-ASCII digits, and a bound never spells those.
    if _LENGTH.fullmatch(text) is None:
        raise MessageError(
            where, f"'{text}' is not a length", 'write a whole number of at least 1'
        )
    try:
        value = int(text)
    except ValueError:
        raise MessageError(
            where, f"'{text}' is not a length", 'write a whole number of at least 1'
        ) from None
    if value < 1:
        raise MessageError(
            where, f"'{text}' is not a length", 'write a whole number of at least 1'
        )
    return value


def _parse_type(token: str, package: str, where: str) -> dict:
    rest = token
    array: str | None = None
    if rest.endswith(']'):
        open_index = rest.rfind('[')
        if open_index == -1:
            raise MessageError(
                where, f"'{token}' is not a type", 'write a primitive type or package/Type'
            )
        array, rest = rest[open_index + 1 : -1], rest[:open_index]
    string_bound = None
    if '<=' in rest:
        base, _, bound_text = rest.partition('<=')
        string_bound = _length(bound_text, where)
    else:
        base = rest
    if not base or '[' in base or ']' in base:
        raise MessageError(
            where, f"'{token}' is not a type", 'write a primitive type or package/Type'
        )
    if string_bound is not None and base not in ('string', 'wstring'):
        raise MessageError(where, f"'<=' bound on '{base}'", 'bound only a string this way')
    is_array = array is not None
    array_length = None
    array_bound = None
    if array is not None:
        if array == '':
            pass
        elif array.startswith('<='):
            array_bound = _length(array[2:], where)
        else:
            array_length = _length(array, where)
    type_name = base if base in PRIMITIVES else _canonical_reference(base, package, where)
    return {
        'type_name': type_name,
        'is_array': is_array,
        'array_length': array_length,
        'array_bound': array_bound,
        'string_bound': string_bound,
    }


def _check_bool(value: str, where: str) -> None:
    """Refuse a bool default or constant value rosidl would refuse, naming the value."""
    if value.lower() not in ('true', 'false', '1', '0'):
        raise MessageError(
            where, f"'{value}' is not a valid bool value", 'write true, false, 1 or 0'
        )


def _check_integer(base: str, value: str, where: str) -> None:
    """Refuse an integer default or constant value outside its range, naming the value."""
    low, high = _INTEGER_RANGES[base]
    number: int | None = None
    if '_' not in value:
        if _INT_DECIMAL.fullmatch(value) is not None:
            try:
                number = int(value)
            except ValueError:
                number = None
        elif _INT_BASED.fullmatch(value) is not None:
            try:
                number = int(value, 0)
            except ValueError:  # pragma: no cover - prefixed forms skip the digit limit
                number = None  # pragma: no cover - unreachable with the guard above
    if number is None or not low <= number <= high:
        raise MessageError(
            where,
            f"'{value}' is not a valid {base} value",
            f'write a whole number from {low} to {high}',
        )


def _check_float(base: str, value: str, where: str) -> None:
    """Refuse a float default or constant value that is not a decimal number."""
    valid = '_' not in value
    if valid:
        try:
            float(value)
        except ValueError:
            valid = False
    if not valid:
        raise MessageError(
            where, f"'{value}' is not a valid {base} value", 'write a decimal number'
        )


def _check_scalar(base: str, value: str, where: str, string_bound: int | None) -> None:
    """Refuse a default or constant value rosidl would refuse, naming the value."""
    if base == 'bool':
        _check_bool(value, where)
    elif base in _INTEGER_RANGES:
        _check_integer(base, value, where)
    elif base in ('float32', 'float64'):
        _check_float(base, value, where)
    elif base in ('string', 'wstring'):
        _check_string(base, value, where, string_bound)
    else:
        raise MessageError(  # pragma: no cover - message and wchar types are refused above
            where, f"'{value}' is not a valid {base} value", 'write a number, bool or string'
        )


def _check_string(base: str, value: str, where: str, string_bound: int | None) -> None:
    """Refuse a string value with a bad quote or past its bound, naming the value."""
    text = value
    if len(text) >= 2 and text[0] == text[-1] and text[0] in ('"', "'"):
        quote = text[0]
        inner = text[1:-1]
        if re.search(r'(?<!\\)' + quote, inner):
            raise MessageError(
                where, f"'{value}' is not a valid {base} value", 'escape the inner quotes'
            )
        text = inner.replace('\\' + quote, quote)
    elif value[:1] in ('"', "'") or value[-1:] in ('"', "'"):
        # A leading quote without its closing quote is a typo, not a value.
        raise MessageError(
            where, f"'{value}' is not a valid {base} value", 'escape the inner quotes'
        )
    if string_bound is not None and len(text) > string_bound:
        raise MessageError(
            where,
            f"'{value}' is not a valid {base} value",
            f'shorten it to at most {string_bound} characters',
        )


def _matching_quote(text: str, quote: str) -> int:
    """Return the index of the closing quote of an element, or -1."""
    # A backslash escapes the quote after it, the way rosidl reads it,
    # so the scan skips the pair and keeps looking for the closing quote.
    # A trailing quote after an even backslash run still closes, the way
    # the scalar reads it, so both positions agree on the same spelling.
    offset = 0
    rest = text
    while True:
        end = rest[1:].find(quote)
        if end == -1:
            break
        if rest[end : end + 2] != '\\' + quote:
            return offset + end + 1
        rest = rest[end + 2 :]
        offset += end + 2
    if len(text) >= 2 and text.endswith(quote):
        run = len(text) - 1 - len(text[: len(text) - 1].rstrip('\\'))
        if run % 2 == 0:
            return len(text) - 1
    return -1


def _split_strings(inner: str, default: str, label: str, where: str) -> list[str]:
    """Split a string array default into elements, honouring quotes and commas."""
    elements: list[str] = []
    rest = inner.strip(' ')
    while rest:
        rest = rest.lstrip(' ')
        if rest.startswith(','):
            raise MessageError(
                where,
                f"'{default}' is not a valid {label} value",
                'write the elements in [a, b] form',
            )
        quoted = False
        for quote in ('"', "'"):
            if rest.startswith(quote):
                quoted = True
                end = _matching_quote(rest, quote)
                if end == -1:
                    raise MessageError(
                        where,
                        f"'{default}' is not a valid {label} value",
                        'write the elements in [a, b] form',
                    )
                elements.append(rest[1:end].replace('\\' + quote, quote))
                rest = rest[end + 1 :]
        if not quoted:
            comma = rest.find(',')
            if comma == -1:
                elements.append(rest)
                rest = ''
            else:
                elements.append(rest[:comma])
                rest = rest[comma:]
        rest = rest.lstrip(' ')
        if rest.startswith(','):
            rest = rest[1:]
    return elements


def _default_shape(parsed: dict) -> tuple[str, int | None, bool]:
    """Return the array default's label, element limit and exactness."""
    base = parsed['type_name']
    if parsed['array_length'] is not None:
        return f'{base}[{parsed["array_length"]}]', parsed['array_length'], True
    if parsed['array_bound'] is not None:
        return f'{base}[<={parsed["array_bound"]}]', parsed['array_bound'], False
    return f'{base}[]', None, False


def _check_default_elements(parsed: dict, base: str, elements: list[str], where: str) -> None:
    """Refuse a default element failing the scalar check, naming the element."""
    for index, element in enumerate(elements):
        try:
            _check_scalar(base, element, where, parsed['string_bound'])
        except MessageError as error:
            raise MessageError(
                where,
                f"'{element}' is not a valid {base} value in element {index}",
                error.fix,
            ) from None


def _check_default(parsed: dict, default: str, where: str) -> None:
    """Refuse a field default rosidl would refuse, naming the value and the rule."""
    base = parsed['type_name']
    if '/' in base or base == 'wchar':
        raise MessageError(
            where,
            f"a default for '{base}' is not supported",
            'write the field without a default',
        )
    if not parsed['is_array']:
        _check_scalar(base, default, where, parsed['string_bound'])
        return
    label, limit, exact = _default_shape(parsed)
    if not (default.startswith('[') and default.endswith(']')):
        raise MessageError(
            where,
            f"'{default}' is not a valid {label} value",
            'write the elements in [a, b] form',
        )
    inner = default[1:-1]
    if base in ('string', 'wstring'):
        raw = _split_strings(inner, default, label, where)
    else:
        raw = inner.split(',') if inner else []
    elements = [element.strip() for element in raw]
    if limit is not None:
        if exact and len(elements) != limit:
            raise MessageError(
                where,
                f"'{default}' is not a valid {label} value",
                f'write exactly {limit} elements',
            )
        if not exact and len(elements) > limit:
            raise MessageError(
                where,
                f"'{default}' is not a valid {label} value",
                f'write at most {limit} elements',
            )
    _check_default_elements(parsed, base, elements, where)


def _add_constant(
    constant: re.Match, package: str, where: str, names: set[str], constants: list[Constant]
) -> None:
    """Append one constant line, refusing the shapes rosidl refuses."""
    parsed = _parse_type(constant['type'], package, where)
    if parsed['is_array'] or parsed['string_bound'] is not None:
        raise MessageError(
            where,
            'a constant cannot be an array or a bounded string',
            'declare it without a bound',
        )
    if '/' in parsed['type_name'] or parsed['type_name'] == 'wchar':
        raise MessageError(
            where,
            f"a constant of type '{parsed['type_name']}' is not supported",
            'use a number, bool or string',
        )
    name = constant['name']
    _check_constant_name(name, where)
    if name in names:
        raise MessageError(where, f"'{name}' is declared twice", 'rename one of them')
    names.add(name)
    value = constant['value'].strip()
    _check_scalar(parsed['type_name'], value, where, None)
    constants.append(Constant(name, parsed['type_name'], value))


def _add_field(line: str, package: str, where: str, names: set[str], fields: list[Field]) -> None:
    """Append one field line, refusing the names and defaults rosidl refuses."""
    tokens = line.split(maxsplit=2)
    if len(tokens) < 2:
        raise MessageError(
            where, 'expected a type and a field name', f"write it as '{line} value'"
        )
    parsed = _parse_type(tokens[0], package, where)
    name = tokens[1]
    if _FIELD_NAME.fullmatch(name) is None:
        raise MessageError(
            where,
            f"'{name}' is not a field name",
            'use lowercase letters, digits and single underscores, starting with a letter',
        )
    if name in _RESERVED:
        raise MessageError(where, f"'{name}' is a reserved word in C or C++", 'rename the field')
    if name in names:
        raise MessageError(where, f"'{name}' is declared twice", 'rename one of them')
    names.add(name)
    default = tokens[2] if len(tokens) == 3 else None
    if default is not None:
        _check_default(parsed, default, where)
    fields.append(Field(name=name, default=default, **parsed))


def _parse_section(text: str, type_name: str, path: Path, base: int) -> Message:
    """One .action section as a message; line numbers count from the file start."""
    package = type_name.split('/')[0]
    fields: list[Field] = []
    constants: list[Constant] = []
    names: set[str] = set()
    for offset, raw in enumerate(text.splitlines()):
        number = base + offset
        line = raw.split('#', 1)[0].strip()
        if not line:
            continue
        where = f'{path}:{number}'
        constant = _CONSTANT.fullmatch(line)
        if constant is not None:
            _add_constant(constant, package, where, names, constants)
            continue
        _add_field(line, package, where, names, fields)
    return Message(
        type_name=type_name, fields=tuple(fields), constants=tuple(constants), path=path
    )


def parse_action(text: str, type_name: str, path: Path) -> Action:
    """Parse one .action file into its goal, result and feedback messages."""
    # Refuse a name rosidl would refuse before reading the body.
    canonical_type_name(type_name)
    package, _, name = type_name.partition('/action/')
    lines = text.splitlines()
    marks = [index for index, raw in enumerate(lines, start=1) if raw.strip() == '---']
    if len(marks) != 2:
        raise MessageError(
            str(path),
            f"expected 2 '---' separators, found {len(marks)}",
            "write goal, '---', result, '---', feedback",
        )
    goal_text = '\n'.join(lines[: marks[0] - 1])
    result_text = '\n'.join(lines[marks[0] : marks[1] - 1])
    feedback_text = '\n'.join(lines[marks[1] :])
    goal = _parse_section(goal_text, f'{package}/action/{name}_Goal', path, 1)
    result = _parse_section(result_text, f'{package}/action/{name}_Result', path, marks[0] + 1)
    feedback = _parse_section(
        feedback_text, f'{package}/action/{name}_Feedback', path, marks[1] + 1
    )
    return Action(type_name=type_name, goal=goal, result=result, feedback=feedback, path=path)


def parse_message(text: str, type_name: str, path: Path) -> Message:
    """Parse one .msg file into its fields and constants; the first malformed line is the error."""
    # Refuse a name rosidl would refuse before reading the body.
    canonical_type_name(type_name)
    return _parse_section(text, type_name, path, 1)


def _service_base(type_name: str) -> str | None:
    for suffix in SERVICE_SUFFIXES:
        if type_name.endswith(suffix):
            return type_name[: -len(suffix)]
    return None


def parse_service(text: str, type_name: str, path: Path) -> Service:
    """Parse one .srv file into its request and response messages."""
    # Refuse a name rosidl would refuse before reading the body.
    canonical_type_name(type_name)
    package, _, name = type_name.partition('/srv/')
    lines = text.splitlines()
    marks = [index for index, raw in enumerate(lines, start=1) if raw.strip() == '---']
    if len(marks) != 1:
        raise MessageError(
            str(path),
            f"expected 1 '---' separator, found {len(marks)}",
            "write the request, '---', the response",
        )
    request_text = '\n'.join(lines[: marks[0] - 1])
    response_text = '\n'.join(lines[marks[0] :])
    request = _parse_section(request_text, f'{package}/srv/{name}_Request', path, 1)
    response = _parse_section(response_text, f'{package}/srv/{name}_Response', path, marks[0] + 1)
    return Service(type_name=type_name, request=request, response=response, path=path)


def _message_digest(message: Message) -> str:
    """sha256 over the parsed message: its name, its fields and its constants."""
    lines = [message.type_name]
    for field in message.fields:
        lines.append(
            f'{field.name} {field.type_name} {int(field.is_array)} '
            f'{field.array_length} {field.array_bound} {field.string_bound} {field.default}'
        )
    for constant in message.constants:
        lines.append(f'{constant.type_name} {constant.name} {constant.value}')
    return hashlib.sha256('\n'.join(lines).encode('utf-8')).hexdigest()


def _service_digest(service: Service) -> str:
    """sha256 over the parsed service: its name and its two part digests."""
    lines = [
        service.type_name,
        _message_digest(service.request),
        _message_digest(service.response),
    ]
    return hashlib.sha256('\n'.join(lines).encode('utf-8')).hexdigest()


def _action_digest(action: Action) -> str:
    """sha256 over the parsed action: its name and its three part digests."""
    lines = [
        action.type_name,
        _message_digest(action.goal),
        _message_digest(action.result),
        _message_digest(action.feedback),
    ]
    return hashlib.sha256('\n'.join(lines).encode('utf-8')).hexdigest()


class MessageRepository:
    """
    Resolves message and action type names through the paths and a distro snapshot.

    A message path holds packages as `<package>/msg/<Type>.msg` and
    `<package>/action/<Name>.action`; a ROS prefix is read as
    `<prefix>/share/<package>/...` in the same layout. Every definition file
    read lands in `files_read`, in read order, so a caller can depend on
    exactly what generation consumed.
    """

    def __init__(
        self,
        msg_paths: Sequence[str | Path] = (),
        ament_prefix_path: Sequence[str | Path] = (),
        distro: str = 'jazzy',
        sourced_distro: str | None = None,
        snapshot_root: Path | None = None,
    ):
        """
        Point the repository at message paths, ROS prefixes, and a snapshot distro.

        :param msg_paths: directories holding message packages.
        :param ament_prefix_path: sourced ROS prefixes to search.
        :param distro: the snapshot distro to fall back to.
        :param sourced_distro: the sourced ROS distro, if any.
        :param snapshot_root: the snapshots directory, defaulting to the shipped one.
        """
        self._msg_paths = tuple(Path(path) for path in msg_paths)
        self._ament_prefix_path = tuple(Path(path) for path in ament_prefix_path)
        self._distro = distro
        self._snapshot_root = Path(snapshot_root) if snapshot_root is not None else SNAPSHOTS
        self._cache: dict[str, Message] = {}
        self._actions: dict[str, Action] = {}
        self._services: dict[str, Service] = {}
        self.files_read: list[Path] = []
        self.warnings: tuple[str, ...] = ()
        if sourced_distro is not None and sourced_distro != distro:
            self.warnings = (
                f"the sourced ROS distro is '{sourced_distro}' but '{distro}' is configured; "
                'search paths may resolve different definitions',
            )

    def _note(self, path: Path) -> None:
        """Record a definition file read, once, as a resolved absolute path."""
        absolute = path.resolve()
        if absolute not in self.files_read:  # pragma: no cover - cache pairs note with insert
            self.files_read.append(absolute)  # pragma: no cover - same guard as above

    def _files(self, package: str, name: str):
        relative = Path(package) / 'msg' / f'{name}.msg'
        for root in self._msg_paths:
            yield root / relative
        for prefix in self._ament_prefix_path:
            yield prefix / 'share' / relative
        yield self._snapshot_root / self._distro / relative

    def _action_files(self, package: str, name: str):
        relative = Path(package) / 'action' / f'{name}.action'
        for root in self._msg_paths:
            yield root / relative
        for prefix in self._ament_prefix_path:
            yield prefix / 'share' / relative
        yield self._snapshot_root / self._distro / relative

    def _service_files(self, package: str, name: str):
        relative = Path(package) / 'srv' / f'{name}.srv'
        for root in self._msg_paths:
            yield root / relative
        for prefix in self._ament_prefix_path:
            yield prefix / 'share' / relative
        yield self._snapshot_root / self._distro / relative

    def load_service(self, type_name: str) -> Service:
        """Return the service definition of `type_name`, from the first file that has it."""
        canonical = canonical_type_name(type_name)
        if '/srv/' not in canonical:
            raise MessageError(canonical, 'not a service type', "name it as 'package/srv/Name'")
        base = _service_base(canonical)
        service_name = canonical if base is None else base
        package, _, name = service_name.partition('/srv/')
        cached = self._services.get(service_name)
        if cached is not None:
            return cached
        for path in self._service_files(package, name):
            if path.is_file():
                self._note(path)
                service = parse_service(read_definition(path), service_name, path)
                self._services[service_name] = service
                self._cache[service.request.type_name] = service.request
                self._cache[service.response.type_name] = service.response
                return service
        raise MessageError(
            service_name,
            'no service definition found',
            'add its package to --msg-path or check the type name',
        )

    def load_action(self, type_name: str) -> Action:
        """Load the action definition of `type_name`, from the first file that has it."""
        canonical = canonical_type_name(type_name)
        if '/action/' not in canonical:
            raise MessageError(canonical, 'not an action type', "name it as 'package/action/Name'")
        base = _action_base(canonical)
        action_name = canonical if base is None else base
        package, _, name = action_name.partition('/action/')
        cached = self._actions.get(action_name)
        if cached is not None:
            return cached
        for path in self._action_files(package, name):
            if path.is_file():
                self._note(path)
                action = parse_action(read_definition(path), action_name, path)
                self._actions[action_name] = action
                self._cache[action.goal.type_name] = action.goal
                self._cache[action.result.type_name] = action.result
                self._cache[action.feedback.type_name] = action.feedback
                return action
        raise MessageError(
            action_name,
            'no action definition found',
            'add its package to --msg-path or check the type name',
        )

    def _load_service_part(self, canonical: str) -> Message:
        """Return the service part `canonical` names, loading its service first."""
        base = _service_base(canonical)
        if base is None:
            raise MessageError(
                canonical,
                'a service has no message of its own',
                "name its request or response as 'package/srv/Name_Request'",
            )
        service = self.load_service(base)
        if canonical == service.request.type_name:
            return service.request
        if canonical == service.response.type_name:
            return service.response
        raise MessageError(  # pragma: no cover - every service suffix returns above
            canonical,
            'not a request or response type',
            "name it as 'package/srv/Name_Request' or '_Response'",
        )

    def _load_action_part(self, canonical: str) -> Message:
        """Return the action part `canonical` names, loading its action first."""
        base = _action_base(canonical)
        if base is None:
            raise MessageError(
                canonical,
                'an action has no message of its own',
                "name its goal, result or feedback as 'package/action/Name_Goal'",
            )
        action = self.load_action(base)
        if canonical == action.goal.type_name:
            return action.goal
        if canonical == action.result.type_name:
            return action.result
        if canonical == action.feedback.type_name:
            return action.feedback
        raise MessageError(  # pragma: no cover - every action suffix returns above
            canonical,
            'not a goal, result or feedback type',
            "name it as 'package/action/Name_Goal', '_Result' or '_Feedback'",
        )

    def load(self, type_name: str) -> Message:
        """Load the definition of `type_name`, from the first file that has it."""
        canonical = canonical_type_name(type_name)
        cached = self._cache.get(canonical)
        if cached is not None:
            return cached
        if '/srv/' in canonical:
            return self._load_service_part(canonical)
        if '/action/' in canonical:
            return self._load_action_part(canonical)
        package, _, name = canonical.partition('/msg/')
        for path in self._files(package, name):
            if path.is_file():
                self._note(path)
                message = parse_message(read_definition(path), canonical, path)
                self._cache[canonical] = message
                return message
        raise MessageError(
            canonical,
            'no message definition found',
            'add its package to --msg-path or check the type name',
        )

    def source_of(self, type_name: str) -> TypeSource:
        """
        Return where the definition of `type_name` was resolved from.

        The hash covers the parsed definition, so two files that parse the
        same way share it: comments and blank space never move a banner.

        :param type_name: the type in any accepted form.
        :return: the definition kind, package and content hash.
        :raises MessageError: if the type has no definition.
        """
        canonical = canonical_type_name(type_name)
        if '/srv/' in canonical:
            return TypeSource(
                kind='srv',
                package=canonical.split('/')[0],
                sha256=_service_digest(self.load_service(canonical)),
            )
        if '/action/' in canonical:
            return TypeSource(
                kind='action',
                package=canonical.split('/')[0],
                sha256=_action_digest(self.load_action(canonical)),
            )
        return TypeSource(
            kind='msg',
            package=canonical.split('/')[0],
            sha256=_message_digest(self.load(canonical)),
        )

    def closure_sources(self, roots: Sequence[str]) -> dict[str, TypeSource]:
        """
        Return the source of every message the roots reach, keyed by type.

        A service or action name expands to its parts, so only messages land
        in the mapping, each carrying its whole definition's digest.

        :param roots: the entry-point types to walk from.
        :return: one source per reachable message.
        :raises MessageError: if a type has no definition.
        """
        found: dict[str, TypeSource] = {}
        pending = [canonical_type_name(root) for root in roots]
        while pending:
            name = pending.pop()
            if name in found:
                continue
            if '/srv/' in name and _service_base(name) is None:
                service = self.load_service(name)
                pending.extend([service.request.type_name, service.response.type_name])
                continue
            if '/action/' in name and _action_base(name) is None:
                action = self.load_action(name)
                pending.extend(
                    [action.goal.type_name, action.result.type_name, action.feedback.type_name]
                )
                continue
            found[name] = self.source_of(name)
            message = self.load(name)
            pending.extend(
                field.type_name
                for field in message.fields
                if '/' in field.type_name and field.type_name not in found
            )
        return found


def repository(
    msg_paths: Sequence[str | Path] = (),
    distro: str = 'jazzy',
    *,
    hermetic: bool = False,
    snapshot_root: Path | None = None,
) -> MessageRepository:
    """
    Build the repository every subcommand resolves from.

    The search order is the message paths, the sourced ROS prefixes, then
    the snapshot for the distro; a hermetic build skips the ambient
    prefixes. Every message path must name a directory.

    :param msg_paths: directories holding message packages.
    :param distro: the snapshot distro to fall back to.
    :param hermetic: ignore `AMENT_PREFIX_PATH` when set.
    :param snapshot_root: the snapshots directory, defaulting to the shipped one.
    :return: the repository.
    :raises MessageError: if a message path is not a directory.
    """
    for entry in msg_paths:
        if not Path(entry).is_dir():
            raise MessageError(
                '--msg-path',
                f"'{entry}' is not a directory",
                'pass a directory holding message packages',
            )
    prefixes: list[Path] = []
    sourced: str | None = None
    if not hermetic:
        ambient = os.environ.get('AMENT_PREFIX_PATH', '')
        prefixes = [Path(entry) for entry in ambient.split(os.pathsep) if entry]
        sourced = os.environ.get('ROS_DISTRO') or None
        if not prefixes:
            sourced = None
    found = MessageRepository(
        msg_paths=list(msg_paths),
        ament_prefix_path=prefixes,
        distro=distro,
        sourced_distro=sourced,
        snapshot_root=snapshot_root,
    )
    for warning in found.warnings:
        print(f'r2s-gen: warning: {warning}', file=sys.stderr)
    return found
