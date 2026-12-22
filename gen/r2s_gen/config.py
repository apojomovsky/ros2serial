# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
Config loading: r2s.yaml into a validated model, with golden error messages.

Validation runs against the shipped JSON Schema, and every rejection becomes a
MessageError of file, key path, what is wrong and how to fix it. The command
line prints those unchanged, so the golden tests pin both layers at once.
"""

from __future__ import annotations

import argparse
import json
import re
from collections.abc import Sequence
from dataclasses import dataclass
from dataclasses import field
from pathlib import Path
from typing import Any

from r2s_gen import docs
from r2s_gen import escaping
from r2s_gen.bounds import BoundsError
from r2s_gen.msgs import MessageError

SCHEMA_PATH = Path(__file__).resolve().parent / 'schema' / 'r2s.schema.json'

_REQUIRED_FIX = {
    'node': 'add node: <name>',
    'topics': 'add topics: with one entry per topic',
    'name': 'add name: <topic>',
    'type': 'add type: <package/msg/Type>',
    'direction': 'add direction: pub or direction: sub',
    'services': 'add services: with one entry per service',
    'role': 'add role: server or role: client',
    'actions': 'add actions: with one entry per action',
}

_SERVICE_REQUIRED_FIX = {
    'name': 'add name: <service>',
    'type': 'add type: <package/srv/Type>',
    'role': 'add role: server or role: client',
}

_ACTION_REQUIRED_FIX = {
    'name': 'add name: <action>',
    'type': 'add type: <package/action/Type>',
}

_TYPE_PROBLEM_FIX = {
    'node': ('expected a string', 'write the node name, such as node: base_controller'),
    'features': ('expected a list', 'write one feature per line, such as features: [time, log]'),
    'topics': ('expected a list', 'write one entry per topic, starting each with - name: <topic>'),
    'services': (
        'expected a list',
        'write one entry per service, starting each with - name: <service>',
    ),
    'actions': (
        'expected a list',
        'write one entry per action, starting each with - name: <action>',
    ),
    'name': ('expected a string', 'write the topic name, such as name: battery'),
    'type': ('expected a string', 'write package/msg/Type, such as std_msgs/msg/Float32'),
    'direction': ('expected a string', 'write direction: pub or direction: sub'),
    'qos': ('expected a string', 'use one of: best_effort, keep_latest, reliable'),
    'narrow_float64': (
        'expected true or false',
        'write narrow_float64: true to send float64 fields as binary32',
    ),
    'bounds': ('expected a mapping', 'write bounds: with one package/msg/Type.field per line'),
    'limits': ('expected a mapping', 'write limits: with max_frame: <bytes>'),
    'max_frame': ('expected an integer', 'give a whole number of bytes'),
}

_ENUM_KIND = {'distro': 'a known distro', 'features': 'a known feature'}

_ARTICLE = {
    'array': 'a list',
    'object': 'a mapping',
    'string': 'a string',
    'integer': 'an integer',
    'boolean': 'a boolean',
}


@dataclass(frozen=True)
class Topic:
    """One configured topic: its name, type, direction, and options."""

    name: str
    type_name: str
    direction: str
    qos: str = 'best_effort'
    narrow_float64: bool = False


@dataclass(frozen=True)
class Service:
    name: str
    type_name: str
    role: str


@dataclass(frozen=True)
class Action:
    """One configured action: the MCU serves it under this name."""

    name: str
    type_name: str


@dataclass(frozen=True)
class Config:
    """One validated r2s.yaml: the node, its topics, and its limits."""

    node: str
    topics: tuple[Topic, ...] = ()
    services: tuple[Service, ...] = ()
    actions: tuple[Action, ...] = ()
    distro: str = 'jazzy'
    handshake: str = 'full'
    tier: str = 'M'
    features: tuple[str, ...] = ('time', 'log')
    bounds: dict[str, Any] = field(default_factory=dict)
    max_frame: int | None = None


def load(path: str | Path) -> Config:
    """Read and validate the config file; every problem is a MessageError."""
    raw = _read(path)
    data = _parse(path, raw)
    _string_keys(path, data)
    _check_schema(path, data)
    return _model(path, data)


def _string_keys_in(path: str | Path, data: dict, section: str) -> None:
    """Every mapping key in one list section must be a string."""
    entries = data.get(section)
    if isinstance(entries, list):
        for index, entry in enumerate(entries):
            if isinstance(entry, dict):
                _string_keys_at(f'{path}: {section}[{index}]', entry)


def _string_keys(path: str | Path, data: dict) -> None:
    """Every mapping key must be a string; schema validation assumes string keys."""
    _string_keys_at(str(path), data)
    for section in ('topics', 'services', 'actions'):
        _string_keys_in(path, data, section)
    for section in ('bounds', 'limits'):
        mapping = data.get(section)
        if isinstance(mapping, dict):
            _string_keys_at(f'{path}: {section}', mapping)


def _string_keys_at(where: str, mapping: dict) -> None:
    for key in mapping:
        if not isinstance(key, str):
            raise MessageError(where, f'key {key} must be a string', 'quote the key')


def add_parser(subparsers: argparse._SubParsersAction) -> argparse.ArgumentParser:
    """Add the `check` subcommand to the command line."""
    parser = subparsers.add_parser(
        'check',
        help='validate r2s.yaml and report the first problem',
        description=(
            'Validate the generator config through the generation pipeline without '
            'writing files; exit 1 naming the first problem.'
        ),
    )
    parser.add_argument('--config', required=True, help='the config file to validate')
    parser.add_argument(
        '--msg-path',
        action='append',
        default=[],
        metavar='DIR',
        help='search DIR for message packages; repeatable',
    )
    parser.add_argument(
        '--hermetic',
        action='store_true',
        help='ignore AMENT_PREFIX_PATH and resolve from --msg-path and the snapshot only',
    )
    parser.set_defaults(run=run)
    return docs.note(parser)


def run(args: argparse.Namespace) -> int:
    """Validate the config file; a bad config raises for cli.main to report."""
    # Check runs what generate runs up to emission and drops the files, so a
    # config generate rejects fails here with the same message. The default
    # layout keeps the run free of wrapper choices check takes no stance on.
    # The imports stay local: layouts, services and actions read Config above.
    from r2s_gen import actions
    from r2s_gen import bounds
    from r2s_gen import layouts
    from r2s_gen import services

    loaded = load(Path(args.config))
    repository = layouts.repository(
        args.msg_path, loaded.distro, hermetic=getattr(args, 'hermetic', False)
    )
    roots = (
        [topic.type_name for topic in loaded.topics]
        + services.roots(loaded)
        + actions.roots(loaded)
    )
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    layouts.generate(loaded, resolved, repository, 'arduino', args.config)
    return 0


def _read(path: str | Path) -> str:
    try:
        return Path(path).read_text(encoding='utf-8')
    except UnicodeDecodeError as error:
        raise MessageError(
            str(path), f'cannot read the config ({error})', 'save the file as UTF-8'
        ) from error
    except OSError as error:
        raise MessageError(
            str(path), f'cannot read the config ({error})', 'check the path'
        ) from error


def _parse(path: str | Path, raw: str) -> Any:
    try:
        import yaml
    except ImportError as error:
        raise MessageError(
            str(path),
            'cannot read the config without PyYAML',
            'install it with pip install pyyaml',
        ) from error
    try:
        data = yaml.safe_load(raw)
    except yaml.YAMLError as error:
        raise MessageError(
            str(path), 'not valid YAML', 'fix the indentation and quoting'
        ) from error
    if not isinstance(data, dict):
        raise MessageError(
            str(path), 'the config must be a mapping of keys', 'start the file with node: <name>'
        )
    return data


def _check_schema(path: str | Path, data: dict) -> None:
    try:
        import jsonschema
    except ImportError as error:
        raise MessageError(
            str(path),
            'cannot validate the config without jsonschema',
            'install it with pip install jsonschema',
        ) from error
    schema = json.loads(SCHEMA_PATH.read_text(encoding='utf-8'))
    validator = jsonschema.validators.validator_for(schema)(schema)
    errors = sorted(
        validator.iter_errors(data), key=lambda e: (_location(e.absolute_path), e.validator)
    )
    if errors:
        raise _describe(str(path), data, errors[0])


def _location(parts: Any) -> str:
    """Format a key path such as topics[0].name, or bounds['pkg/msg/Type.field'] for dots."""
    out = ''
    for part in parts:
        if isinstance(part, int):
            out += f'[{part}]'
        elif '.' in part:
            out += f"['{part}']"
        else:
            out += f'.{part}' if out else part
    return out


def _describe(path: str, data: dict, error: Any) -> MessageError:
    """Describe a schema rejection as the golden message: file, path, wrong, and fix."""
    parts = list(error.absolute_path)
    location = _location(parts)
    where = path if not location else f'{path}: {location}'
    if len(parts) == 2 and parts[0] == 'bounds':
        return _describe_bound(where, data['bounds'][parts[1]])
    if error.validator == 'required':
        missing = sorted(key for key in error.validator_value if key not in error.instance)[0]
        fix = _REQUIRED_FIX[missing]
        if parts and parts[0] == 'services':
            fix = _SERVICE_REQUIRED_FIX.get(missing, fix)
        if parts and parts[0] == 'actions':
            fix = _ACTION_REQUIRED_FIX.get(missing, fix)
        return MessageError(where, f"missing required key '{missing}'", fix)
    if error.validator == 'additionalProperties':
        return _describe_unknown(where, error)
    if error.validator == 'type':
        return _describe_type(where, error)
    if error.validator == 'enum':
        return _describe_enum(where, error)
    if error.validator == 'pattern':
        return _describe_pattern(where, error)
    if error.validator == 'minimum':
        return _describe_minimum(where, error)
    return MessageError(where, error.message, 'fix the value')


def _describe_bound(where: str, value: Any) -> MessageError:
    """Describe a bounds value rejection as the golden message, read from the value."""
    if isinstance(value, int) and not isinstance(value, bool):
        return BoundsError(where, 'the bound must be at least 0', 'raise it')
    if not isinstance(value, list):
        return BoundsError(
            where,
            'expected an integer bound or [count, string_bound]',
            'write 24 or [4, 12]',
        )
    if len(value) != 2:
        return BoundsError(
            where,
            'a list bound is [count, string_bound]',
            'give the count and the string bound',
        )
    count, element = value
    if isinstance(count, bool) or not isinstance(count, int):
        return BoundsError(where, 'the sequence bound must be an integer', 'give a whole number')
    if count < 1:
        return BoundsError(where, 'the sequence bound must be at least 1', 'raise it')
    if isinstance(element, bool) or not isinstance(element, int):
        return BoundsError(
            where, 'the string bound must be an integer', 'give a whole number of characters'
        )
    return BoundsError(where, 'the string bound must be at least 0', 'raise it')


def _describe_unknown(path: str, error: Any) -> MessageError:
    properties = error.schema.get('properties', {})
    patterns = error.schema.get('patternProperties', {})
    unknown = sorted(
        key
        for key in error.instance
        if key not in properties
        and not any(re.fullmatch(pattern, str(key)) for pattern in patterns)
    )[0]
    if _location(error.absolute_path) == 'bounds':
        return BoundsError(
            path,
            f"'{unknown}' is not a field path",
            'write package/msg/Type.field, such as std_msgs/msg/Header.frame_id',
        )
    expected = ', '.join(sorted(properties))
    return MessageError(
        path, f"unknown key '{unknown}'", f'remove it (expected one of: {expected})'
    )


def _describe_type(path: str, error: Any) -> MessageError:
    parts = list(error.absolute_path)
    if len(parts) == 2 and parts[0] == 'topics' and isinstance(parts[1], int):
        return MessageError(
            path, 'expected a topic entry', 'write - name: <topic> with type: and direction:'
        )
    key = parts[-1] if parts and isinstance(parts[-1], str) else ''
    problem, fix = _TYPE_PROBLEM_FIX.get(
        key,
        (
            f'expected {_ARTICLE.get(error.validator_value, "a")} {error.validator_value}',
            'fix the value',
        ),
    )
    return MessageError(path, problem, fix)


def _describe_enum(path: str, error: Any) -> MessageError:
    parts = list(error.absolute_path)
    key = parts[-2] if parts and isinstance(parts[-1], int) else (parts[-1] if parts else '')
    kind = _ENUM_KIND.get(key, 'valid')
    return MessageError(
        path,
        f'{error.instance!r} is not {kind}',
        f'use one of: {", ".join(error.validator_value)}',
    )


def _describe_pattern(path: str, error: Any) -> MessageError:
    parts = list(error.absolute_path)
    key = parts[-1] if parts else ''
    value = error.instance
    if key == 'node':
        return MessageError(
            path,
            f"'{value}' is not a valid ROS node name",
            'use letters, digits and underscores, starting with a letter',
        )
    if key == 'name':
        if parts and parts[0] == 'services':
            kind, example = 'service', 'reset'
        elif parts and parts[0] == 'actions':
            kind, example = 'action', 'spin'
        else:
            kind, example = 'topic', 'battery'
        if isinstance(value, str) and value.startswith('/'):
            return MessageError(
                path,
                f"'{value}' is not a relative {kind} name",
                f'drop the leading slash, such as {example}',
            )
        return MessageError(
            path,
            f"'{value}' is not a valid {kind} name",
            'use letters, digits, underscores and slashes, starting with a letter or underscore',
        )
    if key == 'type' and parts and parts[0] == 'services':
        return MessageError(
            path,
            f"'{value}' is not a service type",
            'write package/srv/Type, such as std_srvs/srv/Trigger',
        )
    if key == 'type' and parts and parts[0] == 'actions':
        return MessageError(
            path,
            f"'{value}' is not an action type",
            'write package/action/Type, such as tf2_msgs/action/LookupTransform',
        )
    return MessageError(
        path,
        f"'{value}' is not a message type",
        'write package/msg/Type, such as std_msgs/msg/Float32',
    )


def _describe_minimum(path: str, error: Any) -> MessageError:
    key = error.absolute_path[-1] if error.absolute_path else ''
    if key == 'max_frame':
        return MessageError(path, f'must be at least {error.validator_value}', 'raise it')
    return MessageError(path, f'the bound must be at least {error.validator_value}', 'raise it')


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
        ident = escaping.c_identifier(name)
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


def _model(path: str | Path, data: dict) -> Config:
    """Model the validated mapping as a Config; the schema pins every shape but uniqueness."""
    topics = []
    seen = set()
    for index, entry in enumerate(data['topics']):
        if entry['name'] in seen:
            raise MessageError(
                f'{path}: topics[{index}].name',
                f"duplicate topic name '{entry['name']}'",
                'give each topic its own name',
            )
        seen.add(entry['name'])
        topics.append(
            Topic(
                name=entry['name'],
                type_name=entry['type'],
                direction=entry['direction'],
                qos=entry.get('qos', 'best_effort'),
                narrow_float64=entry.get('narrow_float64', False),
            )
        )
    services = []
    seen_services = set()
    for index, entry in enumerate(data.get('services', [])):
        if entry['name'] in seen_services:
            raise MessageError(
                f'{path}: services[{index}].name',
                f"duplicate service name '{entry['name']}'",
                'give each service its own name',
            )
        seen_services.add(entry['name'])
        services.append(
            Service(
                name=entry['name'],
                type_name=entry['type'],
                role=entry['role'],
            )
        )
    actions = []
    seen_actions = set()
    for index, entry in enumerate(data.get('actions', [])):
        if entry['name'] in seen_actions:
            raise MessageError(
                f'{path}: actions[{index}].name',
                f"duplicate action name '{entry['name']}'",
                'give each action its own name',
            )
        seen_actions.add(entry['name'])
        actions.append(
            Action(
                name=entry['name'],
                type_name=entry['type'],
            )
        )
    bounds = dict(data.get('bounds', {}))
    check_non_empty([topic.name for topic in topics], str(path))
    check_collisions([topic.name for topic in topics], str(path))
    check_collisions(
        [service.name for service in services], str(path), section='services', kind='service'
    )
    check_collisions(
        [action.name for action in actions], str(path), section='actions', kind='action'
    )
    return Config(
        node=data['node'],
        topics=tuple(topics),
        services=tuple(services),
        actions=tuple(actions),
        distro=data.get('distro', 'jazzy'),
        handshake=data.get('handshake', 'full'),
        tier=data.get('tier', 'M'),
        features=tuple(data.get('features', ['time', 'log'])),
        bounds=bounds,
        max_frame=data.get('limits', {}).get('max_frame'),
    )
