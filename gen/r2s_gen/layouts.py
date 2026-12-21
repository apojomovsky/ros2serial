# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The `generate` subcommand: firmware sources plus the wrapper a build consumes.

`topics.generate` makes the header and source pair; a layout adds the wrapper
file its toolchain reads (`CMakeLists.txt`, `library.properties`,
`library.json`) and fixes the exact file set, so a test pins what each layout
writes. Every file names the generator version and the config hash, as a
comment or a manifest field where the format allows no comments, so a stale
copy identifies the configuration it came from. The banners name the config
by its basename, or relative to `--source-root`, or as `--source-label`, so
no absolute checkout path reaches a file.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from collections.abc import Mapping
from pathlib import Path

from r2s_gen import actions
from r2s_gen import bounds
from r2s_gen import config
from r2s_gen import docs
from r2s_gen import escaping
from r2s_gen import msgs
from r2s_gen import services
from r2s_gen import topics
from r2s_gen.bounds import ResolvedMessage
from r2s_gen.config import Config
from r2s_gen.msgs import MessageError
from r2s_gen.version import __version__

LAYOUTS = ('arduino', 'cmake', 'platformio')

_FILES = {
    'cmake': ('r2s_generated.h', 'r2s_generated.c', 'CMakeLists.txt'),
    'arduino': ('library.properties', 'src/r2s_generated.h', 'src/r2s_generated.c'),
    'platformio': ('library.json', 'src/r2s_generated.h', 'src/r2s_generated.c'),
}


def files_for(layout: str) -> tuple[str, ...]:
    """
    Return the exact relative paths `generate` writes for `layout`, in build order.

    :param layout: the layout name.
    :return: the relative paths.
    :raises MessageError: if the layout is unknown.
    """
    try:
        return _FILES[layout]
    except KeyError:
        raise MessageError(
            '--layout',
            f"unknown layout '{layout}'",
            'use one of: arduino, cmake, platformio',
        ) from None


def _defined(header: str, name: str) -> bool:
    """Whether the header names `name`, with or without a value."""
    return re.search(rf'^#define {name}([ \t]|$)', header, re.MULTILINE) is not None


def build_defines(header: str, source: str = 'r2s_generated.h') -> list[str]:
    """
    Return the -D flags a non-CMake build needs.

    The codec flag plus the header's limits.

    :param header: the generated header text.
    :param source: the file the error names.
    :return: the define flags.
    :raises MessageError: if the header names no limit.
    """
    defines = ['R2S_WITH_CODEC']
    for name in ('R2S_MAX_FRAME', 'R2S_MAX_NEST', 'R2S_TOPIC_MAX_COUNT'):
        match = re.search(rf'^#define {name}[ \t]+([0-9]+)u$', header, re.MULTILINE)
        if match is not None:
            defines.append(f'{name}={match.group(1)}')
        elif name != 'R2S_TOPIC_MAX_COUNT' or _defined(header, name):
            raise MessageError(source, f'no {name} limit', 'regenerate the sources')
    return defines


def generate(
    loaded: Config,
    resolved: Mapping[str, ResolvedMessage],
    repository: msgs.MessageRepository,
    layout: str,
    source: str = 'r2s.yaml',
    *,
    source_root: str | None = None,
    source_label: str | None = None,
) -> dict[str, str]:
    """
    Generate the layout's files for `loaded`.

    The banners name the display form of the config path, so the same config
    generates byte-identical files from any directory; errors name the path.

    :param loaded: the configuration.
    :param resolved: the resolved messages.
    :param repository: the messages to resolve from.
    :param layout: the wrapper to emit.
    :param source: the file the errors name.
    :param source_root: the directory the banners show the config relative to.
    :param source_label: the name the banners show for the config.
    :return: relative path to file text, in build order.
    :raises MessageError: if the layout or handshake is unsupported.
    """
    files_for(layout)
    if loaded.handshake != 'full':
        raise MessageError(
            source,
            'compact handshakes need the node map, which generate does not emit yet',
            'use handshake: full',
        )
    header, code = topics.generate(
        loaded,
        resolved,
        repository,
        source,
        source_root=source_root,
        source_label=source_label,
    )
    digest = topics.config_hash(loaded)
    display = topics.display_source(source, source_root, source_label)
    if layout == 'cmake':
        return {
            'r2s_generated.h': header,
            'r2s_generated.c': code,
            'CMakeLists.txt': _cmake_lists(display, digest),
        }
    if layout == 'platformio':
        return {
            'library.json': _library_json(loaded.node, display, digest, build_defines(header)),
            'src/r2s_generated.h': header,
            'src/r2s_generated.c': code,
        }
    return {
        'library.properties': _library_properties(loaded.node, display, digest),
        'src/r2s_generated.h': header,
        'src/r2s_generated.c': code,
    }


def _cmake_lists(source: str, digest: str) -> str:
    lines = [
        topics.banner('#', source, digest),
        'cmake_minimum_required(VERSION 3.22)',
        'project(r2s_generated C)',
        '',
        'set(CMAKE_C_STANDARD 99)',
        'set(CMAKE_C_STANDARD_REQUIRED ON)',
        'set(CMAKE_C_EXTENSIONS OFF)',
        '',
        '# The portable core this library builds: pass -DR2S_CORE_DIR=<dir> naming',
        '# the checkout whose src/ holds the core sources and whose include/ holds r2s/.',
        'if(NOT R2S_CORE_DIR)',
        '  message(FATAL_ERROR "R2S_CORE_DIR names no core directory '
        '(pass -DR2S_CORE_DIR=<repo>/core)")',
        'endif()',
        'file(GLOB R2S_CORE_SOURCES CONFIGURE_DEPENDS "${R2S_CORE_DIR}/src/*.c")',
        'list(REMOVE_ITEM R2S_CORE_SOURCES "${R2S_CORE_DIR}/src/test_reset.c")',
        '',
        'add_library(r2s_generated STATIC ${R2S_CORE_SOURCES} r2s_generated.c)',
        'target_include_directories(r2s_generated PUBLIC "${R2S_CORE_DIR}/include" '
        '"${CMAKE_CURRENT_SOURCE_DIR}")',
        '# The frame and nesting limits live in the generated header, but the core',
        '# translation units never include it, so the build reads them out as defines.',
        'file(STRINGS r2s_generated.h R2S_MAX_FRAME_LINE '
        'REGEX "^#define R2S_MAX_FRAME[ \\t]+[0-9]+u$")',
        'file(STRINGS r2s_generated.h R2S_MAX_NEST_LINE '
        'REGEX "^#define R2S_MAX_NEST[ \\t]+[0-9]+u$")',
        'file(STRINGS r2s_generated.h R2S_TOPIC_MAX_COUNT_LINE '
        'REGEX "^#define R2S_TOPIC_MAX_COUNT[ \\t]+[0-9]+u$")',
        'file(STRINGS r2s_generated.h R2S_TOPIC_MAX_COUNT_ANY '
        'REGEX "^#define R2S_TOPIC_MAX_COUNT([ \\t]|$)")',
        'if(NOT R2S_MAX_FRAME_LINE OR NOT R2S_MAX_NEST_LINE)',
        '  message(FATAL_ERROR "r2s_generated.h names no frame or nesting limit")',
        'endif()',
        'if(R2S_TOPIC_MAX_COUNT_ANY AND NOT R2S_TOPIC_MAX_COUNT_LINE)',
        '  message(FATAL_ERROR "r2s_generated.h names a malformed topic limit")',
        'endif()',
        'string(REGEX MATCH "^#define R2S_MAX_FRAME[ \\t]+([0-9]+)u$" _ignored '
        '"${R2S_MAX_FRAME_LINE}")',
        'set(R2S_GENERATED_DEFS R2S_WITH_CODEC R2S_MAX_FRAME=${CMAKE_MATCH_1})',
        'string(REGEX MATCH "^#define R2S_MAX_NEST[ \\t]+([0-9]+)u$" _ignored '
        '"${R2S_MAX_NEST_LINE}")',
        'list(APPEND R2S_GENERATED_DEFS R2S_MAX_NEST=${CMAKE_MATCH_1})',
        'if(R2S_TOPIC_MAX_COUNT_LINE)',
        '  string(REGEX MATCH "^#define R2S_TOPIC_MAX_COUNT[ \\t]+([0-9]+)u$" _ignored',
        '    "${R2S_TOPIC_MAX_COUNT_LINE}")',
        '  list(APPEND R2S_GENERATED_DEFS R2S_TOPIC_MAX_COUNT=${CMAKE_MATCH_1})',
        'endif()',
        'target_compile_definitions(r2s_generated PUBLIC ${R2S_GENERATED_DEFS})',
        '# R2S_WERROR=ON turns warnings into errors. It stays OFF by default so the',
        '# ROS build farm and users build with warnings on; our own CI passes',
        '# R2S_WERROR=ON, so a new warning from our code still fails a pull request.',
        'option(R2S_WERROR "Treat compiler warnings as errors" OFF)',
        'set(R2S_WERROR_FLAG "")',
        'if(R2S_WERROR)',
        '  set(R2S_WERROR_FLAG -Werror)',
        'endif()',
        'target_compile_options(r2s_generated PRIVATE',
        '    -pedantic -Wall -Wextra ${R2S_WERROR_FLAG} -Wconversion -Wshadow',
        '    -Wstrict-prototypes -Wmissing-prototypes -Wundef)',
        '',
    ]
    return '\n'.join(lines)


def _library_json(node: str, source: str, digest: str, defines: list[str]) -> str:
    """Render the PlatformIO library manifest for the generated sources."""
    safe = escaping.c_comment_text(node)
    manifest = {
        'name': safe,
        'version': __version__,
        'description': f'ros2serial firmware sources for {safe}',
        'keywords': 'ros2serial',
        'repository': {
            'type': 'git',
            'url': 'https://github.com/apojomovsky/ros2serial',
        },
        'authors': [{'name': 'ros2serial contributors'}],
        'license': 'MIT',
        'frameworks': 'arduino',
        'platforms': ['atmelavr', 'espressif32'],
        'headers': 'r2s_generated.h',
        'build': {'flags': [f'-D{define}' for define in defines]},
    }
    stamped = {'generated': topics.banner('', source, digest).strip(), **manifest}
    return json.dumps(stamped, indent=4) + '\n'


def _library_properties(node: str, source: str, digest: str) -> str:
    """Render the Arduino library metadata for the generated sources, AVR and ESP32."""
    safe = escaping.c_comment_text(node)
    lines = [
        topics.banner('#', source, digest),
        f'name={safe}',
        f'version={__version__}',
        'author=ros2serial contributors',
        'maintainer=ros2serial contributors',
        f'sentence=ros2serial firmware sources for {safe}',
        'paragraph=Generated by r2s-gen; pairs with the ros2serial bridge over a serial link.',
        'category=Communication',
        'url=https://github.com/apojomovsky/ros2serial',
        'architectures=avr,esp32',
        'includes=r2s_generated.h',
        '',
    ]
    return '\n'.join(lines)


def add_parser(subparsers: argparse._SubParsersAction) -> argparse.ArgumentParser:
    """Add the `generate` subcommand to the command line."""
    parser = subparsers.add_parser(
        'generate',
        help='write the firmware sources and the layout wrapper for a config',
        description='Generate the firmware sources for r2s.yaml plus the wrapper '
        "the layout's toolchain reads, writing every file under the out directory.",
    )
    parser.add_argument('--config', required=True, help='the r2s.yaml configuration file')
    parser.add_argument('--out', required=True, help='the directory receiving the layout files')
    parser.add_argument(
        '--msg-path',
        action='append',
        default=[],
        metavar='DIR',
        help='search DIR for message packages; repeatable',
    )
    parser.add_argument(
        '--layout',
        default='arduino',
        help='the wrapper to emit: arduino, cmake or platformio (default arduino)',
    )
    parser.add_argument(
        '--source-root',
        default=None,
        metavar='DIR',
        help='name the config in banners relative to DIR (default: the basename)',
    )
    parser.add_argument(
        '--source-label',
        default=None,
        metavar='TEXT',
        help='name the config TEXT in banners, over --source-root and the basename',
    )
    parser.add_argument(
        '--depfile',
        default=None,
        metavar='FILE',
        help='write a Makefile depfile naming every definition file read',
    )
    parser.set_defaults(run=run)
    return docs.note(parser)


def _escape(path: str) -> str:
    """Escape a depfile path for Make and Ninja."""
    return path.replace('\\', '\\\\').replace(' ', '\\ ').replace('#', '\\#').replace(':', '\\:')


def write_depfile(path: str, out: str, files: dict[str, str], inputs: list[str]) -> None:
    """Write a Makefile depfile naming the layout outputs and every input read.

    :param path: the depfile to write, creating parent directories as needed.
    :param out: the directory receiving the layout files.
    :param files: relative path to file text, as `generate` returns.
    :param inputs: the absolute input paths the outputs were built from.
    """
    root = Path(out).absolute()
    targets = ' '.join(_escape(str(root / name)) for name in files)
    deps = ' '.join(_escape(entry) for entry in inputs)
    depfile = Path(path)
    depfile.parent.mkdir(parents=True, exist_ok=True)
    depfile.write_text(f'{targets}: {deps}\n', encoding='utf-8')


def run(args: argparse.Namespace) -> int:
    """Write the layout files for the config; a bad input raises for cli.main to report."""
    loaded = config.load(args.config)
    repository = _repository(args, loaded.distro)
    roots = (
        [topic.type_name for topic in loaded.topics]
        + services.roots(loaded)
        + actions.roots(loaded)
    )
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    files = generate(
        loaded,
        resolved,
        repository,
        args.layout,
        args.config,
        source_root=args.source_root,
        source_label=args.source_label,
    )
    _write(args.out, files)
    if args.depfile is not None:
        inputs = [str(Path(args.config).absolute())]
        inputs.extend(str(path) for path in repository.files_read)
        write_depfile(args.depfile, args.out, files, inputs)
    for name in files:
        print(name)
    return 0


def repository(msg_paths: list[str], distro: str) -> msgs.MessageRepository:
    """Build the repository from the message paths, the sourced prefixes and the distro."""
    for entry in msg_paths:
        if not Path(entry).is_dir():
            raise MessageError(
                '--msg-path',
                f"'{entry}' is not a directory",
                'pass a directory holding message packages',
            )
    prefixes = [
        Path(entry) for entry in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if entry
    ]
    sourced = sourced_distro()
    if not prefixes:
        sourced = None
    found = msgs.MessageRepository(
        msg_paths=msg_paths,
        ament_prefix_path=prefixes,
        distro=distro,
        sourced_distro=sourced,
    )
    for warning in found.warnings:
        print(f'r2s-gen: warning: {warning}', file=sys.stderr)
    return found


def sourced_distro() -> str | None:
    """Return the ROS distro the environment sources, if any."""
    return os.environ.get('ROS_DISTRO') or None


def limit_defines(header: str, name: str, options: list[str]) -> list[str]:
    """
    Emit the CMake lines that pass a generated header's limits to a build.

    The core's translation units never include the header, so a build reads
    the limits out of it as defines instead.
    """
    lines = [
        f'file(STRINGS {header} R2S_MAX_FRAME_LINE REGEX "^#define R2S_MAX_FRAME[ \\t]+[0-9]+u$")',
        f'file(STRINGS {header} R2S_MAX_NEST_LINE REGEX "^#define R2S_MAX_NEST[ \\t]+[0-9]+u$")',
        'if(NOT R2S_MAX_FRAME_LINE OR NOT R2S_MAX_NEST_LINE)',
        f'  message(FATAL_ERROR "{header} names no frame or nesting limit")',
        'endif()',
        'string(REGEX MATCH "^#define R2S_MAX_FRAME[ \\t]+([0-9]+)u$" _ignored '
        '"${R2S_MAX_FRAME_LINE}")',
        'set(R2S_GENERATED_DEFS R2S_WITH_CODEC R2S_MAX_FRAME=${CMAKE_MATCH_1})',
        'string(REGEX MATCH "^#define R2S_MAX_NEST[ \\t]+([0-9]+)u$" _ignored '
        '"${R2S_MAX_NEST_LINE}")',
        'list(APPEND R2S_GENERATED_DEFS R2S_MAX_NEST=${CMAKE_MATCH_1})',
        f'target_compile_definitions({name} PUBLIC ${{R2S_GENERATED_DEFS}})',
    ]
    lines += [f'target_compile_options({name} PRIVATE', *options, ')']
    return lines


def _repository(args: argparse.Namespace, distro: str) -> msgs.MessageRepository:
    """Build the repository from the parsed arguments."""
    return repository(args.msg_path, distro)


def _write(out: str, files: dict[str, str]) -> None:
    """Write every layout file under `out`, creating directories as needed."""
    root = Path(out)
    for name, text in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        try:
            path.write_text(text, encoding='utf-8')
        except OSError as error:
            raise OSError(f'cannot write {path} ({error}); check the out directory') from error
