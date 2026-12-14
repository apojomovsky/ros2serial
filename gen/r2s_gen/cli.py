# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The r2s-gen command line: the parser, the subcommands, and the exit codes.

The subcommands that generate code land with the tickets that implement them;
this module is the shell every one of them hangs off.

Exit codes: 0 when the subcommand runs, 1 when an input is bad, 2 when the
command line itself is unusable. A bad input prints one `r2s-gen: error:`
line on stderr and no traceback.
"""

import argparse
import sys

from r2s_gen import bundle
from r2s_gen import config
from r2s_gen import layouts
from r2s_gen import limits
from r2s_gen import typelib
from r2s_gen import vectors
from r2s_gen.msgs import MessageError
from r2s_gen.version import PROTOCOL_VERSION
from r2s_gen.version import __version__


def _print_version(_args: argparse.Namespace) -> int:
    print(f'r2s-gen {__version__}')
    print(f'protocol version {PROTOCOL_VERSION}')
    return 0


def build_parser() -> argparse.ArgumentParser:
    """Build the parser with every subcommand the tool has today."""
    parser = argparse.ArgumentParser(
        prog='r2s-gen',
        description='Generate the ros2serial firmware sources from .msg files and r2s.yaml.',
    )
    subparsers = parser.add_subparsers(dest='command', required=True, metavar='command')
    version = subparsers.add_parser(
        'version', help='print the generator version and the protocol version'
    )
    version.set_defaults(run=_print_version)
    config.add_parser(subparsers)
    layouts.add_parser(subparsers)
    limits.add_parser(subparsers)
    bundle.add_parser(subparsers)
    typelib.add_parser(subparsers)
    vectors.add_parser(subparsers)
    return parser


def main(argv: list[str] | None = None) -> int:
    """
    Run the command line and return the exit code.

    Every subcommand raises its input errors; this maps them to exit 1, so
    the mapping lives in one place instead of once per subcommand.

    :param argv: the arguments to parse, defaulting to the process arguments.
    :return: 0 on success, 1 on a bad input, 2 on a usage error.
    """
    try:
        args = build_parser().parse_args(argv)
    except SystemExit as error:
        return int(error.code or 0)
    try:
        return int(args.run(args))
    except (MessageError, OSError, ValueError, TypeError, RecursionError) as error:
        print(f'r2s-gen: error: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
