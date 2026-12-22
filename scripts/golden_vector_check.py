#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""A golden or vector change names its reason in the PR body.

Golden files and vectors change only on purpose: a pull request touching
gen/tests/golden/ must carry a `Goldens:` line with the reason, and one
touching spec/vectors/ a `Vectors:` line with the reason. A .gitkeep alone
needs no reason. The pr-body.yml docs-surface job runs this check on every
pull request event, reading the script from the base commit so a pull
request cannot relax its own check; the introducing pull request has no
base copy and runs its own. The takeoff ritual runs the same check from
the working tree. The job reruns on body edits, so adding the reason
later passes too.
"""

import argparse
import os
import sys
from pathlib import Path

import pr_body_check


def read_body(args) -> str:
    """The pull request body from a file, an environment variable, or nothing."""
    if args.body_file:
        try:
            return Path(args.body_file).read_text(encoding='utf-8')
        except (OSError, UnicodeDecodeError) as exc:
            print(f'goldens-vectors: cannot read {args.body_file}: {exc}')
            raise SystemExit(2) from exc
    if args.env:
        return os.environ.get(args.env, '')
    return ''


def main(argv=None) -> int:
    """Check the diff against its base for golden and vector reasons."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--base', default='origin/master')
    parser.add_argument('--head', default='HEAD')
    parser.add_argument('--repo', default='.')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--body-file')
    group.add_argument('--env')
    args = parser.parse_args(argv)
    try:
        changed = pr_body_check.changed_files(args.repo, args.base, args.head)
    except SystemExit as exc:
        print(exc)
        return 2
    problems = pr_body_check.evaluate_changed(changed, read_body(args))
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
