# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""A fake gh for the script tests: as strict as the real one, and offline.

It knows only the subcommands and flags the scripts and workflows use, and
rejects any other argument the way gh does, so a call the real gh refuses
fails in a test too. It answers from a JSON state file and appends every
call, with the body file it carried, to a log the tests read.

Limits: it understands the two jq filters the reporters use and refuses any
other, and it prints a job's log even while the run is in progress.
"""

import json
import os
import re
import stat
import sys
from pathlib import Path

# Per subcommand: the flags taking a value, the switches, and how many
# positional arguments gh accepts.
COMMANDS = {
    'issue list': ({'--state', '--limit', '--json', '--jq'}, set(), 0),
    'issue create': ({'--title', '--label', '--body-file'}, set(), 0),
    'issue comment': ({'--body-file'}, set(), 1),
    'issue close': ({'--comment'}, set(), 1),
    'run view': ({'--job', '--json', '--jq'}, {'--log', '--log-failed'}, 1),
    'run watch': ({'--interval'}, {'--exit-status'}, 1),
}
TITLE_FILTER = re.compile(
    r'env\.(\w+) as \$title \| \.\[\] \| select\(\.title == \$title\) \| \.number'
)
JOBS_FILTER = (
    '.jobs[] | select(.conclusion == "failure" or .conclusion == "cancelled")'
    r' | "\(.databaseId) \(.name) \(.conclusion)"'
)


def install(tmp_path, issues=(), jobs=(), job_log=''):
    """Put the fake first on a PATH.

    Args:
        tmp_path: the directory to hold the program, its state and its log.
        issues: (number, title) pairs of the open issues.
        jobs: (id, name, conclusion) triples of the run's jobs.
        job_log: the text every job's log holds.

    Returns:
        The environment to run a script with, and the path of the call log.
    """
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    program = bindir / 'gh'
    program.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{Path(__file__).resolve()}" "$@"\n')
    program.chmod(program.stat().st_mode | stat.S_IXUSR)
    state = tmp_path / 'state.json'
    state.write_text(json.dumps({'issues': issues, 'jobs': jobs, 'job_log': job_log}))
    log = tmp_path / 'gh.log'
    log.write_text('')
    env = {
        'PATH': f'{bindir}{os.pathsep}{os.environ["PATH"]}',
        'FAKE_GH_STATE': str(state),
        'FAKE_GH_LOG': str(log),
    }
    return env, log


def parse(command, args):
    """Split the arguments the way gh does: a value flag eats the next one."""
    valued, switches, most = COMMANDS[command]
    flags, positional = {}, []
    rest = list(args)
    while rest:
        arg = rest.pop(0)
        if arg in valued:
            if not rest:
                sys.exit(f'flag needs an argument: {arg}')
            flags[arg] = rest.pop(0)
        elif arg in switches:
            flags[arg] = True
        elif arg.startswith('-'):
            sys.exit(f'unknown flag: {arg}')
        else:
            positional.append(arg)
    if len(positional) > most:
        sys.exit(f'unknown arguments {positional}')
    return flags, positional


def number(positional):
    """The one run or issue number a command names."""
    if len(positional) != 1 or not positional[0].isdigit():
        sys.exit(f'invalid number: {positional}')
    return int(positional[0])


def issue_list(state, flags):
    """The newest open issues up to the limit, filtered by title."""
    match = TITLE_FILTER.fullmatch(flags.get('--jq', ''))
    if not match:
        sys.exit(f'fake gh cannot evaluate this filter: {flags.get("--jq")}')
    title = os.environ.get(match.group(1))
    newest = sorted(state['issues'], reverse=True)[: int(flags.get('--limit', 30))]
    for found, name in newest:
        if name == title:
            print(found)


def run_view(state, flags, positional):
    """The failed jobs of a run, or the log of one job."""
    if '--job' in flags:
        print(state['job_log'])
        return
    number(positional)
    if flags.get('--jq') != JOBS_FILTER:
        sys.exit(f'fake gh cannot evaluate this filter: {flags.get("--jq")}')
    for job, name, conclusion in state['jobs']:
        if conclusion in ('failure', 'cancelled'):
            print(job, name, conclusion)


def main(argv):
    """Answer one gh call."""
    command = ' '.join(argv[:2])
    if command not in COMMANDS:
        sys.exit(f'unknown command: {command}')
    flags, positional = parse(command, argv[2:])
    if not os.environ.get('GH_REPO'):
        sys.exit('failed to determine base repo: fatal: not a git repository')
    state = json.loads(Path(os.environ['FAKE_GH_STATE']).read_text())
    with open(os.environ['FAKE_GH_LOG'], 'a') as log:
        log.write(f'gh {" ".join(argv)}\n')
        if '--body-file' in flags:
            log.write(Path(flags['--body-file']).read_text())
    if command == 'issue list':
        issue_list(state, flags)
    elif command == 'run view':
        run_view(state, flags, positional)
    elif command != 'issue create':
        number(positional)


if __name__ == '__main__':
    main(sys.argv[1:])
