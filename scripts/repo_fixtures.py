# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Shared git, repository and workflow helpers for the script tests.

The script tests build throwaway repositories, read pinned versions and
workflow files, and run build scripts with an isolated environment. Each
test file used to hand-write these helpers, drifting apart; this module
holds the single implementations, so each test file keeps only its cases.
"""

import os
import subprocess
import sys
from pathlib import Path

import yaml


def _scrubbed(extra=None):
    """The caller environment without any repository-local git variables."""
    env = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
    if extra:
        env.update(extra)
    return env


def git(repo, *args, stdin=None):
    """Run git in a throwaway repository without the caller's git variables."""
    return subprocess.run(
        ['git', *args],
        cwd=repo,
        input=stdin,
        capture_output=True,
        text=True,
        check=True,
        env=_scrubbed(),
    )


def run(args, cwd, env_extra=None, stdin=None):
    """Run a hook or helper without inheriting the caller's git variables."""
    return subprocess.run(
        args, cwd=cwd, input=stdin, capture_output=True, text=True, env=_scrubbed(env_extra)
    )


def init_repo(repo, branch='master'):
    """Create a repository with the committer identity the tests share."""
    repo = Path(repo)
    repo.mkdir(parents=True, exist_ok=True)
    git(repo, 'init', '-q', '-b', branch)
    git(repo, 'config', 'user.email', 't@example.com')
    git(repo, 'config', 'user.name', 't')
    return repo


def commit(repo, files, message):
    """Write files into a repository and commit them with one message."""
    repo = Path(repo)
    for name, text in files.items():
        (repo / name).parent.mkdir(parents=True, exist_ok=True)
        (repo / name).write_text(text)
    git(repo, 'add', '-A')
    git(repo, 'commit', '-q', '-m', message)


def fixture(tmp_path, branch='feat/1-thing', start_files=None):
    """A bare origin, a main clone on master, and a worktree on a branch."""
    start = {'README.md': '# x\n'} if start_files is None else dict(start_files)
    origin = Path(tmp_path) / 'origin.git'
    git(tmp_path, 'init', '-q', '--bare', '-b', 'master', str(origin))
    main = init_repo(Path(tmp_path) / 'main')
    git(main, 'remote', 'add', 'origin', str(origin))
    commit(main, start, 'chore: start')
    git(main, 'push', '-q', 'origin', 'master')
    git(main, 'worktree', 'add', '-q', '.worktrees/feat', '-b', branch)
    return main, main / '.worktrees' / 'feat'


def load_workflow(path):
    """Parse one workflow YAML file, failing loudly when it is missing."""
    path = Path(path)
    assert path.is_file(), f'{path.name} is missing'
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def pinned(versions, name):
    """The value ci/versions.env pins for one variable name."""
    for line in Path(versions).read_text(encoding='utf-8').splitlines():
        if line.startswith(name + '='):
            return line.split('=', 1)[1]
    raise AssertionError(f'ci/versions.env names no {name}')


def run_build(args, cwd, tmp_path, extra_env=None, timeout=300):
    """Run a build script with the interpreter first and a cache under tmp."""
    path = os.pathsep.join([str(Path(sys.executable).parent), '/usr/bin:/bin:/usr/local/bin'])
    env = {
        'PATH': path,
        'HOME': str(tmp_path),
        'R2S_BUILD_DIR': str(Path(tmp_path) / 'b'),
        'R2S_CACHE_DIR': str(Path(tmp_path) / 'cache'),
    }
    if extra_env:
        env.update(extra_env)
    return subprocess.run(args, cwd=cwd, env=env, capture_output=True, text=True, timeout=timeout)
