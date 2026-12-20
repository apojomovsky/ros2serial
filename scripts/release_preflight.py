# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Say whether a commit is releasable, one line per gate.

The preflight reads the six release gates for the commit at HEAD, the
current master commit when run on master: the
nightly result on that commit, the rehearsal result on that commit, the
dry-run version, the isolated build from the rehearsal, the open pull
requests, and the docs sign-off. Each line reports go with the evidence
or no-go with the reason and the command that fixes it. The first line
carries the verdict.

Exit codes: 0 when every selected check is go, 1 when any check is
no-go, 2 when the preflight itself cannot run (no git checkout, no gh,
or a failed GitHub query).
"""

import argparse
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import docs_signoff_check

CHECKS = ('nightly', 'rehearsal', 'dry-run', 'isolated', 'open-prs', 'sign-off')
REHEARSAL_STEP = 'Confirm the publish guard on a rehearsal'
NIGHTLY_FIX = 'gh workflow run nightly.yml'
REHEARSAL_FIX = 'gh workflow run release.yml --ref <branch> -F rehearsal=true'
PRS_FIX = 'gh pr list --state open'
RERUN = 'make release-preflight'


class Error(Exception):
    """The preflight itself failed, so no verdict is possible."""


def git(repo: str, *args: str) -> str:
    """Run git in the repository and return its stripped stdout."""
    out = subprocess.run(['git', '-C', repo, *args], capture_output=True, text=True)
    if out.returncode != 0:
        raise Error(f'git {" ".join(args)} failed: {out.stderr.strip().splitlines()[-1]}')
    return out.stdout.strip()


def gh(repo: str, *args: str) -> object:
    """Run gh in the repository and parse its stdout as JSON."""
    exe = shutil.which('gh')
    if exe is None:
        raise Error("gh not found: install the GitHub CLI and run 'gh auth login'")
    out = subprocess.run([exe, *args], cwd=repo, capture_output=True, text=True)
    if out.returncode != 0:
        tail = out.stderr.strip().splitlines()
        raise Error(f'gh {" ".join(args[:2])} failed: {tail[-1] if tail else "no error"}')
    try:
        return json.loads(out.stdout)
    except json.JSONDecodeError as exc:
        raise Error(f'gh printed no JSON: {exc}') from exc


def commit_of(repo: str) -> str:
    """The full SHA the preflight judges."""
    return git(repo, 'rev-parse', '--verify', 'HEAD')


def short(sha: str) -> str:
    """The 12-character display form of a SHA."""
    return sha[:12]


def check_nightly(runs: list, sha: str) -> tuple:
    """The nightly verdict: green only on this exact commit."""
    ordered = sorted(runs, key=lambda run: run.get('createdAt', ''), reverse=True)
    on = [run for run in ordered if run.get('headSha') == sha]
    good = [run for run in on if run.get('conclusion') == 'success']
    if good:
        return True, f'green on {short(sha)} ({good[0].get("url")})'
    if on:
        state = on[0].get('conclusion') or on[0].get('status')
        return False, f'{state} on {short(sha)} ({on[0].get("url")}); fix: {NIGHTLY_FIX}'
    if ordered:
        return (
            False,
            f'latest run is on {short(ordered[0].get("headSha", "?"))}, '
            f'not {short(sha)}; fix: {NIGHTLY_FIX}',
        )
    return False, f'no nightly run found; fix: {NIGHTLY_FIX}'


def rehearsal_jobs(dispatches: list, jobs_of, sha: str):
    """The jobs of the newest green rehearsal on this commit, if any."""
    for run in dispatches:
        if run.get('headSha') != sha or run.get('conclusion') != 'success':
            continue
        jobs = jobs_of(run['databaseId'])
        names = [job for job in jobs if job.get('name') == 'publish']
        steps = names[0].get('steps') or [] if names else []
        if any(
            step.get('name') == REHEARSAL_STEP and step.get('conclusion') == 'success'
            for step in steps
        ):
            return run, jobs
    return None, None


def check_rehearsal(dispatches: list, jobs_of, sha: str) -> tuple:
    """The rehearsal verdict: a publish guard that rehearsed this commit."""
    ordered = sorted(dispatches, key=lambda run: run.get('createdAt', ''), reverse=True)
    run, jobs = rehearsal_jobs(ordered, jobs_of, sha)
    if run is not None:
        return True, f'green on {short(sha)} ({run.get("url")})', jobs
    on = [run for run in ordered if run.get('headSha') == sha]
    if not on:
        return False, f'no rehearsal on {short(sha)}; fix: {REHEARSAL_FIX}', None
    bad = [run for run in on if run.get('conclusion') not in (None, '', 'success')]
    if bad:
        state = bad[0].get('conclusion') or bad[0].get('status')
        return False, f'{state} on {short(sha)} ({bad[0].get("url")}); fix: {REHEARSAL_FIX}', None
    running = [run for run in on if not run.get('conclusion')]
    if running:
        return (
            False,
            f'still running on {short(sha)} ({running[0].get("url")}); '
            f'fix: wait for it, then re-run {RERUN}',
            None,
        )
    return False, f'no rehearsal on {short(sha)}; fix: {REHEARSAL_FIX}', None


def check_isolated(jobs, sha: str) -> tuple:
    """The isolated verdict: the rehearsal's isolated jobs, all green."""
    if jobs is None:
        return False, (
            f'no rehearsal on {short(sha)} carries an isolated build; fix: {REHEARSAL_FIX}'
        )
    isolated = []
    for job in jobs:
        label = job.get('name', '').split('/')[-1].strip()
        if label == 'isolated' or label.startswith('isolated '):
            isolated.append(job)
    if not isolated:
        return False, (f'rehearsal on {short(sha)} carries no isolated jobs; fix: {REHEARSAL_FIX}')
    bad = [job.get('name', '?') for job in isolated if job.get('conclusion') != 'success']
    if bad:
        return False, f'{", ".join(bad)} not green on {short(sha)}; fix: {REHEARSAL_FIX}'
    return True, f'{len(isolated)} jobs green on {short(sha)}'


def check_dry_run(repo: str) -> tuple:
    """The dry-run verdict: the next version, or why there is none."""
    script = Path(__file__).resolve().parent / 'release.sh'
    out = subprocess.run(
        ['bash', str(script), '--dry-run', '--bump', 'auto'],
        cwd=repo,
        capture_output=True,
        text=True,
    )
    if out.returncode != 0:
        lines = out.stdout.strip().splitlines()
        reason = lines[-1] if lines else 'dry run failed'
        return False, f'{reason}; fix: land a releasable commit, then re-run {RERUN}'
    match = re.search(r'next version: (\S+)', out.stdout)
    if not match:
        return False, 'dry run printed no version; fix: bash scripts/release.sh --dry-run'
    return True, f'next version {match.group(1)}'


def check_open_prs(prs: list) -> tuple:
    """The open-PR verdict: nothing may merge between the cut and the tag."""
    if not prs:
        return True, 'none open'
    names = ', '.join(f'#{item.get("number")} {item.get("title")}' for item in prs)
    return False, f'{names}; fix: merge or close them ({PRS_FIX})'


def check_signoff(repo: str) -> tuple:
    """The sign-off verdict: it names the previous release, not a new cut."""
    try:
        _, sha, version = docs_signoff_check.resolve(repo)
    except docs_signoff_check.Refusal as exc:
        return False, f'{exc}; fix: re-audit the docs at the release commit, then re-run {RERUN}'
    return True, f'names {short(sha)} (version {version})'


def selected_checks(names: str) -> list:
    """The requested checks in canonical order, or a usage error."""
    wanted = [name.strip() for name in names.split(',') if name.strip()]
    unknown = [name for name in wanted if name not in CHECKS]
    if unknown:
        raise Error(f'unknown checks: {", ".join(unknown)} (want: {", ".join(CHECKS)})')
    return [name for name in CHECKS if name in wanted]


def collect(repo: str, selected: list) -> tuple:
    """Run the selected checks and return the commit with the verdict lines."""
    sha = commit_of(repo)
    wanted = set(selected)
    lines = []

    def jobs_of(database_id: int) -> list:
        return gh(repo, 'run', 'view', str(database_id), '--json', 'jobs')['jobs']

    if 'nightly' in wanted:
        runs = gh(
            repo,
            'run',
            'list',
            '--workflow',
            'nightly.yml',
            '--branch',
            'master',
            '--limit',
            '20',
            '--json',
            'databaseId,number,headSha,conclusion,status,url,event,createdAt',
        )
        ok, detail = check_nightly(runs, sha)
        lines.append(('nightly', ok, detail))

    rehearsal_outcome = None
    if 'rehearsal' in wanted or 'isolated' in wanted:
        dispatches = gh(
            repo,
            'run',
            'list',
            '--workflow',
            'release.yml',
            '--event',
            'workflow_dispatch',
            '--limit',
            '20',
            '--json',
            'databaseId,number,headSha,conclusion,status,url,createdAt',
        )
        rehearsal_outcome = check_rehearsal(dispatches, jobs_of, sha)

    if 'rehearsal' in wanted:
        ok, detail, _ = rehearsal_outcome
        lines.append(('rehearsal', ok, detail))

    if 'dry-run' in wanted:
        ok, detail = check_dry_run(repo)
        lines.append(('dry-run', ok, detail))

    if 'isolated' in wanted:
        ok, detail = check_isolated(rehearsal_outcome[2], sha)
        lines.append(('isolated', ok, detail))

    if 'open-prs' in wanted:
        prs = gh(
            repo, 'pr', 'list', '--state', 'open', '--limit', '100', '--json', 'number,title,url'
        )
        ok, detail = check_open_prs(prs)
        lines.append(('open-prs', ok, detail))

    if 'sign-off' in wanted:
        ok, detail = check_signoff(repo)
        lines.append(('sign-off', ok, detail))

    return sha, lines


def main(argv=None) -> int:
    """Run the selected checks and print the verdict with one line per check."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--repo', default='.')
    parser.add_argument('--checks', default=','.join(CHECKS))
    args = parser.parse_args(argv)
    try:
        selected = selected_checks(args.checks)
        sha, lines = collect(args.repo, selected)
    except Error as exc:
        print(f'release-preflight: {exc}', file=sys.stderr)
        return 2
    failing = [name for name, ok, _ in lines if not ok]
    if failing:
        print(f'no-go: {sha} is not releasable ({", ".join(failing)})')
    else:
        print(f'go: {sha} is releasable')
    for name, ok, detail in lines:
        print(f'{name}: {"go" if ok else "no-go"} - {detail}')
    return 1 if failing else 0


if __name__ == '__main__':
    sys.exit(main())
