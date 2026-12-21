# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The advisory clang-tidy baseline over bridge/ and cpp/.

`scripts/clang-tidy.sh` runs the pinned clang-tidy with the bugprone,
cert and clang-analyzer checks over the hand-written bridge and C++
sources, prints the recorded baseline, and stays green on findings: new
findings warn instead of failing, and only a run that analyses nothing
fails. These tests pin the version, wire the section, and drive the
script with a stubbed clang-tidy.
"""

import os
import stat
import subprocess
from pathlib import Path

from repo_fixtures import pinned

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'clang-tidy.sh'
VERSIONS = ROOT / 'ci' / 'versions.env'
BASELINE = ROOT / 'ci' / 'clang-tidy-baseline.txt'

CHECKS = 'bugprone-*,cert-*,clang-analyzer-*'


def stub_tidy(path: Path, finding: str | None = 'stub finding') -> Path:
    """A fake clang-tidy: logs its arguments and reports one warning per TU."""
    path.mkdir(parents=True, exist_ok=True)
    tidy = path / 'clang-tidy'
    lines = [
        '#!/usr/bin/env bash',
        'if [ "$1" = "--version" ]; then echo "stub clang-tidy version 18.0.0"; exit 0; fi',
        f'echo "$@" >> "{path / "calls.log"}"',
    ]
    if finding is not None:
        lines += [
            'for arg in "$@"; do',
            '    case "$arg" in *.cpp)',
            f'        echo "$arg:12:3: warning: {finding} [bugprone-stub-check]" ;;',
            '    esac',
            'done',
        ]
    lines += ['exit 0']
    tidy.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    tidy.chmod(tidy.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return tidy


def run_script(env_extra, *args, cwd=ROOT) -> subprocess.CompletedProcess:
    env = {k: v for k, v in os.environ.items() if not k.startswith('GIT_')}
    env.update(env_extra)
    return subprocess.run(
        ['bash', str(SCRIPT), *args],
        cwd=cwd,
        capture_output=True,
        text=True,
        env=env,
    )


def test_the_clang_tidy_version_is_pinned_in_versions_env():
    assert pinned(VERSIONS, 'CLANG_TIDY_VERSION').isdigit()


def test_the_image_checks_the_clang_tidy_version_at_build_time():
    text = (ROOT / 'Dockerfile').read_text(encoding='utf-8')
    assert 'CLANG_TIDY_VERSION' in text
    assert 'clang-tidy --version' in text


def test_the_lint_section_runs_clang_tidy_advisory():
    text = (ROOT / 'scripts' / 'ci-test.sh').read_text(encoding='utf-8')
    lint = text.split('if wants LINT', 1)[1].split('if wants COMMITS', 1)[0]
    assert 'clang-tidy' in lint, 'the LINT section names no clang-tidy gate'
    assert 'scripts/clang-tidy.sh' in text


def test_the_gate_runs_the_pinned_checks_on_bridge_and_cpp(tmp_path: Path):
    tidy = stub_tidy(tmp_path / 'bin')
    done = run_script({'R2S_CLANG_TIDY_BIN': str(tidy)}, cwd=ROOT)

    assert done.returncode == 0, done.stdout + done.stderr
    calls = (tmp_path / 'bin' / 'calls.log').read_text(encoding='utf-8')
    assert f'--checks={CHECKS}' in calls, calls
    assert 'bridge/r2s_bridge/src/' in calls, calls
    assert 'cpp/src/' in calls, calls


def test_a_new_finding_warns_and_stays_green(tmp_path: Path):
    tidy = stub_tidy(tmp_path / 'bin')
    fixture = tmp_path / 'probe.cpp'
    fixture.write_text('int probe();\n', encoding='utf-8')
    baseline = tmp_path / 'baseline.txt'
    baseline.write_text('# no known findings\n', encoding='utf-8')
    done = run_script(
        {
            'R2S_CLANG_TIDY_BIN': str(tidy),
            'R2S_CLANG_TIDY_BASELINE': str(baseline),
        },
        str(fixture),
    )

    assert done.returncode == 0, done.stdout + done.stderr
    assert '::warning::clang-tidy' in done.stdout, done.stdout + done.stderr
    assert f'{fixture} | bugprone-stub-check | stub finding' in done.stdout


def prose_stub(path: Path) -> Path:
    """A fake clang-tidy that names the file in prose without analysing it."""
    path.mkdir(parents=True, exist_ok=True)
    tidy = path / 'clang-tidy'
    tidy.write_text(
        '#!/usr/bin/env bash\n'
        'if [ "$1" = "--version" ]; then echo "stub clang-tidy version 18.0.0"; exit 0; fi\n'
        'for arg in "$@"; do\n'
        '    case "$arg" in *.cpp) echo "cannot open $arg: pretend" ;;\n'
        '    esac\n'
        'done\n'
        'exit 0\n',
        encoding='utf-8',
    )
    tidy.chmod(tidy.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return tidy


def test_a_prose_mention_of_a_file_is_not_analysis(tmp_path: Path):
    tidy = prose_stub(tmp_path / 'bin')
    fixture = tmp_path / 'probe.cpp'
    fixture.write_text('int probe();\n', encoding='utf-8')
    done = run_script({'R2S_CLANG_TIDY_BIN': str(tidy)}, str(fixture))

    assert done.returncode != 0, done.stdout + done.stderr
    assert 'analysed no translation unit' in done.stdout + done.stderr


def test_a_silent_no_run_fails(tmp_path: Path):
    tidy = stub_tidy(tmp_path / 'bin', finding=None)
    fixture = tmp_path / 'probe.cpp'
    fixture.write_text('int probe();\n', encoding='utf-8')
    done = run_script({'R2S_CLANG_TIDY_BIN': str(tidy)}, str(fixture))

    assert done.returncode != 0, done.stdout + done.stderr
    assert 'clang-tidy' in done.stdout + done.stderr


def test_the_baseline_names_findings_as_file_check_message():
    assert BASELINE.is_file(), 'ci/clang-tidy-baseline.txt is missing'
    entries = [
        line.strip()
        for line in BASELINE.read_text(encoding='utf-8').splitlines()
        if line.strip() and not line.strip().startswith('#')
    ]
    for entry in entries:
        assert len(entry.split(' | ')) == 3, f'bad baseline entry: {entry!r}'
