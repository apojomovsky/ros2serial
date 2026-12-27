# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The generator stage runs mutmut in a workspace shaped the way it needs.

mutmut names a mutant after the source path it was given and runs pytest
from mutants/. So the package has to sit at the top of the directory mutmut
runs in, and the suite has to be staged beside it. It also spells its
result flag as a value option, so a bare --all exits 2. These tests drive
run-mutation.sh with stubs that model all four facts, and fail when any of
them drifts.
"""

import fnmatch
import json
import os
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
RUNNER = ROOT / 'scripts' / 'run-mutation.sh'

RECORD = """#!/bin/bash
printf '%s %s\\n' "${0##*/}" "$*" >>"$STUB_CALLS"
"""

# Mull joins the directory and the bare name; this mirrors its reporter.
MULL = (
    RECORD
    + """
dir=.
name=
while [ "$#" -gt 0 ]; do
  case "$1" in
    --report-dir) dir=$2; shift 2 ;;
    --report-name) name=$2; shift 2 ;;
    *) shift ;;
  esac
done
case "$0" in
  *mull-runner*) touch "$dir/$name.sqlite" || exit 1 ;;
  *) printf '{"files": {}}' >"$dir/$name.json" || exit 1 ;;
esac
"""
)

CMAKES = (
    RECORD
    + """
while [ "$#" -gt 0 ]; do
  case "$1" in
    -B) build=$2; shift 2 ;;
    *) shift ;;
  esac
done
if [ -n "${build:-}" ]; then
  mkdir -p "$build/tests"
  printf '#!/bin/bash\\nexit 0\\n' >"$build/tests/test_foo"
  chmod +x "$build/tests/test_foo"
fi
"""
)

CTEST = """#!/bin/bash
echo 'Test project /tmp/build'
echo '  Test   #1: test_foo.test_bar'
"""

# mutmut, modelled from 3.8.1: the workspace must carry r2s_gen at its top
# and a gen/tests inside mutants/; --all is a value option.
MUTMUT = (
    RECORD
    + """
cwd=$(pwd)
case "$1" in
  run)
    [ -d "$cwd/r2s_gen" ] || { echo "no r2s_gen at the workspace top: $cwd" >&2; exit 9; }
    [ -d "$cwd/mutants/gen/tests" ] || { echo "no suite in mutants/" >&2; exit 9; }
    grep -q 'source_paths = \\["r2s_gen"\\]' "$cwd/pyproject.toml" || {
      echo "the config does not name the top-level package" >&2
      exit 9
    }
    mkdir -p mutants
    printf '{"killed": 1}' >mutants/mutmut-cicd-stats.json
    ;;
  export-cicd-stats) [ -f mutants/mutmut-cicd-stats.json ] || exit 9 ;;
  results)
    [ "${2:-}" = --all ] && [ "${3:-}" = true ] || { echo "results needs --all true" >&2; exit 9; }
    ;;
esac
exit 0
"""
)

CC = """#!/bin/bash
while [ "$#" -gt 0 ]; do
  case "$1" in
    -o) out=$2; shift 2 ;;
    *) shift ;;
  esac
done
touch "${out:?}"
"""

# A minimal mutmut package for the below-floor run: the dev image carries
# no mutmut (it lives in the mutation image), so the generator step would
# fail its import before the triage gate. The stub reports no mutants,
# which the gate reads as no data and never fails on.
MUTMUT_PKG = {
    'mutmut/__init__.py': '',
    'mutmut/stats.py': 'status_by_exit_code = {}\n',
    'mutmut/mutation/__init__.py': '',
    'mutmut/mutation/data.py': (
        'class SourceFileMutationData:\n'
        '    def __init__(self, path=None):\n'
        '        self.exit_code_by_key = {}\n'
        '\n'
        '    def load(self):\n'
        '        pass\n'
    ),
    'mutmut/mutation/diff_apply.py': 'get_diff_for_mutant = None\n',
    'mutmut/utils/__init__.py': '',
    'mutmut/utils/file_utils.py': 'def walk_mutatable_files():\n    return []\n',
}


def write_mutmut_pkg(root):
    for name, body in MUTMUT_PKG.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(body)


# The core reporter variant for the below-floor run: one surviving mutant
# scores 0% against the core floor, while the bridge report stays empty.
BELOW_FLOOR_MULL = (
    RECORD
    + """
dir=.
name=
while [ "$#" -gt 0 ]; do
  case "$1" in
    --report-dir) dir=$2; shift 2 ;;
    --report-name) name=$2; shift 2 ;;
    *) shift ;;
  esac
done
if [ "$name" = mull ]; then
  printf '%s%s%s' '{"files": {"core/src/crc.c": {"mutants": [' \
    '{"status": "Survived", ' \
    '"location": {"start": {"line": 42}}, "mutatorName": "cxx_add_to_sub"}]}}}' \
    >"$dir/$name.json" || exit 1
else
  printf '{"files": {}}' >"$dir/$name.json" || exit 1
fi
"""
)


def write_stubs(bindir):
    stubs = {
        'mull-runner': MULL,
        'mull-reporter': MULL,
        'cmake': CMAKES,
        'ctest': CTEST,
        'cc': CC,
        'mutmut': MUTMUT,
        'ninja': '#!/bin/bash\nexit 0\n',
    }
    for name, body in stubs.items():
        (bindir / name).write_text(body)
        (bindir / name).chmod(0o755)


def run_runner(bindir, report_dir, calls_file, extra_env=None):
    env = {
        **os.environ,
        'PATH': f'{bindir}:{os.environ["PATH"]}',
        'R2S_MUTATION_OUT': str(report_dir),
        'STUB_CALLS': str(calls_file),
    }
    if extra_env:
        env.update(extra_env)
    return subprocess.run(
        ['bash', str(RUNNER)],
        capture_output=True,
        text=True,
        cwd=ROOT,
        timeout=600,
        env=env,
    )


def report_dirs(calls_file):
    """Every Mull call's report directory and bare report name."""
    lines = [
        line
        for line in calls_file.read_text().splitlines()
        if line.startswith(('mull-runner', 'mull-reporter'))
    ]
    assert lines, calls_file.read_text()
    dirs = []
    for line in lines:
        fields = line.split()
        assert '--report-dir' in fields, line
        dirs.append(fields[fields.index('--report-dir') + 1])
        name = fields[fields.index('--report-name') + 1]
        assert '/' not in name, line
    return dirs


def test_every_report_lands_in_the_report_directory(tmp_path):
    """Mull's composed path is the runner's report directory, never the cwd."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls)
    assert 'report directory is not usable' not in result.stderr, result.stderr
    dirs = report_dirs(calls)
    assert set(dirs) == {str(report_dir)}, dirs
    # The bridge loop once left its database beside its own mull.yml, outside
    # the directory the job uploads; the run must not recreate it.
    stray = ROOT / 'mutation' / 'bridge' / 'mull-bridge.sqlite'
    existed = stray.exists()
    landed = sorted(path.name for path in report_dir.glob('*.sqlite')) + sorted(
        path.name for path in report_dir.glob('mull*.json')
    )
    assert 'mull.sqlite' in landed, landed
    assert 'mull-bridge.sqlite' in landed, landed
    assert 'mull.json' in landed, landed
    assert 'mull-bridge.json' in landed, landed
    assert stray.exists() == existed, f'the run wrote {stray}'


def test_the_cpp_report_lands_in_the_report_directory(tmp_path):
    """The C++ layer loop normalizes into cpp.json beside the other rows."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    assert result.returncode == 0, result.stderr + result.stdout
    landed = sorted(path.name for path in report_dir.glob('mull-cpp*')) + sorted(
        path.name for path in report_dir.glob('cpp.json')
    )
    assert 'mull-cpp.sqlite' in landed, landed
    assert 'mull-cpp.json' in landed, landed
    assert 'cpp.json' in landed, landed


def test_the_generator_stage_reaches_its_end(tmp_path):
    """Every mutmut call the runner makes must succeed in the staged workspace.

    The stub fails on the layout or the flag the runner gets wrong, so a
    regression here names the step instead of the nightly.
    """
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls)
    mutmut_calls = [line for line in calls.read_text().splitlines() if line.startswith('mutmut ')]
    assert any(line.startswith('mutmut run') for line in mutmut_calls), mutmut_calls
    assert any('export-cicd-stats' in line for line in mutmut_calls), mutmut_calls
    assert any('results --all true' in line for line in mutmut_calls), mutmut_calls
    assert 'no r2s_gen' not in result.stderr, result.stderr
    assert 'no suite in mutants/' not in result.stderr, result.stderr
    assert 'results needs' not in result.stderr, result.stderr
    assert (report_dir / 'mutmut-cicd-stats.json').is_file()


def test_a_below_floor_score_fails_the_run_after_printing_the_report(tmp_path):
    """The triage gate status is the run's status.

    The report path print was once the run's last command, so a
    below-floor score still exited 0 and the nightly stayed green while
    core and bridge scored under their floors. The run now exits with
    the gate's status after printing the report path.
    """
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    (bindir / 'mull-reporter').write_text(BELOW_FLOOR_MULL)
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    assert result.returncode != 0, result.stdout
    assert f'report: {report_dir}/report.md' in result.stdout, result.stdout


# A ctest listing with a script test beside the binaries: the core build
# registers params_const_rejected with no executable behind it, while every
# binary group the cmake stub builds keeps its test_foo stand-in. Every
# enumerated tree (core, bridge, cpp) lists the extra entry, so the run
# proves the shared script-test list filters it in all three loops.
SCRIPT_CTEST = """#!/bin/bash
echo 'Test project /tmp/build'
echo '  Test   #1: test_foo.test_bar'
echo '  Test   #2: __EXTRA__'
"""


def write_ctest_with_extra(bindir, extra):
    (bindir / 'ctest').write_text(SCRIPT_CTEST.replace('__EXTRA__', extra))
    (bindir / 'ctest').chmod(0o755)


def test_the_mutation_run_accepts_a_script_test_without_a_binary(tmp_path):
    """params_const_rejected is a script test with no built binary on
    purpose: every enumeration must skip it instead of failing the
    nightly on `binary not built`."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    write_ctest_with_extra(bindir, 'params_const_rejected')
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    assert result.returncode == 0, result.stderr + result.stdout
    assert 'binary not built' not in result.stderr


def test_the_mutation_run_accepts_the_max_frame_script_test(tmp_path):
    """max_frame_warning is a script test like params_const_rejected: the
    core enumeration must skip it instead of failing the nightly."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    write_ctest_with_extra(bindir, 'max_frame_warning')
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    assert result.returncode == 0, result.stderr + result.stdout


def test_the_mutation_run_skips_a_missing_binary_and_names_it(tmp_path):
    """A test with no built binary is skipped with its name instead of
    failing the nightly: one new script test cannot turn the run red
    again, and the name in the log says which entry was skipped."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    write_ctest_with_extra(bindir, 'test_ghost.test_probe')
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    assert result.returncode == 0, result.stderr + result.stdout
    assert 'test_ghost' in result.stderr, result.stderr
    assert 'skipping' in result.stderr, result.stderr
    # The stub lists the ghost in the core, bridge and cpp trees: each loop
    # names and skips it, and each still completes its report.
    skips = [line for line in result.stderr.splitlines() if 'binary not built: test_ghost' in line]
    assert len(skips) == 3, result.stderr
    assert 'test_ghost' not in calls.read_text()
    assert (report_dir / 'mull-bridge.sqlite').is_file()
    assert (report_dir / 'mull-cpp.sqlite').is_file()


def test_the_bridge_mutation_runs_name_an_explicit_timeout(tmp_path):
    """Mull times out a run past 3 s by default, and a warmup or baseline
    timeout is fatal: the runner exits before any mutant runs. The bridge
    test_session binary holds hundreds of gtest cases and needs longer
    even unmutated, so every bridge mull-runner call names a timeout with
    room for a loaded runner."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    assert result.returncode == 0, result.stderr + result.stdout
    bridge_calls = []
    for line in calls.read_text().splitlines():
        if not line.startswith('mull-runner'):
            continue
        fields = line.split()
        name = fields[fields.index('--report-name') + 1]
        if name == 'mull-bridge':
            bridge_calls.append(fields)
    assert bridge_calls, calls.read_text()
    for fields in bridge_calls:
        assert '--timeout' in fields, ' '.join(fields)
        timeout_ms = int(fields[fields.index('--timeout') + 1])
        assert timeout_ms >= 30000, ' '.join(fields)


def test_the_mutation_run_refuses_a_report_dir_that_is_a_file(tmp_path):
    """A path that cannot hold the reports fails before any tool is called.

    811 mutants ran before the old run noticed, so the directory check has
    to come first and name the path it refused.
    """
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    blocker = tmp_path / 'not-a-directory'
    blocker.write_text('')
    calls = tmp_path / 'calls'
    result = run_runner(bindir, blocker, calls)
    assert result.returncode != 0, result.stdout
    assert str(blocker) in result.stderr, result.stderr
    assert 'report directory' in result.stderr, result.stderr
    assert not calls.exists(), calls.read_text() if calls.exists() else ''


def suite_calls(calls_file, prefix):
    """Every stub call for one mutation stage, split into fields."""
    return [
        line.split() for line in calls_file.read_text().splitlines() if line.startswith(prefix)
    ]


def test_a_single_suite_runs_only_that_stage(tmp_path):
    """The nightly matrix measures one suite per leg (#1125): a leg runs
    its own stage and normalizes its own report, and leaves the other
    three stages and the triage gate to the merge job."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'R2S_MUTATION_SUITE': 'core'})
    assert result.returncode == 0, result.stderr + result.stdout
    assert suite_calls(calls, 'mull-runner'), calls.read_text()
    text = calls.read_text()
    assert 'mull-bridge' not in text, text
    assert 'mull-cpp' not in text, text
    assert not suite_calls(calls, 'mutmut '), text
    assert (report_dir / 'mull.json').is_file()
    assert not (report_dir / 'report.md').exists()


def test_a_single_suite_records_its_wall_time(tmp_path):
    """Each leg leaves its suite's wall time behind, so the merged report
    shows the margin each suite keeps inside its timeout."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'R2S_MUTATION_SUITE': 'bridge'})
    assert result.returncode == 0, result.stderr + result.stdout
    timings = json.loads((report_dir / 'timings.json').read_text())
    assert set(timings) == {'bridge'}, timings
    assert isinstance(timings['bridge'], int) and timings['bridge'] >= 0


def test_the_full_run_records_every_suite_time_and_gates(tmp_path):
    """The default run still measures all four suites, records each wall
    time, and gates on the triage report once it is written."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    (bindir / 'mull-reporter').write_text(BELOW_FLOOR_MULL)
    pkg = tmp_path / 'pypkg'
    pkg.mkdir()
    write_mutmut_pkg(pkg)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'PYTHONPATH': pythonpath})
    timings = json.loads((report_dir / 'timings.json').read_text())
    assert set(timings) == {'core', 'bridge', 'cpp', 'gen'}, timings
    assert result.returncode != 0, result.stdout
    assert f'report: {report_dir}/report.md' in result.stdout, result.stdout


def test_an_unknown_suite_fails_before_any_tool_runs(tmp_path):
    """A misspelled suite must fail with the valid suites, not silently run
    nothing or everything."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(bindir, report_dir, calls, extra_env={'R2S_MUTATION_SUITE': 'bogus'})
    assert result.returncode != 0, result.stdout
    assert 'bogus' in result.stderr, result.stderr
    assert 'core' in result.stderr and 'gen' in result.stderr, result.stderr
    assert not calls.exists(), calls.read_text() if calls.exists() else ''


# A mutmut package that holds one function with twelve mutants, the first of
# them surviving, and answers for its diff in the calling process.
GEN_MUTANTS_PKG = {
    'mutmut/__init__.py': '',
    'mutmut/stats.py': "status_by_exit_code = {0: 'survived', 1: 'killed', None: 'not checked'}\n",
    'mutmut/mutation/__init__.py': '',
    'mutmut/mutation/data.py': (
        'class SourceFileMutationData:\n'
        '    def __init__(self, path=None):\n'
        '        self.exit_code_by_key = {\n'
        "            f'r2s_gen.wire.x_width__mutmut_{n}': int(n != 1) for n in range(1, 13)\n"
        '        }\n'
        '\n'
        '    def load(self):\n'
        '        pass\n'
    ),
    'mutmut/mutation/diff_apply.py': (
        'def get_diff_for_mutant(name, source=None, path=None):\n'
        "    return '--- a\\n+++ b\\n@@ -7,2 +7,2 @@\\n-x\\n+y'\n"
    ),
    'mutmut/utils/__init__.py': '',
    'mutmut/utils/file_utils.py': (
        "def walk_mutatable_files():\n    return ['r2s_gen/wire.py']\n"
    ),
}


def run_gen_suite(tmp_path, suite):
    """One generator leg over the stub package: its result, calls and report."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    pkg = tmp_path / 'pypkg'
    for name, body in GEN_MUTANTS_PKG.items():
        path = pkg / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(body)
    pythonpath = str(pkg) + os.pathsep + os.environ.get('PYTHONPATH', '')
    report_dir = tmp_path / 'report'
    calls = tmp_path / 'calls'
    result = run_runner(
        bindir,
        report_dir,
        calls,
        extra_env={'PYTHONPATH': pythonpath, 'R2S_MUTATION_SUITE': suite},
    )
    assert result.returncode == 0, result.stderr + result.stdout
    return suite_calls(calls, 'mutmut '), report_dir


GEN_LEGS = ('gen-1', 'gen-2', 'gen-3')


def test_the_generator_legs_cover_every_mutant_exactly_once(tmp_path):
    """mutmut numbers the mutants of a function from 1 and takes fnmatch
    patterns: whatever the function, one leg and no other runs each."""
    patterns = {}
    for suite in GEN_LEGS:
        (tmp_path / suite).mkdir()
        calls, _ = run_gen_suite(tmp_path / suite, suite)
        (run,) = [fields for fields in calls if fields[1] == 'run']
        patterns[suite] = run[2:]
        assert patterns[suite], f'{suite} names no mutants, so it runs them all'
    for number in range(1, 1200):
        for function in ('r2s_gen.wire.x_width', 'r2s_gen.typehash.x_sha256'):
            key = f'{function}__mutmut_{number}'
            owners = [
                suite
                for suite in GEN_LEGS
                if any(fnmatch.fnmatch(key, pattern) for pattern in patterns[suite])
            ]
            assert len(owners) == 1, f'{key} runs in {owners}'


def test_a_generator_leg_names_its_part(tmp_path):
    """The merge needs the part to tell a whole score from a partial one,
    and the seconds of the leg stay beside the leg's own ceiling."""
    _, report_dir = run_gen_suite(tmp_path, 'gen-2')
    result = json.loads((report_dir / 'mutmut.json').read_text())
    assert (result['component'], result['part'], result['parts']) == ('gen', 2, 3)
    assert set(json.loads((report_dir / 'timings.json').read_text())) == {'gen-2'}


def test_the_whole_generator_suite_names_no_part(tmp_path):
    calls, report_dir = run_gen_suite(tmp_path, 'gen')
    assert ['mutmut', 'run'] in calls, calls
    result = json.loads((report_dir / 'mutmut.json').read_text())
    assert 'part' not in result and 'parts' not in result
    assert set(json.loads((report_dir / 'timings.json').read_text())) == {'gen'}


def test_the_generator_locates_survivors_without_a_process_each(tmp_path):
    """A `mutmut show` process per survivor took minutes of the leg: the
    line comes from the same diff, read in the reporting process."""
    calls, report_dir = run_gen_suite(tmp_path, 'gen')
    assert not [fields for fields in calls if fields[1] == 'show'], calls
    mutants = json.loads((report_dir / 'mutmut.json').read_text())['mutants']
    assert len(mutants) == 12
    (survivor,) = [mutant for mutant in mutants if mutant['outcome'] == 'survived']
    assert survivor['id'] == 'gen:gen/r2s_gen/wire.py:7:r2s_gen.wire.x_width__mutmut_1'


@pytest.mark.skipif(os.geteuid() == 0, reason='root ignores directory write permissions')
def test_the_mutation_run_refuses_an_unwritable_report_dir(tmp_path):
    """A directory the run cannot write fails before any tool is called."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    write_stubs(bindir)
    locked = tmp_path / 'locked'
    locked.mkdir()
    locked.chmod(0o555)
    calls = tmp_path / 'calls'
    try:
        result = run_runner(bindir, locked, calls)
    finally:
        locked.chmod(0o755)
    assert result.returncode != 0, result.stdout
    assert str(locked) in result.stderr, result.stderr
    assert 'report directory' in result.stderr, result.stderr
    assert not calls.exists(), calls.read_text() if calls.exists() else ''
