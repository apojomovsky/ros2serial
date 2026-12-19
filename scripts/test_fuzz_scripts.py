# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The fuzz scripts keep crashers and replay from a printed seed.

scripts/fuzz.sh and scripts/fuzz-bridge.sh build libFuzzer targets with the
real toolchain, so these tests stub the toolchain instead: a fake clang (and,
for the bridge script, a fake cmake) emits stub fuzzer binaries that record
their argv and drop a crash file, the way libFuzzer drops crash-*, timeout-*
and oom-* inputs next to the corpus copy. The tests then check the contract
the CI relies on: every run prints its seed, R2S_FUZZ_SEED replays it, and
the crashers survive under the artifacts directory after a red run.
"""

import os
import re
import stat
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

FAKE_CLANG = """\
#!/bin/sh
# A stub compiler: writes a stub program to the -o output instead of
# compiling. The seed probe exits 0; a fuzzer binary records its argv,
# drops one crash file under -artifact_prefix and exits 1, like libFuzzer
# on a crasher.
out=""
prev=""
for arg in "$@"; do
    if [ "$prev" = "-o" ]; then out="$arg"; fi
    prev="$arg"
done
name=$(basename "$out")
if [ "$name" = "seed_probe" ] || [ "$name" = "bridge_seed_probe" ]; then
    printf '#!/bin/sh\\nexit 0\\n' >"$out"
else
    cat >"$out" <<'STUB'
#!/bin/sh
# A stub libFuzzer target: records argv, drops a crasher, fails.
echo "$@" >>"$R2S_STUB_ARGV_LOG"
prefix=""
seed=""
for arg in "$@"; do
    case "$arg" in
        -artifact_prefix=*) prefix="${arg#-artifact_prefix=}" ;;
        -seed=*) seed="${arg#-seed=}" ;;
    esac
done
n=0
for entry in "$prefix"* "$prefix".*; do
    [ -e "$entry" ] || continue
    n=$((n + 1))
done
echo "crash-$seed-$n" >"$prefix/crash-$seed-$n"
exit 1
STUB
fi
chmod +x "$out"
"""

FAKE_CMAKE = """\
#!/bin/sh
# A stub configure and build: plants stub fuzzer binaries and a passing
# seed probe in the -B directory, whatever the cmake mode.
build=""
prev=""
for arg in "$@"; do
    if [ "$prev" = "-B" ]; then build="$arg"; fi
    prev="$arg"
done
if [ -n "$build" ]; then
    mkdir -p "$build"
    printf '#!/bin/sh\\nexit 0\\n' >"$build/bridge_seed_probe"
    chmod +x "$build/bridge_seed_probe"
    for target in fuzz_bridge_session fuzz_bridge_converter fuzz_bridge_router; do
        cat >"$build/$target" <<'STUB'
#!/bin/sh
# A stub libFuzzer target: records argv, drops a crasher, fails.
echo "$@" >>"$R2S_STUB_ARGV_LOG"
prefix=""
seed=""
for arg in "$@"; do
    case "$arg" in
        -artifact_prefix=*) prefix="${arg#-artifact_prefix=}" ;;
        -seed=*) seed="${arg#-seed=}" ;;
    esac
done
echo "timeout-$seed" >"$prefix/timeout-$seed"
exit 1
STUB
        chmod +x "$build/$target"
    done
fi
"""


def write_stub(path: Path, body: str) -> None:
    """Write an executable stub script."""
    path.write_text(body, encoding='utf-8')
    path.chmod(path.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)


def run_script(name: str, env: dict) -> subprocess.CompletedProcess:
    """Run a fuzz script on this tree with a stubbed toolchain."""
    run_env = {**os.environ, **env}
    # The stub directory stays ahead of the interpreter's own directory,
    # so a stubbed tool is what the script runs; the interpreter stays on
    # PATH behind it for the tools the test does not stub.
    run_env['PATH'] = os.pathsep.join([run_env.get('PATH', ''), str(Path(sys.executable).parent)])
    return subprocess.run(
        ['bash', f'scripts/{name}'],
        cwd=ROOT,
        capture_output=True,
        text=True,
        env=run_env,
    )


def stub_env(tmp_path: Path, tools: dict) -> dict:
    """A stub toolchain on PATH plus redirected build outputs."""
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    for tool, body in tools.items():
        write_stub(bindir / tool, body)
    return {
        'PATH': os.pathsep.join([str(bindir), os.environ.get('PATH', '')]),
        'R2S_BUILD_DIR': str(tmp_path / 'build'),
        'R2S_FUZZ_ARTIFACTS_DIR': str(tmp_path / 'artifacts'),
        'R2S_STUB_ARGV_LOG': str(tmp_path / 'argv.log'),
    }


def test_the_core_fuzz_run_prints_its_seed(tmp_path):
    """Every run prints the seed it fuzzed with."""
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update(
        {
            'TARGET': 'framer',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
        }
    )
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    assert re.search(r'-- fuzz: seed 1234', result.stdout), result.stdout


def test_the_core_fuzz_run_replays_the_seed_and_keeps_the_crasher(tmp_path):
    """R2S_FUZZ_SEED reaches the target as -seed, and the crash file lands
    under crashers after the red run instead of dying with the scratch."""
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update(
        {
            'TARGET': 'framer',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
        }
    )
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert '-seed=1234' in argv, argv
    crashers = list((tmp_path / 'artifacts' / 'crashers' / 'framer').glob('crash-*'))
    assert crashers, 'the crasher is gone with the scratch directory'


def test_the_core_fuzz_run_picks_a_seed_when_none_is_set(tmp_path):
    """Without R2S_FUZZ_SEED the run still prints the seed it used, and the
    printed seed is the one the target ran with, so the log replays it."""
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update({'TARGET': 'framer', 'R2S_FUZZ_SECONDS': '1'})
    env.pop('R2S_FUZZ_SEED', None)
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    match = re.search(r'-- fuzz: seed (\d+)', result.stdout)
    assert match, result.stdout
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert f'-seed={match.group(1)}' in argv, argv


def test_the_bridge_fuzz_run_prints_replays_and_keeps(tmp_path):
    """The bridge script honors the same contract: printed seed, -seed
    replay, and the timeout input kept under crashers."""
    env = stub_env(tmp_path, {'clang++': FAKE_CLANG, 'cmake': FAKE_CMAKE})
    env.update(
        {
            'TARGET': 'bridge_session',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
            'AMENT_PREFIX_PATH': str(tmp_path),
            'R2S_PYTHON_EXECUTABLE': sys.executable,
        }
    )
    result = run_script('fuzz-bridge.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    assert re.search(r'-- fuzz: seed 1234', result.stdout), result.stdout
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert '-seed=1234' in argv, argv
    timeouts = list((tmp_path / 'artifacts' / 'crashers' / 'bridge_session').glob('timeout-*'))
    assert timeouts, 'the timeout input is gone with the scratch directory'


def test_the_smoke_job_sets_an_artifacts_dir_and_uploads_crashers_on_failure():
    """The PR smoke keeps its crashers: it always sets R2S_FUZZ_ARTIFACTS_DIR
    and uploads the crashers directory when the run fails."""
    import yaml

    doc = yaml.safe_load((ROOT / '.github' / 'workflows' / 'ci.yml').read_text(encoding='utf-8'))
    steps = doc['jobs']['fuzz-smoke']['steps']
    runs = [step for step in steps if 'make test FUZZ=1' in str(step.get('run', ''))]
    assert len(runs) == 1
    assert 'R2S_FUZZ_ARTIFACTS_DIR' in (runs[0].get('env', {}) or {}), (
        'a red smoke deletes its scratch, so the crashers need a directory'
    )
    uploads = [
        step
        for step in steps
        if 'upload-artifact' in str(step.get('uses', ''))
        and 'crash' in str(step.get('with', {}).get('name', '')).lower()
    ]
    assert len(uploads) == 1, 'no crashers upload on the smoke job'
    assert uploads[0].get('if') == 'failure()', (
        'crashers upload only on a red smoke, not on every green run'
    )


def test_the_session_target_runs_with_its_dictionary(tmp_path):
    """The session target fuzzes framed records, so libFuzzer gets the
    session dictionary: the flag reaches the target as -dict."""
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update(
        {
            'TARGET': 'session',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
        }
    )
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert '-dict=' in argv and 'fuzz_session.dict' in argv, argv


def test_the_framer_target_runs_with_its_dictionary(tmp_path):
    """The framer target gets its own dictionary beside the session one."""
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update(
        {
            'TARGET': 'framer',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
        }
    )
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert '-dict=' in argv and 'fuzz_framer.dict' in argv, argv


def test_the_session_dictionary_carries_every_control_opcode():
    """The session dictionary holds all six control-channel opcodes, so
    libFuzzer mutates real words instead of rediscovering them byte by
    byte, including the HELLO and TOPIC the walk starts from."""
    text = (ROOT / 'core' / 'fuzz' / 'fuzz_session.dict').read_text(encoding='utf-8')
    for opcode in range(1, 7):
        word = f'"\\x{opcode:02x}"'
        assert word in text, f'opcode {opcode:#04x} missing from the session dictionary'


def test_the_codec_target_builds_and_runs_its_nest_4_build(tmp_path):
    """The codec target fuzzes twice: the nest-4 build compiles the same
    target past the shared define, so the deeper interpreter paths fuzz too.
    Each run logs one argv line, so removing the nest-4 block drops a line."""
    env = stub_env(tmp_path, {'clang': FAKE_PASS_TOOL})
    env.update({'TARGET': 'codec', 'R2S_FUZZ_SECONDS': '0'})
    result = run_script('fuzz.sh', env)
    assert result.returncode == 0, result.stdout + result.stderr
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8').splitlines()
    assert len(argv) == 2, argv


FAKE_PASS_TOOL = """\
#!/bin/sh
# A stub compiler or coverage tool that always passes: writes a program to
# the -o output, so the script under test reaches the step the test checks
# instead of stopping at a stubbed failure. Fuzzer binaries log their argv
# and exit 0; anything else only exits 0.
out=""
prev=""
for arg in "$@"; do
    if [ "$prev" = "-o" ]; then out="$arg"; fi
    prev="$arg"
done
if [ -z "$out" ]; then exit 0; fi
name=$(basename "$out")
if [ "$name" = "seed_probe" ] || [ "$name" = "bridge_seed_probe" ]; then
    printf '#!/bin/sh\\nexit 0\\n' >"$out"
else
    cat >"$out" <<'STUB'
#!/bin/sh
# A passing stub libFuzzer target: records argv and exits 0.
echo "$@" >>"$R2S_STUB_ARGV_LOG"
exit 0
STUB
fi
chmod +x "$out"
"""


def gcovr_stub(session, services, actions):
    """A stub gcovr writing one summary: the session files at the given
    covered counts out of 100 lines each, so the test picks whether the
    session floors pass or breach."""
    return (
        '#!/bin/sh\n'
        '# A stub gcovr: writes the summary the --output names, with the\n'
        '# session files at fixed counts, instead of measuring anything.\n'
        'out=""\n'
        'prev=""\n'
        'for arg in "$@"; do\n'
        '    if [ "$prev" = "--output" ]; then out="$arg"; fi\n'
        '    prev="$arg"\n'
        'done\n'
        'python3 - "$out" <<\'EOF\'\n'
        'import json, sys\n'
        'def cov(total, covered):\n'
        '    return [{"line_number": n, "count": 1 if n <= covered else 0}\n'
        '            for n in range(1, total + 1)]\n'
        'doc = {"gcovr/format_version": "0.9", "files": [\n'
        f'    {{"file": "core/src/session.c", "lines": cov(100, {session})}},\n'
        f'    {{"file": "core/src/services.c", "lines": cov(100, {services})}},\n'
        f'    {{"file": "core/src/actions.c", "lines": cov(100, {actions})}},\n'
        ']}\n'
        "open(sys.argv[1], 'w').write(json.dumps(doc))\n"
        'EOF\n'
    )


def test_the_session_coverage_fails_naming_the_file_below_its_floor(tmp_path):
    """The coverage step gates the session report: seeds below the floor
    fail the run naming the file, so a regression cannot drift by silent."""
    env = stub_env(
        tmp_path, {'clang': FAKE_PASS_TOOL, 'gcc': FAKE_PASS_TOOL, 'gcovr': gcovr_stub(10, 10, 10)}
    )
    env.update({'TARGET': 'session', 'R2S_FUZZ_SECONDS': '0', 'R2S_FUZZ_COVERAGE': '1'})
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    assert 'core/src/session.c' in result.stdout + result.stderr


def test_the_session_coverage_passes_at_its_floors(tmp_path):
    """Seeds exactly at the floors still pass, so the gate judges the
    breach and nothing stricter."""
    env = stub_env(
        tmp_path, {'clang': FAKE_PASS_TOOL, 'gcc': FAKE_PASS_TOOL, 'gcovr': gcovr_stub(70, 40, 60)}
    )
    env.update({'TARGET': 'session', 'R2S_FUZZ_SECONDS': '0', 'R2S_FUZZ_COVERAGE': '1'})
    result = run_script('fuzz.sh', env)
    assert result.returncode == 0, result.stdout + result.stderr


def test_a_cached_corpus_merges_before_fuzzing(tmp_path):
    """A per-target cache persists the nightly corpus: the run folds the
    cached inputs back in with -merge=1 before it starts mutating."""
    cache = tmp_path / 'cache' / 'framer'
    cache.mkdir(parents=True)
    (cache / 'nightly-abc').write_bytes(b'\x01\x02\x03')
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update(
        {
            'TARGET': 'framer',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
            'R2S_FUZZ_CORPUS_CACHE': str(tmp_path / 'cache'),
        }
    )
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert '-merge=1' in argv, argv


def test_a_failed_merge_still_keeps_the_crasher(tmp_path):
    """A cached input that crashes the new binary is the reproducer: the
    merge-fail path harvests it under crashers instead of deleting it with
    the scratch directory."""
    cache = tmp_path / 'cache' / 'framer'
    cache.mkdir(parents=True)
    (cache / 'nightly-abc').write_bytes(b'\x01\x02\x03')
    env = stub_env(tmp_path, {'clang': FAKE_CLANG})
    env.update(
        {
            'TARGET': 'framer',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
            'R2S_FUZZ_CORPUS_CACHE': str(tmp_path / 'cache'),
        }
    )
    result = run_script('fuzz.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    crashers = list((tmp_path / 'artifacts' / 'crashers' / 'framer').glob('crash-*'))
    assert crashers, 'the merge crasher is gone with the scratch directory'


def test_the_nightly_keeps_crashers_as_a_separate_artifact():
    """The long run uploads crashers apart from the new inputs, so a
    crasher is one download instead of a hunt through new coverage."""
    import yaml

    doc = yaml.safe_load(
        (ROOT / '.github' / 'workflows' / 'nightly-jobs.yml').read_text(encoding='utf-8')
    )
    names = [
        str(step.get('with', {}).get('name', ''))
        for step in doc['jobs']['fuzz-long']['steps']
        if 'upload-artifact' in str(step.get('uses', ''))
    ]
    assert any('crash' in name for name in names), names
    assert any('coverage' in name for name in names), names


def test_a_cached_bridge_corpus_merges_before_fuzzing(tmp_path):
    """The bridge script folds the nightly cache back in too: the merge
    flag reaches the bridge target when the cache holds inputs."""
    cache = tmp_path / 'cache' / 'bridge_session'
    cache.mkdir(parents=True)
    (cache / 'nightly-abc').write_bytes(b'\x01\x02\x03')
    env = stub_env(tmp_path, {'clang++': FAKE_CLANG, 'cmake': FAKE_CMAKE})
    env.update(
        {
            'TARGET': 'bridge_session',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
            'AMENT_PREFIX_PATH': str(tmp_path),
            'R2S_PYTHON_EXECUTABLE': sys.executable,
            'R2S_FUZZ_CORPUS_CACHE': str(tmp_path / 'cache'),
        }
    )
    result = run_script('fuzz-bridge.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    argv = (tmp_path / 'argv.log').read_text(encoding='utf-8')
    assert '-merge=1' in argv, argv


def test_a_failed_bridge_merge_still_keeps_the_crasher(tmp_path):
    """The bridge script harvests on the merge-fail path too: the cached
    input that crashes the new binary lands under crashers instead of
    dying with the scratch directory."""
    cache = tmp_path / 'cache' / 'bridge_session'
    cache.mkdir(parents=True)
    (cache / 'nightly-abc').write_bytes(b'\x01\x02\x03')
    env = stub_env(tmp_path, {'clang++': FAKE_CLANG, 'cmake': FAKE_CMAKE})
    env.update(
        {
            'TARGET': 'bridge_session',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
            'AMENT_PREFIX_PATH': str(tmp_path),
            'R2S_PYTHON_EXECUTABLE': sys.executable,
            'R2S_FUZZ_CORPUS_CACHE': str(tmp_path / 'cache'),
        }
    )
    result = run_script('fuzz-bridge.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    timeouts = list((tmp_path / 'artifacts' / 'crashers' / 'bridge_session').glob('timeout-*'))
    assert timeouts, 'the merge timeout input is gone with the scratch directory'


def test_the_nightly_persists_its_corpus_through_a_per_target_cache():
    """The long run starts from more than the committed seeds: it restores
    a per-target corpus cache and hands it to the fuzz script, so each
    night keeps what the last one discovered."""
    import yaml

    doc = yaml.safe_load(
        (ROOT / '.github' / 'workflows' / 'nightly-jobs.yml').read_text(encoding='utf-8')
    )
    steps = doc['jobs']['fuzz-long']['steps']
    caches = [
        step
        for step in steps
        if 'actions/cache' in str(step.get('uses', ''))
        and 'corpus' in str((step.get('with', {}) or {}).get('path', ''))
    ]
    assert caches, 'no corpus cache step on the long fuzzing job'
    fuzz_runs = [
        step
        for step in steps
        if 'make test FUZZ=1' in str(step.get('run', ''))
        and 'R2S_FUZZ_SECONDS' in str(step.get('env', {}) or {})
    ]
    assert fuzz_runs, 'no long fuzzing run on the fuzz-long job'
    assert any('R2S_FUZZ_CORPUS_CACHE' in (step.get('env', {}) or {}) for step in fuzz_runs), (
        'the long run throws its discoveries away every night'
    )


def test_the_nightly_prune_skips_an_unmatched_glob():
    """The cache prune loops over new-inputs without nullglob, so on a run
    with no new inputs the literal pattern must not become a cache entry."""
    import yaml

    doc = yaml.safe_load(
        (ROOT / '.github' / 'workflows' / 'nightly-jobs.yml').read_text(encoding='utf-8')
    )
    runs = [
        str(step.get('run', ''))
        for step in doc['jobs']['fuzz-long']['steps']
        if 'new-inputs/*/' in str(step.get('run', ''))
    ]
    assert runs, 'no cache prune loop on the long fuzzing job'
    assert all('[ -d ' in run for run in runs), 'the prune loop keeps a literal glob'


def test_the_core_fuzz_run_records_per_target_timings(tmp_path):
    """Every finished target leaves a timings row: the codec run records
    its nest-4 rerun too, so the report counts the same windows the
    timeout budget pays for."""
    env = stub_env(
        tmp_path, {'clang': FAKE_PASS_TOOL, 'gcc': FAKE_PASS_TOOL, 'gcovr': gcovr_stub(70, 40, 60)}
    )
    env.update({'TARGET': 'codec', 'R2S_FUZZ_SECONDS': '0', 'R2S_FUZZ_SEED': '1234'})
    result = run_script('fuzz.sh', env)
    assert result.returncode == 0, result.stdout + result.stderr
    report = (tmp_path / 'artifacts' / 'fuzz-timings.md').read_text(encoding='utf-8')
    assert '| codec ' in report, report
    assert '| codec_nest4 ' in report, report


def test_the_bridge_fuzz_run_records_per_target_timings(tmp_path):
    """The bridge script appends to the same report: the shared file holds
    the bridge build row and one row per finished bridge target."""
    env = stub_env(tmp_path, {'clang++': FAKE_CLANG, 'cmake': FAKE_CMAKE})
    env.update(
        {
            'TARGET': 'bridge_session',
            'R2S_FUZZ_SECONDS': '1',
            'R2S_FUZZ_SEED': '1234',
            'AMENT_PREFIX_PATH': str(tmp_path),
            'R2S_PYTHON_EXECUTABLE': sys.executable,
        }
    )
    result = run_script('fuzz-bridge.sh', env)
    assert result.returncode == 1, result.stdout + result.stderr
    report = (tmp_path / 'artifacts' / 'fuzz-timings.md').read_text(encoding='utf-8')
    assert '| bridge_build ' in report, report
    assert '| bridge_session ' in report, report
