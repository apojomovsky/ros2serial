# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The e2e runners honor R2S_E2E_SKIP, and the isolation pairs skip scenario 8.

run.sh and run-avr.sh skip the test files named in R2S_E2E_SKIP, so the
concurrent pairs can drop load-sensitive scenario 8 while the standalone
legs keep judging it under R2S_SYNC_BOUND_NS. run-avr.sh also asks the
R2S_E2E_AVR_SHARD filter before each item, so the e2e-avr matrix legs
split its files. These tests run the runners' own skip lines and the shard
helper with stubbed launch commands, never a suite.
"""

import re
import shlex
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent.parent
RUN_SH = ROOT / 'tests' / 'e2e' / 'run.sh'
RUN_AVR_SH = ROOT / 'tests' / 'e2e' / 'run-avr.sh'
ISOLATION = ROOT / 'tests' / 'e2e' / 'test_isolation.py'

ANCHOR = 'case " ${R2S_E2E_SKIP:-} " in'


def skip_block(path):
    """The R2S_E2E_SKIP case block exactly as the runner carries it."""
    lines = path.read_text().splitlines()
    start = next(i for i, line in enumerate(lines) if ANCHOR in line)
    end = next(i for i in range(start, len(lines)) if lines[i].strip() == 'esac')
    return '\n'.join(lines[start : end + 1])


def decide(path, assignments):
    """The runner's decision for the given shell variables: skip or run."""
    prelude = (
        'r2s_rerun_scenario() { echo "RUN $*"; }\n'
        'timeout() { echo "RUN $*"; }\nlaunch_test() { echo "LAUNCH $*"; }\n'
    )
    setup = ''.join(f'{name}={shlex.quote(value)}\n' for name, value in assignments.items())
    proc = subprocess.run(
        ['bash', '-c', prelude + setup + skip_block(path)], capture_output=True, text=True
    )
    assert proc.returncode == 0, proc.stderr
    return proc.stdout


@pytest.mark.parametrize(
    ('runner', 'variables', 'skipped'),
    [
        (
            RUN_SH,
            {'test_file': 'test_scenario_8_posix', 'R2S_E2E_SKIP': 'test_scenario_8_posix'},
            True,
        ),
        (
            RUN_SH,
            {'test_file': 'test_scenario_8_posix', 'R2S_E2E_SKIP': 'test_scenario_9_posix'},
            False,
        ),
        (RUN_SH, {'test_file': 'test_scenario_8_posix'}, False),
        (
            RUN_SH,
            {
                'test_file': 'test_scenario_8_posix',
                'R2S_E2E_SKIP': 'test_scenario_1_posix test_scenario_8_posix',
            },
            True,
        ),
        (
            RUN_SH,
            {'test_file': 'test_scenario_8_posix', 'R2S_E2E_SKIP': 'test_scenario_8_posix_extra'},
            False,
        ),
        (RUN_AVR_SH, {'scenario': '8', 'R2S_E2E_SKIP': 'test_scenario_8_avr'}, True),
        (RUN_AVR_SH, {'scenario': '3', 'R2S_E2E_SKIP': 'test_scenario_8_avr'}, False),
        (RUN_AVR_SH, {'scenario': '3'}, False),
    ],
)
def test_skip_switch_decides_per_file(runner, variables, skipped):
    out = decide(runner, variables)
    if skipped:
        assert 'RUN ' not in out, 'listed file still runs:\n' + out
    else:
        assert 'RUN ' in out, 'unlisted file skipped:\n' + out


def test_standalone_loop_keeps_scenario_8():
    """The pairs skip scenario 8; deleting it from the list would dodge it everywhere."""
    items = [
        line
        for line in (ROOT / 'tests' / 'e2e' / 'scenarios.list').read_text().splitlines()
        if line and not line.startswith('#')
    ]
    seven = items.index('test_scenario_7_posix')
    assert items[seven : seven + 3] == [
        'test_scenario_7_posix',
        'test_scenario_8_posix',
        'test_scenario_9_posix',
    ]


def test_pairs_skip_scenario_8():
    """run_pair tells both runners to sit scenario 8 out."""
    assert "R2S_E2E_SKIP='test_scenario_8_posix'" in ISOLATION.read_text()


# The avr shard filter: R2S_E2E_AVR_SHARD=i/n runs one CI leg's share of the
# avr items, so the e2e-avr matrix splits the suite without dropping a file.
AVR_SHARD_SH = ROOT / 'tests' / 'e2e' / 'avr-shard.sh'
CI_YML = ROOT / '.github' / 'workflows' / 'ci.yml'


def avr_shard(script, shard=None):
    """Run a snippet after sourcing the shard helper, with the shard set or unset."""
    setup = '' if shard is None else f'R2S_E2E_AVR_SHARD={shlex.quote(shard)}\n'
    return subprocess.run(
        ['bash', '-c', f'{setup}source {shlex.quote(str(AVR_SHARD_SH))}\n{script}'],
        capture_output=True,
        text=True,
    )


def avr_items():
    """The item list the helper shards, in its own order."""
    proc = avr_shard('printf "%s\\n" $r2s_avr_items')
    assert proc.returncode == 0, proc.stderr
    return proc.stdout.split()


def avr_selected(shard):
    """The items one shard runs."""
    proc = avr_shard(
        'r2s_avr_shard_check || exit 9\n'
        'for item in $r2s_avr_items; do r2s_avr_in_shard "$item" && echo "$item"; done\ntrue',
        shard,
    )
    assert proc.returncode == 0, proc.stderr
    return proc.stdout.split()


def test_avr_shard_unset_runs_every_item():
    assert avr_selected(None) == avr_items()
    assert avr_selected('') == avr_items()


@pytest.mark.parametrize('count', [1, 2, 3])
def test_avr_shards_cover_every_item_exactly_once(count):
    seen = []
    for index in range(count):
        picked = avr_selected(f'{index}/{count}')
        assert picked, f'shard {index}/{count} runs nothing'
        seen.extend(picked)
    assert sorted(seen) == sorted(avr_items())


@pytest.mark.parametrize('spec', ['2/2', '0/0', '1', 'a/2', '-1/2', '0/2/3', '01/2', ' 0/2'])
def test_avr_shard_check_refuses_a_malformed_spec(spec):
    proc = avr_shard('r2s_avr_shard_check', spec)
    assert proc.returncode != 0, f'{spec!r} was accepted'
    assert 'R2S_E2E_AVR_SHARD' in proc.stderr


def test_avr_shard_runs_an_unknown_item_everywhere():
    """A name missing from the list never drops out of every shard."""
    for index in range(2):
        proc = avr_shard('r2s_avr_in_shard test_scenario_99_avr', f'{index}/2')
        assert proc.returncode == 0, proc.stderr


def test_avr_shard_list_names_exactly_what_the_runner_runs():
    text = RUN_AVR_SH.read_text(encoding='utf-8')
    runs = set()
    for loop in re.findall(r'for scenario in ([0-9 ]+);', text):
        runs |= {f'test_scenario_{number}_avr' for number in loop.split()}
    runs |= set(re.findall(r'"(test_(?:baud_matrix|hardware_check)_avr)', text))
    assert len(re.findall(r'for scenario in ([0-9 ]+);', text)) == 2
    assert runs == set(avr_items())
    assert len(avr_items()) == len(set(avr_items()))


def test_every_avr_skip_block_sits_behind_the_shard_filter():
    """Each runnable item in run-avr.sh asks the shard filter before it runs."""
    lines = RUN_AVR_SH.read_text(encoding='utf-8').splitlines()
    anchors = [i for i, line in enumerate(lines) if ANCHOR in line]
    assert len(anchors) == 4
    for at in anchors:
        window = '\n'.join(lines[max(0, at - 3) : at])
        assert 'r2s_avr_in_shard' in window, f'run-avr.sh line {at + 1} runs unsharded'
    source = next(i for i, line in enumerate(lines) if 'avr-shard.sh' in line)
    check = next(i for i, line in enumerate(lines) if 'r2s_avr_shard_check' in line)
    first_build = next(i for i, line in enumerate(lines) if 'arduino-cli compile' in line)
    assert source < check < first_build, 'a bad shard spec must fail before the builds'


def test_the_e2e_avr_matrix_names_every_shard_once():
    job = yaml.safe_load(CI_YML.read_text(encoding='utf-8'))['jobs']['e2e-avr']
    shards = job['strategy']['matrix']['shard']
    runs = [step for step in job['steps'] if 'make test E2E=avr' in str(step.get('run', ''))]
    assert len(runs) == 1
    spec = str(runs[0]['env']['R2S_E2E_AVR_SHARD'])
    match = re.fullmatch(r'\$\{\{ matrix\.shard \}\}/([0-9]+)', spec)
    assert match, spec
    assert shards == list(range(int(match.group(1))))
    uploads = [step for step in job['steps'] if 'upload-artifact' in str(step.get('uses', ''))]
    assert len(uploads) == 2
    for step in uploads:
        assert 'matrix.shard' in str(step['with']['name']), 'two legs would upload one name'
        assert 'R2S_SELECTED' in str(step['if']), 'an unselected leg uploads'


def test_the_avr_shard_reaches_the_dev_image():
    names = (ROOT / 'scripts' / 'pass-vars.list').read_text(encoding='utf-8').split()
    assert 'R2S_E2E_AVR_SHARD' in names
