# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The nightly mutation triage report gates the nightly, but it must not lie.

scripts/mutation_triage.py merges the normalized Mull and mutmut results
into one markdown report: a score per component against the section 6
floors, the surviving mutants that need a test, and the acknowledged
equivalents with their one-line reasons. With --gate a measured score
below its floor fails the nightly run. These tests pin that contract
from synthetic results, including the acceptance case: a deliberately
weakened check that survives must show up in the report.
"""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TRIAGE = ROOT / 'scripts' / 'mutation_triage.py'


def run_triage(
    directory, mull, mutmut, equivalent=(), extra=(), bridge=None, cpp=None, timings=None
):
    (directory / 'mull.json').write_text(json.dumps(mull), encoding='utf-8')
    (directory / 'mutmut.json').write_text(json.dumps(mutmut), encoding='utf-8')
    body = ''.join(f'- mutant: {mutant!r}\n  reason: {reason}\n' for mutant, reason in equivalent)
    (directory / 'equivalent.yaml').write_text(body, encoding='utf-8')
    out = directory / 'report.md'
    args = [
        sys.executable,
        str(TRIAGE),
        '--mull',
        str(directory / 'mull.json'),
        '--mutmut',
        str(directory / 'mutmut.json'),
        '--equivalent',
        str(directory / 'equivalent.yaml'),
        '--out',
        str(out),
        *extra,
    ]
    if timings is not None:
        (directory / 'timings.json').write_text(json.dumps(timings), encoding='utf-8')
        args += ['--timings', str(directory / 'timings.json')]
    if bridge is not None:
        (directory / 'bridge.json').write_text(json.dumps(bridge), encoding='utf-8')
        args += ['--bridge', str(directory / 'bridge.json')]
    if cpp is not None:
        (directory / 'cpp.json').write_text(json.dumps(cpp), encoding='utf-8')
        args += ['--cpp', str(directory / 'cpp.json')]
    result = subprocess.run(
        args,
        capture_output=True,
        text=True,
        check=False,
    )
    return result, out.read_text(encoding='utf-8') if out.is_file() else ''


def bridge_results(killed, total):
    mutants = [
        {
            'id': f'bridge:bridge/r2s_bridge/src/scheduler.cpp:{i}:cxx_add_to_sub',
            'file': 'bridge/r2s_bridge/src/scheduler.cpp',
            'line': i,
            'mutator': 'cxx_add_to_sub',
            'outcome': 'killed' if i <= killed else 'survived',
        }
        for i in range(1, total + 1)
    ]
    return {'component': 'bridge', 'mutants': mutants}


def weakened_crc_results():
    weakened = {
        'id': 'core:core/src/crc.c:42:cxx_add_to_sub',
        'file': 'core/src/crc.c',
        'line': 42,
        'mutator': 'cxx_add_to_sub',
        'outcome': 'survived',
    }
    killed = {
        'id': 'core:core/src/crc.c:43:cxx_add_to_sub',
        'file': 'core/src/crc.c',
        'line': 43,
        'mutator': 'cxx_add_to_sub',
        'outcome': 'killed',
    }
    mull = {'component': 'core', 'mutants': [weakened, killed]}
    mutmut = {'component': 'gen', 'mutants': []}
    return mull, mutmut


def test_a_weakened_check_shows_up_as_a_surviving_mutant(tmp_path):
    """The acceptance case: a weakened check that survives is triaged."""
    mull, mutmut = weakened_crc_results()
    result, report = run_triage(tmp_path, mull, mutmut)
    assert result.returncode == 0, result.stderr
    assert 'core/src/crc.c:42' in report
    assert 'cxx_add_to_sub' in report
    assert 'needs triage' in report.lower()


def test_an_acknowledged_equivalent_leaves_the_triage_list(tmp_path):
    mull, mutmut = weakened_crc_results()
    equivalent = [
        ('core:core/src/crc.c:42:cxx_add_to_sub', 'the caller masks the bit before it matters')
    ]
    result, report = run_triage(tmp_path, mull, mutmut, equivalent)
    assert result.returncode == 0, result.stderr
    assert 'the caller masks the bit before it matters' in report
    triage = report.lower().split('needs triage', 1)[1] if 'needs triage' in report.lower() else ''
    assert 'core/src/crc.c:42' not in triage


def test_the_report_scores_each_component_against_its_floor(tmp_path):
    mull, mutmut = weakened_crc_results()
    result, report = run_triage(tmp_path, mull, mutmut)
    assert result.returncode == 0, result.stderr
    for component, floor in (('core', '85'), ('cpp', '75'), ('gen', '80'), ('bridge', '70')):
        assert component in report
        assert floor in report


def test_a_score_below_its_floor_never_fails_the_command(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut)
    assert result.returncode == 0, result.stderr
    assert report.strip() != ''


def test_a_stale_equivalent_entry_is_reported(tmp_path):
    mull, mutmut = weakened_crc_results()
    equivalent = [('core:core/src/crc.c:99:cxx_add_to_sub', 'left over from an old run')]
    result, report = run_triage(tmp_path, mull, mutmut, equivalent)
    assert result.returncode == 0, result.stderr
    assert 'stale' in report.lower()
    assert 'core/src/crc.c:99' in report


def test_a_missing_result_file_fails_with_a_precise_message(tmp_path):
    out = tmp_path / 'report.md'
    result = subprocess.run(
        [
            sys.executable,
            str(TRIAGE),
            '--mull',
            str(tmp_path / 'absent.json'),
            '--mutmut',
            str(tmp_path / 'mutmut.json'),
            '--equivalent',
            str(tmp_path / 'equivalent.yaml'),
            '--out',
            str(out),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode != 0
    assert 'absent.json' in result.stderr


def test_the_report_carries_each_suite_wall_time(tmp_path):
    """The nightly split measures one suite per leg (#1125): the report
    shows each suite's wall time beside its score, so the margin inside
    the timeout is visible."""
    mull, mutmut = weakened_crc_results()
    timings = {'core': 3723, 'bridge': 1800, 'cpp': 900, 'gen': 5400}
    result, report = run_triage(tmp_path, mull, mutmut, timings=timings)
    assert result.returncode == 0, result.stderr
    rows = [line for line in report.splitlines() if line.startswith('|')]
    seconds = [row.split('|')[7].strip() for row in rows[2:6]]
    assert seconds == ['3723', '900', '5400', '1800'], rows


def test_an_unmeasured_suite_reads_no_seconds(tmp_path):
    mull, mutmut = weakened_crc_results()
    result, report = run_triage(tmp_path, mull, mutmut)
    assert result.returncode == 0, result.stderr
    rows = [line for line in report.splitlines() if line.startswith('|')]
    seconds = [row.split('|')[7].strip() for row in rows[2:6]]
    assert seconds == ['n/a', 'n/a', 'n/a', 'n/a'], rows


def test_a_timings_file_naming_no_component_fails_loudly(tmp_path):
    mull, mutmut = weakened_crc_results()
    result, _ = run_triage(tmp_path, mull, mutmut, timings={'bogus': 12})
    assert result.returncode != 0
    assert 'bogus' in result.stderr


def test_a_missing_timings_file_fails_loudly(tmp_path):
    mull, mutmut = weakened_crc_results()
    result, _ = run_triage(
        tmp_path, mull, mutmut, extra=('--timings', str(tmp_path / 'absent.json'))
    )
    assert result.returncode != 0
    assert 'timings file' in result.stderr
    assert 'absent.json' in result.stderr


def test_a_missing_suite_reads_no_data_and_never_gates(tmp_path):
    """A leg that uploads no result file (a timeout mid-suite) must not
    wipe the surviving legs: passed results score, missing ones read no
    data and never fail the gate."""
    killed = {
        'id': 'core:core/src/crc.c:43:cxx_add_to_sub',
        'file': 'core/src/crc.c',
        'line': 43,
        'mutator': 'cxx_add_to_sub',
        'outcome': 'killed',
    }
    mull = {'component': 'core', 'mutants': [killed]}
    (tmp_path / 'mull.json').write_text(json.dumps(mull), encoding='utf-8')
    (tmp_path / 'equivalent.yaml').write_text('', encoding='utf-8')
    out = tmp_path / 'report.md'
    result = subprocess.run(
        [
            sys.executable,
            str(TRIAGE),
            '--mull',
            str(tmp_path / 'mull.json'),
            '--equivalent',
            str(tmp_path / 'equivalent.yaml'),
            '--out',
            str(out),
            '--gate',
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    report = out.read_text(encoding='utf-8')
    assert report.count('no data') == 3, report
    assert '| core | 1 | 1 | 100% | 85% | ok |' in report


def test_the_report_table_has_matching_header_and_row_widths(tmp_path):
    mull, mutmut = weakened_crc_results()
    result, report = run_triage(tmp_path, mull, mutmut)
    assert result.returncode == 0, result.stderr
    # The score table carries the Seconds column while the per-file table
    # does not, so each contiguous table must be uniform on its own: a
    # dropped cell still fails its table.
    tables, block = [], []
    for line in report.splitlines():
        if line.startswith('|'):
            block.append(line)
        elif block:
            tables.append(block)
            block = []
    if block:
        tables.append(block)
    assert len(tables) == 2, report
    for rows in tables:
        assert len(rows) > 2, report
        widths = {len(row.split('|')) for row in rows}
        assert len(widths) == 1, rows


def half_killed_results():
    killed = {
        'id': 'core:core/src/crc.c:43:cxx_add_to_sub',
        'file': 'core/src/crc.c',
        'line': 43,
        'mutator': 'cxx_add_to_sub',
        'outcome': 'killed',
    }
    survived = {
        'id': 'core:core/src/crc.c:42:cxx_add_to_sub',
        'file': 'core/src/crc.c',
        'line': 42,
        'mutator': 'cxx_add_to_sub',
        'outcome': 'survived',
    }
    mull = {'component': 'core', 'mutants': [survived, killed]}
    mutmut = {'component': 'gen', 'mutants': []}
    return mull, mutmut


def test_the_gate_fails_a_measured_score_below_its_floor(tmp_path):
    mull, mutmut = half_killed_results()
    result, report = run_triage(tmp_path, mull, mutmut, extra=('--gate',))
    assert result.returncode != 0
    assert 'core' in result.stderr
    assert '50%' in result.stderr
    assert '85%' in result.stderr
    assert report.strip() != ''


def test_the_gate_passes_a_score_at_its_floor(tmp_path):
    mutants = [
        {
            'id': f'core:core/src/crc.c:{i}:cxx_add_to_sub',
            'file': 'core/src/crc.c',
            'line': i,
            'mutator': 'cxx_add_to_sub',
            'outcome': 'killed' if i < 17 else 'survived',
        }
        for i in range(20)
    ]
    mull = {'component': 'core', 'mutants': mutants}
    mutmut = {'component': 'gen', 'mutants': []}
    result, _ = run_triage(tmp_path, mull, mutmut, extra=('--gate',))
    assert result.returncode == 0, result.stderr


def test_the_gate_ignores_components_with_no_data(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, _ = run_triage(tmp_path, mull, mutmut, extra=('--gate',))
    assert result.returncode == 0, result.stderr


def test_the_gate_reads_its_floors_from_a_file(tmp_path):
    floors = tmp_path / 'floors.yaml'
    floors.write_text(
        'mutation_floors:\n  core: 99\n  cpp: 99\n  gen: 99\n  bridge: 99\n', encoding='utf-8'
    )
    mull, mutmut = half_killed_results()
    result, _ = run_triage(tmp_path, mull, mutmut, extra=('--gate', '--floors', str(floors)))
    assert result.returncode != 0
    assert '99%' in result.stderr


def test_the_gate_rejects_a_non_integer_floor(tmp_path):
    floors = tmp_path / 'floors.yaml'
    floors.write_text(
        'mutation_floors:\n  core: high\n  cpp: 75\n  gen: 80\n  bridge: 70\n', encoding='utf-8'
    )
    mull, mutmut = half_killed_results()
    result, _ = run_triage(tmp_path, mull, mutmut, extra=('--gate', '--floors', str(floors)))
    assert result.returncode != 0
    assert 'core' in result.stderr


def test_the_gate_rejects_a_floors_file_missing_a_component(tmp_path):
    floors = tmp_path / 'floors.yaml'
    floors.write_text('mutation_floors:\n  core: 85\n', encoding='utf-8')
    mull, mutmut = half_killed_results()
    result, _ = run_triage(tmp_path, mull, mutmut, extra=('--gate', '--floors', str(floors)))
    assert result.returncode != 0
    assert 'cpp' in result.stderr


def test_the_report_scores_the_bridge_from_its_own_results(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut, bridge=bridge_results(3, 4))
    assert result.returncode == 0, result.stderr
    bridge_row = next(line for line in report.splitlines() if line.startswith('| bridge '))
    assert '| 3 ' in bridge_row
    assert '| 4 ' in bridge_row
    assert '75%' in bridge_row
    assert 'no data' not in bridge_row


def test_the_gate_fails_a_bridge_score_below_its_floor(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(
        tmp_path, mull, mutmut, bridge=bridge_results(1, 2), extra=('--gate',)
    )
    assert result.returncode != 0
    assert 'bridge' in result.stderr
    assert '50%' in result.stderr
    assert '70%' in result.stderr
    assert report.strip() != ''


def test_the_gate_passes_a_bridge_score_at_its_floor(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, _ = run_triage(tmp_path, mull, mutmut, bridge=bridge_results(7, 10), extra=('--gate',))
    assert result.returncode == 0, result.stderr


def test_an_unmeasured_bridge_never_fails_the_gate(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(
        tmp_path, mull, mutmut, bridge={'component': 'bridge', 'mutants': []}, extra=('--gate',)
    )
    assert result.returncode == 0, result.stderr
    assert 'no data' in report


def test_a_bridge_survivor_needs_triage_like_a_core_one(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut, bridge=bridge_results(0, 1))
    assert result.returncode == 0, result.stderr
    assert 'bridge/r2s_bridge/src/scheduler.cpp:1' in report
    assert 'needs triage' in report.lower()


def cpp_results(killed, total):
    mutants = [
        {
            'id': f'cpp:cpp/src/runtime.cpp:{i}:cxx_add_to_sub',
            'file': 'cpp/src/runtime.cpp',
            'line': i,
            'mutator': 'cxx_add_to_sub',
            'outcome': 'killed' if i <= killed else 'survived',
        }
        for i in range(1, total + 1)
    ]
    return {'component': 'cpp', 'mutants': mutants}


def test_the_report_scores_cpp_from_its_own_results(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut, cpp=cpp_results(3, 4))
    assert result.returncode == 0, result.stderr
    cpp_row = next(line for line in report.splitlines() if line.startswith('| cpp '))
    assert '| 3 ' in cpp_row
    assert '| 4 ' in cpp_row
    assert '75%' in cpp_row
    assert 'no data' not in cpp_row


def test_the_gate_fails_a_cpp_score_below_its_floor(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut, cpp=cpp_results(1, 2), extra=('--gate',))
    assert result.returncode != 0
    assert 'cpp' in result.stderr
    assert '50%' in result.stderr
    assert '75%' in result.stderr
    assert report.strip() != ''


def test_the_gate_passes_a_cpp_score_at_its_floor(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, _ = run_triage(tmp_path, mull, mutmut, cpp=cpp_results(3, 4), extra=('--gate',))
    assert result.returncode == 0, result.stderr


def test_an_unmeasured_cpp_never_fails_the_gate(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(
        tmp_path, mull, mutmut, cpp={'component': 'cpp', 'mutants': []}, extra=('--gate',)
    )
    assert result.returncode == 0, result.stderr
    assert 'no data' in report


def test_a_cpp_survivor_needs_triage_like_a_core_one(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut, cpp=cpp_results(0, 1))
    assert result.returncode == 0, result.stderr
    assert 'cpp/src/runtime.cpp:1' in report
    assert 'needs triage' in report.lower()


def test_the_report_lists_scores_per_file(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(
        tmp_path, mull, mutmut, bridge=bridge_results(3, 4), cpp=cpp_results(1, 2)
    )
    assert result.returncode == 0, result.stderr
    assert 'scores per file' in report.lower()
    per_file = report.lower().split('scores per file', 1)[1]
    bridge_row = next(
        line for line in per_file.splitlines() if 'bridge/r2s_bridge/src/scheduler.cpp' in line
    )
    assert '75%' in bridge_row
    cpp_row = next(line for line in per_file.splitlines() if 'cpp/src/runtime.cpp' in line)
    assert '50%' in cpp_row


def test_a_file_below_its_floor_reads_below_floor(tmp_path):
    mull = {'component': 'core', 'mutants': []}
    mutmut = {'component': 'gen', 'mutants': []}
    result, report = run_triage(tmp_path, mull, mutmut, cpp=cpp_results(0, 1))
    assert result.returncode == 0, result.stderr
    per_file = report.lower().split('scores per file', 1)[1]
    cpp_row = next(line for line in per_file.splitlines() if 'cpp/src/runtime.cpp' in line)
    assert 'below floor' in cpp_row


def gen_part(part, killed, total, parts=3):
    """One generator leg's result: its own mutants, named after the part."""
    mutants = [
        {
            'id': f'gen:gen/r2s_gen/wire.py:0:r2s_gen.wire.x_part{part}__mutmut_{i}',
            'file': 'gen/r2s_gen/wire.py',
            'line': 0,
            'mutator': f'r2s_gen.wire.x_part{part}__mutmut_{i}',
            'outcome': 'killed' if i <= killed else 'survived',
        }
        for i in range(1, total + 1)
    ]
    return {'component': 'gen', 'part': part, 'parts': parts, 'mutants': mutants}


def run_parts(directory, results, timings=None, extra=('--gate',)):
    """The triage over generator legs only: (result, the gen row)."""
    args = [sys.executable, str(TRIAGE), *extra]
    for number, body in enumerate(results):
        path = directory / f'part-{number}.json'
        path.write_text(json.dumps(body), encoding='utf-8')
        args += ['--mutmut', str(path)]
    (directory / 'equivalent.yaml').write_text('', encoding='utf-8')
    args += ['--equivalent', str(directory / 'equivalent.yaml')]
    if timings is not None:
        (directory / 'timings.json').write_text(json.dumps(timings), encoding='utf-8')
        args += ['--timings', str(directory / 'timings.json')]
    out = directory / 'report.md'
    result = subprocess.run(
        [*args, '--out', str(out)], capture_output=True, text=True, check=False
    )
    report = out.read_text(encoding='utf-8') if out.is_file() else ''
    rows = [line for line in report.splitlines() if line.startswith('| gen |')]
    return result, rows[0] if rows else ''


def test_the_generator_parts_score_as_one_component(tmp_path):
    parts = [gen_part(1, 9, 10), gen_part(2, 8, 10), gen_part(3, 10, 10)]
    timings = {'gen-1': 1500, 'gen-2': 1600, 'gen-3': 1700}
    result, row = run_parts(tmp_path, parts, timings)
    assert result.returncode == 0, result.stderr
    assert row == '| gen | 27 | 30 | 90% | 80% | ok | 1500 + 1600 + 1700 |'


def test_the_gate_judges_the_sum_of_the_parts(tmp_path):
    """One part under the floor passes when the whole is over it, and three
    parts under it fail as one component."""
    result, _ = run_parts(tmp_path, [gen_part(1, 7, 10), gen_part(2, 9, 10), gen_part(3, 9, 10)])
    assert result.returncode == 0, result.stderr
    result, row = run_parts(tmp_path, [gen_part(n, 7, 10) for n in (1, 2, 3)])
    assert result.returncode != 0
    assert result.stderr.strip() == 'mutation: gen 70% is below the floor 80%'
    assert 'below floor' in row


def test_a_missing_part_reads_incomplete_and_never_gates(tmp_path):
    """The cancelled leg already turns the night red: the parts that are
    left are no score of the generator, neither good nor bad."""
    for killed in (10, 1):
        result, row = run_parts(tmp_path, [gen_part(1, killed, 10), gen_part(3, killed, 10)])
        assert result.returncode == 0, result.stderr
        assert '| incomplete: 2 of 3 parts |' in row


def test_parts_that_do_not_fit_together_fail_loudly(tmp_path):
    whole = {'component': 'gen', 'mutants': []}
    overlap = {**gen_part(1, 1, 1), 'part': 2}
    for results, message in (
        ([gen_part(1, 1, 1), gen_part(1, 1, 1)], 'part 1 of gen twice'),
        ([gen_part(1, 1, 1), gen_part(2, 1, 1, parts=2)], 'disagree'),
        ([gen_part(1, 1, 1), whole], 'disagree'),
        ([whole, whole], 'gen twice'),
        ([gen_part(4, 1, 1)], 'no part 4 of 3'),
        ([gen_part(1, 1, 1), overlap], 'in two parts'),
    ):
        result, _ = run_parts(tmp_path, results)
        assert result.returncode != 0, message
        assert message in result.stderr, result.stderr


def test_timings_name_a_component_or_one_of_its_parts(tmp_path):
    for key in ('gen-', 'gen-x', 'gen-0', 'rust-1'):
        result, _ = run_parts(tmp_path, [gen_part(1, 1, 1)], {key: 5})
        assert result.returncode != 0, key
        assert key in result.stderr
