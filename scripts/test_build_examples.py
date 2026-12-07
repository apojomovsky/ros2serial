# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The example builds read their compiler flags from the bundled header.

Each inline extractor in build-examples.sh reports a bad header as an
r2s-gen error instead of a traceback, so a non-UTF-8 header fails the
build with a precise line. A known-broken sketch skips by name with its
ticket from ci/examples-known-gaps.txt, so the matrix stays blocking
while the gap is open (#785).
"""

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'build-examples.sh'
SKIP_HELPER = ROOT / 'scripts' / 'build-examples-skip.sh'
GAPS = ROOT / 'ci' / 'examples-known-gaps.txt'


def extractors():
    text = SCRIPT.read_text(encoding='utf-8')
    blocks = [
        block
        for block in re.findall(r"<<'EOF'\n(.*?)\nEOF", text, re.DOTALL)
        if 'build_defines' in block
    ]
    assert blocks, 'build-examples.sh names no flag extractor'
    return blocks


def run_extractor(block, header):
    env = dict(os.environ, PYTHONPATH=str(ROOT / 'gen'))
    return subprocess.run(
        [sys.executable, '-', str(header)], input=block, capture_output=True, text=True, env=env
    )


def test_the_extractors_report_a_valid_header_as_flags(tmp_path):
    header = tmp_path / 'r2s_bundled.h'
    header.write_text('#define R2S_MAX_FRAME 128u\n#define R2S_MAX_NEST 4u\n', encoding='utf-8')

    for block in extractors():
        completed = run_extractor(block, header)

        assert completed.returncode == 0, completed.stderr
        assert '-DR2S_WITH_CODEC' in completed.stdout
        assert 'R2S_MAX_FRAME=128' in completed.stdout


def test_the_extractors_report_a_non_utf8_header_as_an_r2s_gen_error(tmp_path):
    header = tmp_path / 'r2s_bundled.h'
    header.write_bytes(b'#define R2S_MAX_FRAME 128u\n#define R2S_MAX_NEST 4u\n\xff\n')

    for block in extractors():
        completed = run_extractor(block, header)

        assert completed.returncode == 1
        assert 'r2s-gen: error:' in completed.stderr


def run_skip(func, *func_args, gaps_text=None, missing=False, tmp_path=None):
    """One helper call under set -u, the way build-examples.sh sources it."""
    env = dict(os.environ)
    if missing:
        env['R2S_EXAMPLES_KNOWN_GAPS'] = str(tmp_path / 'no-such-gaps.txt')
    elif gaps_text is not None:
        fixture = tmp_path / 'gaps.txt'
        fixture.write_text(gaps_text, encoding='utf-8')
        env['R2S_EXAMPLES_KNOWN_GAPS'] = str(fixture)
    else:
        env.pop('R2S_EXAMPLES_KNOWN_GAPS', None)
    return subprocess.run(
        [
            'bash',
            '-c',
            'set -u; . scripts/build-examples-skip.sh; "$@"',
            'skip-test',
            func,
            *func_args,
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
        env=env,
    )


def test_the_checked_in_registry_validates(tmp_path):
    assert GAPS.is_file(), 'ci/examples-known-gaps.txt is missing'
    assert SKIP_HELPER.is_file(), 'scripts/build-examples-skip.sh is missing'
    completed = run_skip('check_examples_gaps', tmp_path=tmp_path)
    assert completed.returncode == 0, completed.stderr


def test_the_build_sources_the_skip_helper_and_validates_first():
    text = SCRIPT.read_text(encoding='utf-8')
    assert 'build-examples-skip.sh' in text, 'the build never sources the skip helper'
    assert 'check_examples_gaps' in text, 'the build never validates the registry'


def test_an_unlisted_sketch_builds(tmp_path):
    completed = run_skip('skip_example', 'arduino_hello', gaps_text='', tmp_path=tmp_path)
    assert completed.returncode == 1, completed.stdout + completed.stderr


def test_a_listed_sketch_skips_with_its_ticket(tmp_path):
    gaps = 'arduino_blink #785: timer clash on Uno\n'
    completed = run_skip('skip_example', 'arduino_blink', gaps_text=gaps, tmp_path=tmp_path)
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.strip() == 'skip arduino_blink until #785: timer clash on Uno'
    listed = run_skip('skip_example', 'arduino_hello', gaps_text=gaps, tmp_path=tmp_path)
    assert listed.returncode == 1, listed.stdout + listed.stderr


def test_a_duplicate_gaps_entry_fails_the_check(tmp_path):
    completed = run_skip(
        'check_examples_gaps',
        gaps_text='arduino_blink #785: timer clash on Uno\narduino_blink #786: still broken\n',
        tmp_path=tmp_path,
    )
    assert completed.returncode != 0, completed.stdout + completed.stderr
    assert 'duplicate' in completed.stderr, completed.stderr


def test_a_malformed_gaps_line_fails_the_check(tmp_path):
    for bad in ('arduino_blink\n', 'arduino_blink #x: reason\n', 'arduino_blink #785:\n'):
        completed = run_skip('check_examples_gaps', gaps_text=bad, tmp_path=tmp_path)
        assert completed.returncode != 0, bad
        assert 'bad gaps line' in completed.stderr, completed.stderr


def test_an_unknown_sketch_fails_the_check(tmp_path):
    completed = run_skip(
        'check_examples_gaps', gaps_text='no_such_sketch #785: reason\n', tmp_path=tmp_path
    )
    assert completed.returncode != 0, completed.stdout + completed.stderr
    assert 'skips nothing' in completed.stderr, completed.stderr


def test_a_covered_but_unguarded_sketch_fails_the_check(tmp_path):
    # pio_hello lives under examples/ but builds in the platformio job, so a
    # registry entry for it would pass the format yet skip nothing.
    completed = run_skip(
        'check_examples_gaps', gaps_text='pio_hello #785: reason\n', tmp_path=tmp_path
    )
    assert completed.returncode != 0, completed.stdout + completed.stderr
    assert 'skips nothing' in completed.stderr, completed.stderr


def test_several_entries_skip_independently(tmp_path):
    gaps = 'arduino_blink #785: timer clash on Uno\narduino_range #786: stamp clash\n'
    for sketch in ('arduino_blink', 'arduino_range'):
        completed = run_skip('skip_example', sketch, gaps_text=gaps, tmp_path=tmp_path)
        assert completed.returncode == 0, completed.stderr
        assert f'skip {sketch} until #' in completed.stdout, completed.stdout
    listed = run_skip('skip_example', 'arduino_hello', gaps_text=gaps, tmp_path=tmp_path)
    assert listed.returncode == 1, listed.stdout + listed.stderr


def skippable_units():
    block = re.search(r'SKIPPABLE=\((.*?)\)', SKIP_HELPER.read_text(), re.DOTALL).group(1)
    return set(block.split())


def guarded_units():
    text = SCRIPT.read_text(encoding='utf-8')
    names = set(re.findall(r'skip_example ([a-z0-9_]+)', text))
    loops = re.findall(r'for sketch in ([^;]+); do\n\s*skip_example "\$sketch"', text)
    for loop in loops:
        names.update(token for token in loop.split() if token != '\\')
    return names


def test_the_registry_covers_exactly_the_guarded_units():
    """A gaps entry for an unguarded unit would skip nothing: P2 on #785."""
    assert skippable_units() == guarded_units()


def test_a_missing_gaps_file_fails_the_check(tmp_path):
    completed = run_skip('check_examples_gaps', missing=True, tmp_path=tmp_path)
    assert completed.returncode != 0, completed.stdout + completed.stderr
    assert 'not found' in completed.stderr, completed.stderr


def simavr_files():
    return sorted((ROOT / 'examples' / 'tests').glob('test_examples_simavr*.py'))


def simavr_cases(path):
    return re.findall(r'^def (test_\w+)\(', path.read_text(encoding='utf-8'), re.MULTILINE)


def test_the_simavr_selection_covers_every_simavr_case():
    """A gap for one image must not silence the other (#889)."""
    text = SCRIPT.read_text(encoding='utf-8')
    files = simavr_files()
    assert files, 'examples/tests names no simavr test file'
    for path in files:
        cases = simavr_cases(path)
        assert cases, f'{path.name} names no test case'
        whole = re.search(r'pytest[^\n]*' + re.escape(path.name) + r'(?!::)', text)
        for case in cases:
            selected = f'{path.name}::{case}' in text
            assert selected or whole, f'{case} is never selected'


def test_no_simavr_image_gates_on_another():
    """Hello and blink prove their link independently (#889)."""
    text = SCRIPT.read_text(encoding='utf-8')
    for line in text.splitlines():
        flags = set(re.findall(r'[a-z]+_built', line))
        assert len(flags) < 2, f'one image gates on another: {line.strip()}'
