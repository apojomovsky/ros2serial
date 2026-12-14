# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The robustness numbers live in one place and the docs repeat them.

tools/robustness.yaml is the single source for the nightly mutation
floors and the fuzz target map; docs/robustness.md publishes the method
and the current thresholds beside the budgets page. These tests pin that
contract: the yaml carries the section 6 floors, every target maps to a
real seed corpus the fuzz script runs, every mapped source compiles to
code under the fuzz flags, and the docs page repeats every floor and
every target instead of drifting from the file.
"""

import shutil
import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
ROBUSTNESS = ROOT / 'tools' / 'robustness.yaml'
DOCS = ROOT / 'docs' / 'robustness.md'

SECTION_6_FLOORS = {'core': 85, 'cpp': 75, 'gen': 80, 'bridge': 70}


def robustness():
    assert ROBUSTNESS.is_file(), 'tools/robustness.yaml is missing'
    return yaml.safe_load(ROBUSTNESS.read_text(encoding='utf-8'))


def test_the_yaml_carries_the_section_6_mutation_floors():
    assert robustness()['mutation_floors'] == SECTION_6_FLOORS


def test_every_fuzz_target_has_a_seed_corpus_the_fuzz_script_runs():
    fuzz_script = (ROOT / 'scripts' / 'fuzz.sh').read_text(encoding='utf-8')
    for target in robustness()['fuzz_targets']:
        corpus = ROOT / 'core' / 'fuzz' / 'corpus' / target
        assert corpus.is_dir(), f'core/fuzz/corpus/{target} is missing'
        assert target in fuzz_script, f'{target} is not in scripts/fuzz.sh'


def test_every_mapped_source_file_exists():
    for target, sources in robustness()['fuzz_targets'].items():
        for source in sources:
            assert (ROOT / source).is_file(), f'{target} maps a missing file: {source}'


def _fuzz_defines():
    """The feature macros the fuzz build compiles the core with.

    Read from core/features.env, the file scripts/fuzz.sh and the host
    build share, so the check follows the real fuzz flags.
    """
    defines = []
    for line in (ROOT / 'core' / 'features.env').read_text(encoding='utf-8').splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        name, _, value = line.partition('=')
        assert name.startswith('R2S_') and value, f'core/features.env: bad line {line!r}'
        defines.append('-D' + name if value == '1' else f'-D{name}={value}')
    assert defines, 'core/features.env defines no R2S feature macro'
    return defines


def _defined_functions(obj):
    out = subprocess.run(
        ['nm', '--defined-only', str(obj)], capture_output=True, text=True, check=True
    )
    names = []
    for line in out.stdout.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[1] == 'T':
            names.append(parts[2])
    return names


# Mapped sources that stay stubs under the fuzz flags by design, so the
# check below does not apply to them: test_reset.c aggregates the resets,
# and rx.c's ring provides r2s_port_read, which the session harness defines
# itself, so the fuzz build can never enable R2S_WITH_RX_RING.
_FUZZ_STUB_BY_DESIGN = frozenset({'core/src/rx.c', 'core/src/test_reset.c'})


def test_every_mapped_source_compiles_to_code_under_the_fuzz_flags(tmp_path):
    """Every mapped source compiles to code under the fuzz flags.

    A whole-file ifdef source compiled without its macro leaves only its
    test reset, so the fuzzer would never reach that channel. This fails
    while the fuzz build omits a macro a mapped source needs.
    """
    clang = shutil.which('clang')
    assert clang is not None, 'clang not found: run it in the dev image'
    assert shutil.which('nm') is not None, 'nm not found: run it in the dev image'
    defines = _fuzz_defines()
    seen = set()
    for target, sources in robustness()['fuzz_targets'].items():
        for source in sources:
            if source in seen or source in _FUZZ_STUB_BY_DESIGN:
                continue
            seen.add(source)
            obj = tmp_path / (Path(source).stem + '.o')
            cmd = [clang, '-std=c99', '-c', *defines, '-I', 'core/include', source, '-o', str(obj)]
            compiled = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT)
            assert compiled.returncode == 0, (
                f'{target}: {source} does not compile: {compiled.stderr}'
            )
            symbols = _defined_functions(obj)
            names = [name for name in symbols if not name.endswith('_test_reset')]
            assert names, f'{target}: {source} compiles to no functions beyond *_test_reset'


def test_the_docs_page_exists_and_repeats_every_floor():
    assert DOCS.is_file(), 'docs/robustness.md is missing'
    text = DOCS.read_text(encoding='utf-8')
    for component, floor in SECTION_6_FLOORS.items():
        assert component in text, f'{component} is not in docs/robustness.md'
        assert f'{floor}%' in text, f'{floor}% is not in docs/robustness.md'


def test_the_docs_page_names_every_fuzz_target():
    text = DOCS.read_text(encoding='utf-8')
    for target in robustness()['fuzz_targets']:
        assert target in text, f'{target} is not in docs/robustness.md'


def test_the_docs_page_is_published_on_the_site():
    import tools.site_build as site_build

    sources = [page.source for page in site_build.PAGES]
    assert 'docs/robustness.md' in sources


def test_the_docs_page_names_the_bridge_measurement_pipeline():
    text = DOCS.read_text(encoding='utf-8')
    assert 'mutation/bridge' in text, 'docs/robustness.md names no bridge pipeline'
    floor = f'{SECTION_6_FLOORS["bridge"]}%'
    bridge_rows = [line for line in text.splitlines() if 'bridge' in line and floor in line]
    assert bridge_rows, f'no bridge row carries the {floor} floor'
    assert not any('no data' in line for line in bridge_rows), 'the bridge row still reads no data'


def test_the_docs_page_names_the_cpp_measurement_pipeline():
    text = DOCS.read_text(encoding='utf-8')
    assert 'mutation/cpp' in text, 'docs/robustness.md names no cpp pipeline'
    floor = f'{SECTION_6_FLOORS["cpp"]}%'
    cpp_rows = [line for line in text.splitlines() if 'cpp' in line and floor in line]
    assert cpp_rows, f'no cpp row carries the {floor} floor'
    assert not any('no data' in line for line in cpp_rows), 'the cpp row still reads no data'
