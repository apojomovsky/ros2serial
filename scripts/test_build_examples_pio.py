# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The PlatformIO install-and-build gate stages the library and builds it.

`scripts/build-examples-pio.sh` is the X7 acceptance step: it installs the
pinned PlatformIO Core and the pinned Atmel AVR platform into a cache
directory, never into the dev image, stages the platformio layout with the
core and the Arduino port glue as one library, then builds it for Uno and
Mega with `pio ci`. A `--stage-only` run stages the library and reports
the build flags without invoking PlatformIO, so the suite pins the
staging without the downloads.
"""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'build-examples-pio.sh'


def run(args, cwd, tmp_path, extra_env=None):
    # The interpreter's directory first, as the suite runs it: the generate
    # step validates the config, which needs the image's jsonschema.
    path = [str(Path(sys.executable).parent), '/usr/bin', '/bin', '/usr/local/bin']
    env = {
        'PATH': ':'.join(path),
        'HOME': str(tmp_path),
        'R2S_BUILD_DIR': str(tmp_path / 'b'),
        'R2S_CACHE_DIR': str(tmp_path / 'cache'),
    }
    if extra_env:
        env.update(extra_env)
    # A parse regression must fail, never hang the suite.
    return subprocess.run(args, cwd=cwd, env=env, capture_output=True, text=True, timeout=120)


def stub_pio(bin_dir):
    """A PlatformIO stand-in that records its arguments and succeeds.

    It mimics `pio ci` by leaving one firmware per named board under
    .pio/build, so the gate's artifact check runs against the same layout
    the real build produces.
    """
    bin_dir.mkdir(parents=True, exist_ok=True)
    pio = bin_dir / 'pio'
    pio.write_text(
        '#!/usr/bin/env bash\n'
        'echo "$@" >> "$R2S_PIO_LOG"\n'
        'want_board=0\n'
        'lib=""\n'
        'for arg in "$@"; do\n'
        '  case "$arg" in\n'
        '  --board)\n'
        '    want_board=1\n'
        '    ;;\n'
        '  --board=*)\n'
        '    mkdir -p ".pio/build/${arg#--board=}"\n'
        '    : > ".pio/build/${arg#--board=}/firmware.elf"\n'
        '    ;;\n'
        '  --lib=*)\n'
        '    lib="${arg#--lib=}"\n'
        '    ;;\n'
        '  *)\n'
        '    if [ "$want_board" = 1 ]; then\n'
        '      mkdir -p ".pio/build/$arg"\n'
        '      : > ".pio/build/$arg/firmware.elf"\n'
        '      want_board=0\n'
        '    fi\n'
        '    ;;\n'
        '  esac\n'
        'done\n'
        '# Mimic verbose compile lines from the staged manifest, so the\n'
        '# gate proves the flags it staged reach the log it greps.\n'
        'if [ -n "$lib" ] && [ -f "$lib/library.json" ]; then\n'
        '  grep -o \'"-D[^"]*"\' "$lib/library.json" | tr -d \'"\' | while read -r flag; do\n'
        '    echo "avr-gcc $flag -c lib.c"\n'
        '  done\n'
        'fi\n'
        'exit 0\n'
    )
    pio.chmod(0o755)
    return pio


def test_the_helper_rejects_an_unknown_board(tmp_path):
    result = run(['bash', str(SCRIPT), '--board', 'bogus'], ROOT, tmp_path)

    assert result.returncode != 0
    assert 'bogus' in result.stderr


def test_the_helper_rejects_an_unknown_option(tmp_path):
    result = run(['bash', str(SCRIPT), '--sketchbogus'], ROOT, tmp_path)

    assert result.returncode != 0


def test_the_helper_rejects_a_missing_option_value_without_hanging(tmp_path):
    result = run(['bash', str(SCRIPT), '--board'], ROOT, tmp_path)

    assert result.returncode != 0
    assert 'needs a value' in result.stderr


def test_the_helper_fails_when_versions_env_names_no_platformio(tmp_path):
    bin_dir = tmp_path / 'bin'
    stub_pio(bin_dir)
    result = run(
        ['bash', str(SCRIPT), '--board', 'uno'],
        ROOT,
        tmp_path,
        extra_env={
            'PATH': f'{bin_dir}:/usr/bin:/bin',
            'R2S_VERSIONS_ENV': str(tmp_path / 'empty-versions.env'),
        },
    )

    assert result.returncode != 0
    assert 'PLATFORMIO_VERSION' in result.stderr


def test_stage_only_stages_the_platformio_library_and_reports_the_flags(tmp_path):
    lib = tmp_path / 'lib'
    result = run(
        ['bash', str(SCRIPT), '--board', 'uno', '--lib', str(lib), '--stage-only'],
        ROOT,
        tmp_path,
    )

    assert result.returncode == 0, result.stderr
    for name in (
        'library.json',
        'src/r2s_generated.h',
        'src/r2s_generated.c',
        'src/r2s_arduino_port.cpp',
        'src/r2s_arduino_port.h',
        'src/r2s/r2s_codec.h',
    ):
        assert (lib / name).is_file(), name
    assert not (lib / 'src' / 'test_reset.c').exists()
    manifest = json.loads((lib / 'library.json').read_text(encoding='utf-8'))
    assert manifest['frameworks'] == 'arduino'
    assert manifest['platforms'] == ['atmelavr', 'espressif32']
    assert '-DR2S_WITH_CODEC' in manifest['build']['flags']
    assert any(flag.startswith('-DR2S_MAX_FRAME=') for flag in manifest['build']['flags'])
    assert '-DR2S_WITH_CODEC' in result.stdout
    assert 'R2S_MAX_FRAME=' in result.stdout


# The CH32V PlatformIO example the family design names: one env per
# first-release part, on the community platform's ch32fun framework.
CH32V_ENVS = {
    'ch32v003': 'genericCH32V003F4P6',
    'ch32v002': 'genericCH32V002F4P6',
}


def ch32v_env_boards():
    """The board each ch32v_pio env builds, from the checked-in ini."""
    text = (ROOT / 'examples' / 'ch32v_pio' / 'platformio.ini').read_text(encoding='utf-8')
    envs = {}
    current = None
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith('[') and stripped.endswith(']'):
            name = stripped[1:-1]
            current = name[4:] if name.startswith('env:') else None
        elif current is not None and stripped.startswith('board'):
            _, _, value = stripped.partition('=')
            envs[current] = value.strip()
    return envs


def test_the_ch32v_example_names_only_the_design_parts():
    assert ch32v_env_boards() == CH32V_ENVS


def test_the_ch32v_example_builds_on_the_ch32fun_framework():
    text = (ROOT / 'examples' / 'ch32v_pio' / 'platformio.ini').read_text(encoding='utf-8')
    assert 'framework = ch32fun' in text


def test_the_build_invokes_pio_ci_for_both_boards(tmp_path):
    bin_dir = tmp_path / 'bin'
    stub_pio(bin_dir)
    log = tmp_path / 'pio.log'
    result = run(
        ['bash', str(SCRIPT)],
        ROOT,
        tmp_path,
        extra_env={
            'R2S_PIO_LOG': str(log),
            'R2S_PIO_BIN': str(bin_dir / 'pio'),
        },
    )

    assert result.returncode == 0, result.stderr
    assert log.is_file(), 'the build must invoke PlatformIO'
    invocation = log.read_text(encoding='utf-8')
    parts = invocation.split()
    assert 'ci' in parts
    assert any(part == '--board' or part.startswith('--board=') for part in parts)
    assert 'uno' in invocation
    assert 'mega' in invocation
    assert any(part == '--lib' or part.startswith('--lib=') for part in parts)
