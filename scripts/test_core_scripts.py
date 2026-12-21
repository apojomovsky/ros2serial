# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

import json
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent


def run(args: list[str], cwd: Path, tmp_path: Path) -> subprocess.CompletedProcess:
    env = {
        'PATH': '/usr/bin:/bin:/usr/local/bin',
        'HOME': str(tmp_path),
        'R2S_BUILD_DIR': str(tmp_path / 'b'),
    }
    return subprocess.run(args, cwd=cwd, env=env, capture_output=True, text=True)


def test_core_test_rejects_unknown_configurations_from_any_directory(tmp_path):
    for cwd, script in (
        (ROOT, 'scripts/core-test.sh'),
        (ROOT / 'scripts', 'core-test.sh'),
        (ROOT.parent, None),
    ):
        path = script or str(ROOT / 'scripts/core-test.sh')
        result = run(['bash', path, 'bogus'], cwd, tmp_path)
        assert result.returncode == 1, (cwd, result.stdout + result.stderr)
        assert 'unknown configuration bogus' in result.stdout


def test_c_format_skips_vendored_files_and_checks_the_rest(tmp_path):
    vendor = tmp_path / 'vendor'
    vendor.mkdir()
    bad = 'int  main( void ){return 0;}\n'
    (vendor / 'x.c').write_text(bad)
    (tmp_path / 'y.c').write_text(bad)
    assert (
        run(
            ['bash', str(ROOT / 'scripts/c-format.sh'), str(vendor / 'x.c')], ROOT, tmp_path
        ).returncode
        == 0
    )
    assert (
        run(
            ['bash', str(ROOT / 'scripts/c-format.sh'), str(tmp_path / 'y.c')], ROOT, tmp_path
        ).returncode
        != 0
    )


def test_c_format_skips_the_vendored_ch32fun_tree(tmp_path):
    ch32fun = tmp_path / 'ports' / 'ch32v' / 'ch32fun'
    ch32fun.mkdir(parents=True)
    (ch32fun / 'ch32fun.c').write_text('int  main( void ){return 0;}\n')
    assert (
        run(
            ['bash', str(ROOT / 'scripts/c-format.sh'), str(ch32fun / 'ch32fun.c')],
            ROOT,
            tmp_path,
        ).returncode
        == 0
    )


def _core_compile_commands(tmp_path: Path, name: str, extra_args: list[str]) -> list[str]:
    """Configure the core and return the compile commands of its own sources."""
    build = tmp_path / name
    interpreter = subprocess.run(
        ['bash', 'scripts/r2s-python.sh'],
        cwd=ROOT,
        capture_output=True,
        text=True,
        env={'PATH': '/usr/bin:/bin:/usr/local/bin'},
    )
    assert interpreter.returncode == 0, interpreter.stderr
    generator = ['-G', 'Ninja'] if shutil.which('ninja') else []
    configured = subprocess.run(
        [
            'cmake',
            '-S',
            'core',
            '-B',
            str(build),
            *generator,
            f'-DPython3_EXECUTABLE={interpreter.stdout.strip()}',
            '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON',
            *extra_args,
        ],
        cwd=ROOT,
        capture_output=True,
        text=True,
    )
    assert configured.returncode == 0, configured.stdout + configured.stderr
    database = json.loads((build / 'compile_commands.json').read_text(encoding='utf-8'))
    sources = ROOT / 'core' / 'src'
    commands = []
    for entry in database:
        path = Path(entry['file'])
        if not path.is_absolute():
            path = ROOT / path
        if path.is_relative_to(sources):
            commands.append(entry['command'])
    return commands


@pytest.mark.skipif(shutil.which('cmake') is None, reason='no cmake on PATH')
@pytest.mark.skipif(
    shutil.which('gcc') is None and shutil.which('clang') is None,
    reason='no C compiler on PATH',
)
def test_core_werror_is_off_by_default_and_on_when_asked(tmp_path):
    default = _core_compile_commands(tmp_path, 'default', [])
    assert default, 'a default configure must export the core sources'
    assert all('-Werror' not in command.split() for command in default)
    strict = _core_compile_commands(tmp_path, 'strict', ['-DR2S_WERROR=ON'])
    assert strict, 'a strict configure must export the core sources'
    assert all('-Werror' in command.split() for command in strict)
