# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The installed Arduino entry point supplies a complete, usable library."""

import json
import os
import runpy
import shutil
import sys
from pathlib import Path

import pytest
from r2s_gen import arduino


def test_library_contains_runtime_core_port_and_example(tmp_path):
    out = tmp_path / 'library'
    assert arduino.main(['library', '--out', str(out), '--distro', 'jazzy']) == 0
    expected = [
        'src/r2s/r2s.h',
        'src/session.c',
        'src/runtime.cpp',
        'src/r2s_arduino_port.cpp',
        'src/r2s_config.h',
        'src/std_msgs/msg/bool.hpp',
    ]
    # An isolated build installs no examples: the sketches ship in the release
    # ZIP instead, so only a checkout stages them.
    if arduino._examples_root() is not None:
        expected.append('examples/button_led/button_led.ino')
    for name in expected:
        assert (out / name).is_file(), name
    assert not (out / 'src/test_reset.c').exists()


def test_library_refuses_existing_destination(tmp_path, capsys):
    sentinel = tmp_path / 'my_sketch.ino'
    sentinel.write_text('keep my code')
    assert arduino.main(['library', '--out', str(tmp_path)]) == 1
    assert sentinel.read_text() == 'keep my code'
    assert 'already exists' in capsys.readouterr().err


def test_library_rejects_unknown_distro_without_creating_output(tmp_path):
    out = tmp_path / 'library'
    assert arduino.main(['library', '--out', str(out), '--distro', 'unknown']) != 0
    assert not out.exists()


def test_compile_passes_limits_and_paths_without_shell_expansion(tmp_path, monkeypatch):
    library = tmp_path / 'library with spaces'
    assert arduino.main(['library', '--out', str(library)]) == 0
    fake = tmp_path / 'arduino-cli'
    capture = tmp_path / 'arguments.json'
    fake.write_text(
        '#!/usr/bin/env python3\nimport json, os, sys\n'
        'open(os.environ["CAPTURE"], "w").write(json.dumps(sys.argv[1:]))\n'
        'sys.exit(7)\n'
    )
    fake.chmod(0o755)
    monkeypatch.setenv('PATH', str(tmp_path) + os.pathsep + os.environ['PATH'])
    monkeypatch.setenv('CAPTURE', str(capture))
    sketch = library / 'examples/button_led'
    if not sketch.is_dir():
        # An isolated build stages no examples: the compile path only needs a directory.
        sketch.mkdir(parents=True)
    out = tmp_path / 'firmware'
    result = arduino.main(
        [
            'compile',
            '--library',
            str(library),
            '--fqbn',
            'arduino:avr:uno',
            '--out',
            str(out),
            str(sketch),
        ]
    )
    assert result == 7
    args = json.loads(capture.read_text())
    assert args[0] == 'compile'
    assert args[args.index('--library') + 1] == str(library)
    assert args[-1] == str(sketch)
    for language in ('c', 'cpp'):
        flags = next(arg for arg in args if arg.startswith(f'compiler.{language}.extra_flags='))
        assert '-DR2S_WITH_CODEC' in flags
        assert '-DR2S_MAX_FRAME=' in flags
        assert '-DR2S_MAX_NEST=' in flags


def test_compile_rejects_incomplete_library(tmp_path, capsys):
    assert (
        arduino.main(
            [
                'compile',
                '--library',
                str(tmp_path),
                '--fqbn',
                'arduino:avr:uno',
                '--out',
                str(tmp_path / 'out'),
                str(tmp_path),
            ]
        )
        == 1
    )
    assert 'r2s_bundled.h' in capsys.readouterr().err


def test_compile_reports_missing_arduino_cli(tmp_path, monkeypatch, capsys):
    library = tmp_path / 'library'
    assert arduino.main(['library', '--out', str(library)]) == 0
    sketch = library / 'examples/button_led'
    if not sketch.is_dir():
        # An isolated build stages no examples: the missing binary, not the sketch, is under test.
        sketch.mkdir(parents=True)
    monkeypatch.setenv('PATH', '')
    assert (
        arduino.main(
            [
                'compile',
                '--library',
                str(library),
                '--fqbn',
                'arduino:avr:uno',
                '--out',
                str(tmp_path / 'out'),
                str(sketch),
            ]
        )
        == 1
    )
    assert 'arduino-cli' in capsys.readouterr().err


def test_compile_rejects_a_sketch_path_that_is_not_a_directory(tmp_path, capsys):
    # A typo in the sketch argument must name the path, not reach arduino-cli
    # and fail with its own message.
    library = tmp_path / 'library'
    assert arduino.main(['library', '--out', str(library)]) == 0
    missing = tmp_path / 'examples' / 'no_such_sketch'
    assert (
        arduino.main(
            [
                'compile',
                '--library',
                str(library),
                '--fqbn',
                'arduino:avr:uno',
                '--out',
                str(tmp_path / 'out'),
                str(missing),
            ]
        )
        == 1
    )
    assert str(missing) in capsys.readouterr().err


def test_main_returns_the_parser_exit_code_without_a_command():
    # argparse leaves through SystemExit; the entry point turns that into a
    # return code so a caller never sees a traceback for a usage error.
    assert arduino.main([]) == 2


def test_running_the_module_as_a_script_exits_with_main(tmp_path, monkeypatch):
    monkeypatch.setattr(
        sys, 'argv', ['r2s-arduino', 'library', '--out', str(tmp_path / 'script-library')]
    )
    with pytest.raises(SystemExit) as raised:
        runpy.run_module('r2s_gen.arduino', run_name='__main__')
    assert raised.value.code == 0
    assert (tmp_path / 'script-library' / 'src/r2s/r2s.h').is_file()


def make_share(root: Path, package: str, tree: str, *names: str) -> Path:
    """An installed share carrying one firmware tree with the named files."""
    share = root / 'share' / package
    for name in names:
        target = share / tree / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text('fake\n')
    return share


def make_shares(root: Path) -> dict[str, Path]:
    """Installed shares for every firmware tree plus the bundled examples."""
    shares = {
        'r2s_core': make_share(root, 'r2s_core', 'core', 'include/r2s/r2s.h', 'src/session.c'),
        'r2s_cpp': make_share(
            root, 'r2s_cpp', 'cpp', 'include/r2s/runtime.hpp', 'src/runtime.cpp'
        ),
        'r2s_arduino': make_share(
            root,
            'r2s_arduino',
            'ports/arduino',
            'r2s_arduino_port.h',
            'r2s_arduino_port.cpp',
        ),
    }
    sketch = shares['r2s_arduino'] / 'examples' / 'arduino_button_led'
    sketch.mkdir(parents=True)
    (sketch / 'arduino_button_led.ino').write_text('fake\n')
    (sketch / 'notes.txt').write_text('not staged\n')
    return shares


def installed_mode(monkeypatch, shares: dict[str, Path]) -> None:
    """Resolve every tree from the shares, as an installed r2s_gen does."""
    monkeypatch.setattr(arduino, '_checkout_root', lambda: None)
    monkeypatch.setattr(arduino, '_share', lambda package: shares.get(package))


def test_checkout_trees_win_over_the_shares(tmp_path, monkeypatch):
    # From a checkout the trees come from the working tree, so an edit is
    # staged without reinstalling; the shares are never consulted. An isolated
    # build has no checkout, so the premise is inverted there.
    if arduino._checkout_root() is None:
        pytest.skip('no checkout here; an isolated build resolves every tree from shares')

    def no_share(package: str):
        raise AssertionError(f'shares must not resolve in a checkout: {package}')

    monkeypatch.setattr(arduino, '_share', no_share)
    root = arduino._tree_root('r2s_core', 'core/include/r2s', 'core/src')
    assert (root / 'core' / 'include' / 'r2s' / 'r2s.h').is_file()


def test_installed_roots_come_from_the_shares(tmp_path, monkeypatch):
    monkeypatch.setattr(arduino, '_checkout_root', lambda: None)
    shares = make_shares(tmp_path)
    monkeypatch.setattr(arduino, '_share', lambda package: shares.get(package))
    assert arduino._tree_root('r2s_core', 'core/include/r2s', 'core/src') == shares['r2s_core']


def test_installed_mode_stages_a_complete_library(tmp_path, monkeypatch):
    installed_mode(monkeypatch, make_shares(tmp_path))
    out = tmp_path / 'library'
    assert arduino.main(['library', '--out', str(out), '--distro', 'jazzy']) == 0
    for name in (
        'src/r2s/r2s.h',
        'src/session.c',
        'src/runtime.cpp',
        'src/r2s_arduino_port.cpp',
        'src/r2s_config.h',
        'src/std_msgs/msg/bool.hpp',
        'examples/button_led/button_led.ino',
    ):
        assert (out / name).is_file(), name
    assert not (out / 'examples/button_led/notes.txt').exists()


def test_checkout_root_returns_none_outside_a_checkout(tmp_path, monkeypatch):
    monkeypatch.setattr(arduino, '_r2s_gen_dir', lambda: tmp_path / 'elsewhere')
    assert arduino._checkout_root() is None


def test_share_returns_none_for_an_unknown_package():
    assert arduino._share('no_such_package_xyz') is None


def test_share_returns_none_without_ament(monkeypatch):
    monkeypatch.setitem(sys.modules, 'ament_index_python', None)
    monkeypatch.setitem(sys.modules, 'ament_index_python.packages', None)
    assert arduino._share('r2s_core') is None


def test_installed_mode_names_each_missing_tree(tmp_path, monkeypatch, capsys):
    for missing in ('r2s_core', 'r2s_cpp', 'r2s_arduino'):
        shares = make_shares(tmp_path / missing)
        del shares[missing]
        installed_mode(monkeypatch, shares)
        out = tmp_path / f'library-{missing}'
        assert arduino.main(['library', '--out', str(out)]) == 1
        assert missing in capsys.readouterr().err
        assert not out.exists()


def test_installed_mode_without_examples_omits_the_menu(tmp_path, monkeypatch, capsys):
    shares = make_shares(tmp_path)
    shutil.rmtree(shares['r2s_arduino'] / 'examples')
    installed_mode(monkeypatch, shares)
    out = tmp_path / 'library'
    assert arduino.main(['library', '--out', str(out)]) == 0
    assert (out / 'src/session.c').is_file()
    assert not (out / 'examples').exists()
    assert 'example' in capsys.readouterr().err.lower()


def test_library_rejects_an_incomplete_installation(tmp_path, monkeypatch, capsys):
    # A package built without its firmware assets must fail before it creates
    # a library that looks ready and is not.
    installed_mode(monkeypatch, {})
    assert arduino.main(['library', '--out', str(tmp_path / 'library')]) == 1
    assert 'r2s_core' in capsys.readouterr().err
    assert not (tmp_path / 'library').exists()
