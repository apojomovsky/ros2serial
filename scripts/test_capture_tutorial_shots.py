# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The tutorial screenshot capture: arguments, gates, and shot reporting.

`scripts/capture-tutorial-shots.sh` drives a real Arduino IDE under Xvfb,
installs the library from the bundle zip, uploads to the board on the given
device, and captures every shot the shot list names. These tests drive the
script with stub stand-ins for Xvfb, the IDE, and docker, so the usage
errors and the unreachable-shot reports are checked without a display, an
IDE, or a board.
"""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'capture-tutorial-shots.sh'

FAILING = """#!/usr/bin/env bash
echo "stub-{name}: no {name} here" >&2
exit 3
"""


def run(args, env=None, tmp_path=None):
    """Run the capture script with stubs first on PATH."""
    work = Path(tmp_path) if tmp_path else Path('/tmp')
    bindir = work / 'cap-bin'
    bindir.mkdir(parents=True, exist_ok=True)
    merged = {'PATH': f'{bindir}:/usr/bin:/bin', 'HOME': str(work)}
    merged.update(env or {})
    return subprocess.run(
        ['bash', str(SCRIPT), *args],
        cwd=ROOT,
        env=merged,
        capture_output=True,
        text=True,
    )


def test_usage_names_the_device_argument(tmp_path):
    result = run([], tmp_path=tmp_path)
    assert result.returncode == 2
    assert 'PORT=/dev/ttyACM1' in result.stderr or '/dev/ttyACM' in result.stderr


def test_a_missing_device_is_refused_by_name(tmp_path):
    result = run(['/dev/does-not-exist'], tmp_path=tmp_path)
    assert result.returncode == 2
    assert '/dev/does-not-exist' in result.stderr


def test_a_missing_display_server_is_reported_as_its_shot(tmp_path):
    bindir = tmp_path / 'cap-bin'
    bindir.mkdir(parents=True, exist_ok=True)
    (bindir / 'Xvfb').write_text(FAILING.format(name='Xvfb'))
    (bindir / 'Xvfb').chmod(0o755)
    (tmp_path / 'empty.zip').write_bytes(b'')
    result = run(
        ['/dev/null', '--out', str(tmp_path / 'shots'), '--zip', str(tmp_path / 'empty.zip')],
        tmp_path=tmp_path,
    )
    assert result.returncode != 0
    assert 'ide-window' in (result.stdout + result.stderr)


def test_an_unusable_device_names_the_terminal_shot(tmp_path):
    # The char-device gate fires before any bridge run, so this names the
    # shot attribution, not a bridge failure.
    port = tmp_path / 'ttyACM9'
    port.write_bytes(b'')
    (tmp_path / 'empty.zip').write_bytes(b'')
    result = run(
        [
            str(port),
            '--out',
            str(tmp_path / 'shots'),
            '--skip-ide',
            '--zip',
            str(tmp_path / 'empty.zip'),
        ],
        tmp_path=tmp_path,
    )
    assert result.returncode != 0
    assert 'topic-list' in (result.stdout + result.stderr)


def test_the_shot_list_names_every_captured_file(tmp_path):
    del tmp_path
    names = [
        '01-zip-menu.png',
        '02-library-listed.png',
        '03-sketch-open.png',
        '04-board-menu.png',
        '05-port-menu.png',
        '06-upload-done.png',
        '07-topic-list.png',
        '08-host-node-led.png',
    ]
    page = (ROOT / 'docs' / 'tutorial-screenshots.md').read_text(encoding='utf-8')
    for name in names:
        assert name in page, f'{name} is captured but the shot list never names it'


def test_the_page_references_every_captured_file():
    # Shots 07-08 return with #1002; the page names them only in the
    # pending note until then, and references the six landed images.
    page = (ROOT / 'docs' / 'tutorial.md').read_text(encoding='utf-8')
    for number in ('01', '02', '03', '04', '05', '06'):
        assert f'images/tutorial/{number}' in page, (
            f'shot {number} is captured but the page never references it'
        )
    assert '#1002' in page, 'the page never says shots 07-08 wait for #1002'
    for name in ('07', '08'):
        assert f'images/tutorial/{name}' not in page, (
            f'shot {name} waits for #1002 but the page embeds its image'
        )
