# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The tutorial annotation render: spec ops become ImageMagick draws.

`scripts/annotate-tutorial-shots.sh` reads docs/images/tutorial/annotations.txt
and redraws every listed rectangle, arrow and numbered callout over the raw
captures. These tests render tiny fixtures with the real convert and check the
drawings land, plus that an unknown shot and a bad geometry stop the render.
"""

import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'annotate-tutorial-shots.sh'
SPEC = ROOT / 'docs' / 'images' / 'tutorial' / 'annotations.txt'
SECTION = re.compile(r'^\[(.+\.png)\]$')

# Shots 07-08 return with #1002, which tracks the bridge capture on real
# hardware; until then the spec, the raws, and the page cover 01-06.
SHOTS = (
    '01-zip-menu.png',
    '02-library-listed.png',
    '03-sketch-open.png',
    '04-board-menu.png',
    '05-port-menu.png',
    '06-upload-done.png',
)

needs_convert = pytest.mark.skipif(
    shutil.which('convert') is None or shutil.which('identify') is None,
    reason='ImageMagick is not installed',
)


def render(tmp_path, spec, raw='shot.png'):
    """Render one spec over a blank raw capture, return the output dir."""
    rawdir = tmp_path / 'raw'
    rawdir.mkdir()
    subprocess.run(
        ['convert', '-size', '120x90', 'xc:white', str(rawdir / raw)],
        check=True,
    )
    (tmp_path / 'annotations.txt').write_text(spec, encoding='utf-8')
    outdir = tmp_path / 'out'
    result = subprocess.run(
        [
            'bash',
            str(SCRIPT),
            '--spec',
            str(tmp_path / 'annotations.txt'),
            '--raw',
            str(rawdir),
            '--out',
            str(outdir),
        ],
        capture_output=True,
        text=True,
    )
    return result, outdir


@needs_convert
def test_a_rectangle_marks_the_raw_capture(tmp_path):
    result, outdir = render(tmp_path, '[shot.png]\nrect 10 10 40 20\n')
    assert result.returncode == 0, result.stderr
    made = outdir / 'shot.png'
    assert made.is_file()
    before = subprocess.run(
        ['compare', '-metric', 'RMSE', str(tmp_path / 'raw' / 'shot.png'), str(made), 'null:'],
        capture_output=True,
        text=True,
    )
    assert before.returncode == 1, 'the rectangle left the capture unchanged'
    assert not before.stderr.strip().startswith('0 '), before.stderr


@needs_convert
def test_an_arrow_and_a_callout_render(tmp_path):
    result, _ = render(tmp_path, '[shot.png]\narrow 10 80 60 30\ncallout 1 90 20 Pick this\n')
    assert result.returncode == 0, result.stderr


@needs_convert
def test_an_unknown_shot_stops_the_render(tmp_path):
    rawdir = tmp_path / 'raw'
    rawdir.mkdir()
    (tmp_path / 'annotations.txt').write_text('[missing.png]\nrect 1 1 2 2\n', encoding='utf-8')
    result = subprocess.run(
        [
            'bash',
            str(SCRIPT),
            '--spec',
            str(tmp_path / 'annotations.txt'),
            '--raw',
            str(rawdir),
            '--out',
            str(tmp_path / 'out'),
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0
    assert 'missing.png' in result.stderr


@needs_convert
def test_a_bad_geometry_stops_the_render(tmp_path):
    result, _ = render(tmp_path, '[shot.png]\nrect 10 10 wide 20\n')
    assert result.returncode != 0
    assert 'rect' in result.stderr


@needs_convert
def test_a_crop_trims_the_output_dimensions(tmp_path):
    result, outdir = render(tmp_path, '[shot.png]\ncrop 10 10 60 40\nrect 5 5 20 10\n')
    assert result.returncode == 0, result.stderr
    made = outdir / 'shot.png'
    assert made.is_file()
    probed = subprocess.run(
        ['identify', '-format', '%w %h', str(made)],
        capture_output=True,
        text=True,
    )
    assert probed.stdout.strip() == '60 40', probed.stdout


@needs_convert
def test_a_crop_after_a_draw_stops_the_render(tmp_path):
    result, _ = render(tmp_path, '[shot.png]\nrect 10 10 20 10\ncrop 0 0 60 40\n')
    assert result.returncode != 0
    assert 'crop' in result.stderr


@needs_convert
def test_a_crop_outside_the_raw_stops_the_render(tmp_path):
    result, _ = render(tmp_path, '[shot.png]\ncrop 100 100 60 40\n')
    assert result.returncode != 0
    assert 'crop' in result.stderr


def test_the_spec_covers_every_shot_and_the_page_references_each_image():
    assert SPEC.is_file(), f'{SPEC} is missing'
    sections = [
        match.group(1)
        for line in SPEC.read_text(encoding='utf-8').splitlines()
        if (match := SECTION.match(line.strip()))
    ]
    assert sections == list(SHOTS), f'{SPEC} names {sections}'
    page = (ROOT / 'docs' / 'tutorial.md').read_text(encoding='utf-8')
    for name in SHOTS:
        raw = ROOT / 'docs' / 'images' / 'tutorial' / 'raw' / name
        assert raw.is_file(), f'raw capture {raw} is missing'
        made = ROOT / 'docs' / 'images' / 'tutorial' / name
        assert made.is_file(), f'annotated image {made} is missing'
        assert name in page, f'{name} is rendered but the page never references it'
