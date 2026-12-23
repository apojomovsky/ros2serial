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

# All eight shots landed from real captures; the spec, the raws, and the
# page cover every one.
SHOTS = (
    '01-zip-menu.png',
    '02-library-listed.png',
    '03-sketch-open.png',
    '04-board-menu.png',
    '05-port-menu.png',
    '06-upload-done.png',
    '07-topic-list.png',
    '08-host-node-led.png',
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


# Callout layout geometry: the redrawn style draws each callout as a filled
# disc holding a white number plus a white-on-dark plate carrying the label.
# These checks pin the geometry the render must keep: every rectangle matches
# the element bounds read from the raw captures, and every plate computed
# from the spec with the script's own font metrics stays inside its raw
# image without covering a rectangle or another plate.
STYLE_NAMES = ('FONT', 'TEXT_SIZE', 'NUM_SIZE', 'DISC_R', 'PLATE_GAP', 'PAD_X', 'PAD_Y')

# Element bounds read from the raw captures (stored pixels, 1280x860 for
# the IDE shots and 1114x689 for the terminal shots) with PIL: (x, y, w,
# h) per rectangle, in spec order per shot.
EXPECTED_RECTS = {
    '01-zip-menu.png': [(340, 325, 294, 30)],
    '02-library-listed.png': [(340, 410, 305, 24), (65, 673, 149, 23)],
    '03-sketch-open.png': [(44, 64, 94, 38)],
    '04-board-menu.png': [(121, 30, 237, 37)],
    '05-port-menu.png': [(475, 363, 400, 24)],
    '06-upload-done.png': [(983, 839, 257, 20)],
    '07-topic-list.png': [(0, 55, 62, 15), (0, 99, 42, 15)],
    '08-host-node-led.png': [(0, 183, 113, 19)],
}

RECT_TOLERANCE_PX = 8


# Text lines a plate must not cover, read once from the raw captures in
# stored pixels, the same space the rects use: (x, y, w, h) per line.
# Terminal lines are tight glyph bounds, so a plate may still sit to the
# right of a short line. The 03 code box starts where the code glyphs in
# the plate's reach begin, past a gutter mark left of the plate.
EXPECTED_TEXTS = {
    '01-zip-menu.png': [(396, 335, 118, 15), (397, 288, 183, 13)],
    '02-library-listed.png': [(397, 384, 139, 11), (397, 416, 64, 11), (60, 674, 160, 18)],
    '03-sketch-open.png': [(44, 64, 96, 38), (118, 102, 402, 28)],
    '04-board-menu.png': [(124, 33, 232, 30), (119, 103, 441, 27)],
    '05-port-menu.png': [(529, 367, 320, 15), (555, 399, 89, 13)],
    '06-upload-done.png': [(983, 839, 258, 21)],
    '07-topic-list.png': [
        (9, 8, 274, 11),
        (2, 31, 168, 16),
        (3, 55, 57, 12),
        (2, 76, 118, 16),
        (3, 97, 36, 14),
        (2, 121, 168, 15),
        (3, 143, 67, 12),
    ],
    '08-host-node-led.png': [
        (9, 8, 274, 11),
        (2, 31, 168, 16),
        (3, 55, 57, 12),
        (2, 76, 118, 16),
        (3, 97, 36, 14),
        (2, 121, 168, 15),
        (3, 143, 67, 12),
        (2, 163, 468, 17),
        (2, 185, 108, 14),
        (4, 215, 24, 2),
        (1, 226, 10, 22),
    ],
}


def read_style():
    """Read the render constants the script draws with."""
    found = {}
    for line in SCRIPT.read_text(encoding='utf-8').splitlines():
        for name in STYLE_NAMES:
            if line.startswith(name + '='):
                found[name] = line.split('=', 1)[1].strip().strip('"')
    missing = [name for name in STYLE_NAMES if name not in found]
    assert not missing, f'{SCRIPT} must define {missing}'
    return found


def parse_spec():
    """Parse the annotations spec into rects, arrows and callouts per shot."""
    shots = {}
    shot = None
    for line in SPEC.read_text(encoding='utf-8').splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        if line.startswith('['):
            shot = line.strip()[1:-1]
            shots[shot] = {'rects': [], 'arrows': [], 'callouts': []}
        elif line.startswith('rect '):
            _, x, y, w, h = line.split()
            shots[shot]['rects'].append((int(x), int(y), int(w), int(h)))
        elif line.startswith('arrow '):
            _, x1, y1, x2, y2 = line.split()
            shots[shot]['arrows'].append((int(x1), int(y1), int(x2), int(y2)))
        elif line.startswith('callout '):
            _, num, x, y, *words = line.split()
            shots[shot]['callouts'].append((int(num), int(x), int(y), ' '.join(words)))
    return shots


def label_size(text, style):
    """Measure one label with the script's font and size."""
    result = subprocess.run(
        [
            'convert',
            '-font',
            style['FONT'],
            '-pointsize',
            style['TEXT_SIZE'],
            f'label:{text}',
            '-format',
            '%w %h',
            'info:',
        ],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stderr
    width, height = result.stdout.strip().split()
    return int(width), int(height)


def plate_box(disc_x, disc_y, text, style):
    """Compute the plate box the script draws for one callout label."""
    text_w, text_h = label_size(text, style)
    pad_x = int(style['PAD_X'])
    pad_y = int(style['PAD_Y'])
    width = text_w + 2 * pad_x
    height = text_h + 2 * pad_y
    x0 = disc_x + int(style['DISC_R']) + int(style['PLATE_GAP'])
    y0 = disc_y - height // 2
    return (x0, y0, x0 + width, y0 + height)


def boxes_overlap(first, second):
    """Report whether two (x0, y0, x1, y1) boxes share any pixel."""
    return (
        first[0] < second[2]
        and second[0] < first[2]
        and first[1] < second[3]
        and second[1] < first[3]
    )


def disc_overlaps_rect(disc_x, disc_y, radius, rect):
    """Report whether a disc at (disc_x, disc_y) touches a rect box."""
    x, y, w, h = rect
    nearest_x = min(max(disc_x, x), x + w)
    nearest_y = min(max(disc_y, y), y + h)
    return (disc_x - nearest_x) ** 2 + (disc_y - nearest_y) ** 2 < radius**2


@needs_convert
def test_callout_layout_matches_the_measured_geometry():  # noqa: C901
    style = read_style()
    disc_r = int(style['DISC_R'])
    shots = parse_spec()
    for name in SHOTS:
        raw = ROOT / 'docs' / 'images' / 'tutorial' / 'raw' / name
        probed = subprocess.run(
            ['identify', '-format', '%w %h', str(raw)],
            capture_output=True,
            text=True,
        )
        width, height = (int(part) for part in probed.stdout.strip().split())
        ops = shots[name]
        expected = EXPECTED_RECTS[name]
        assert len(ops['rects']) == len(expected), f'{name} names {ops["rects"]}'
        for got, want in zip(ops['rects'], expected, strict=True):
            for got_edge, want_edge in zip(got, want, strict=True):
                assert abs(got_edge - want_edge) <= RECT_TOLERANCE_PX, (
                    f'{name} rect {got} drifts from measured {want}'
                )
        for x, y, w, h in ops['rects']:
            assert 0 <= x and 0 <= y and x + w <= width and y + h <= height, (
                f'{name} rect {(x, y, w, h)} leaves the raw capture'
            )
        for x1, y1, x2, y2 in ops['arrows']:
            assert 0 <= x1 < width and 0 <= y1 < height, (
                f'{name} arrow starts outside the raw capture'
            )
            assert 0 <= x2 < width and 0 <= y2 < height, (
                f'{name} arrow ends outside the raw capture'
            )
        plates = []
        for _, disc_x, disc_y, text in ops['callouts']:
            assert disc_r <= disc_x < width - disc_r, (
                f'{name} disc {disc_x} leaves the raw capture'
            )
            assert disc_r <= disc_y < height - disc_r, (
                f'{name} disc {disc_y} leaves the raw capture'
            )
            for x, y, w, h in ops['rects']:
                assert not disc_overlaps_rect(disc_x, disc_y, disc_r, (x, y, w, h)), (
                    f'{name} disc {(disc_x, disc_y)} covers rect {(x, y, w, h)}'
                )
            plate = plate_box(disc_x, disc_y, text, style)
            assert 0 <= plate[0] and 0 <= plate[1], f'{name} plate {plate} leaves the raw capture'
            assert plate[2] <= width and plate[3] <= height, (
                f'{name} plate {plate} leaves the raw capture'
            )
            plates.append(plate)
        for first, second in zip(plates, plates[1:], strict=False):
            assert not boxes_overlap(first, second), f'{name} plates {first} and {second} overlap'
        for plate in plates:
            for x, y, w, h in ops['rects']:
                assert not boxes_overlap(plate, (x, y, x + w, y + h)), (
                    f'{name} plate {plate} covers rect {(x, y, w, h)}'
                )
        for x, y, w, h in EXPECTED_TEXTS[name]:
            assert 0 <= x and 0 <= y and x + w <= width and y + h <= height, (
                f'{name} text {(x, y, w, h)} leaves the raw capture'
            )
        for plate in plates:
            for x, y, w, h in EXPECTED_TEXTS[name]:
                assert not boxes_overlap(plate, (x, y, x + w, y + h)), (
                    f'{name} plate {plate} covers text {(x, y, w, h)}'
                )


def test_06_caption_claims_only_the_visible_state():
    # The raw 06 capture shows no output panel, so its callout must not
    # claim an upload finished; the board selection is what the shot shows.
    shots = parse_spec()
    for _, _, _, text in shots['06-upload-done.png']['callouts']:
        assert 'done' not in text.lower(), f'06 claims {text}'
        assert 'upload' not in text.lower(), f'06 claims {text}'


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
