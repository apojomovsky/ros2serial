# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Render coverage badges from the gate's own figures.

Reads the gate's head reports (the gcovr summaries for the core, the
bridge and the C++ layer, the coverage.py JSON report for the generator),
writes one
machine-readable JSON file with the line and branch figure of each
package, and renders one whole-project SVG badge plus one detail page
from it. The badge figure is the line-weighted total over the four
packages, and its colour follows the gate floors, never the figure alone.
The per-package SVGs stay as legacy files for one release. The standard
library only: the badges are plain SVG text, so no renderer enters
ci/versions.env. A run that cannot read a report fails without writing
anything, so it never publishes a half-filled directory over the last
good badges. A figure older than the set age carries its measurement
date in the badge text.
"""

import argparse
import json
import math
import sys
from datetime import datetime
from datetime import timezone
from pathlib import Path
from xml.sax.saxutils import escape

import coverage_gate

COMPONENTS = ('core', 'bridge', 'gen', 'cpp')
FORMAT_VERSION = 2
JSON_NAME = 'coverage.json'
SVG_NAME = 'coverage.svg'
HTML_NAME = 'coverage.html'
SVG_NAMES = {
    'core': 'coverage-core.svg',
    'bridge': 'coverage-bridge.svg',
    'gen': 'coverage-gen.svg',
    'cpp': 'coverage-cpp.svg',
}
STATUS_COLORS = {'green': '#4c1', 'amber': '#dfb317', 'red': '#e05d44'}
DEFAULT_MAX_AGE_DAYS = 30


class BadgeError(Exception):
    """A report the badges cannot be drawn from."""


def _parse_moment(text: str) -> datetime:
    try:
        moment = datetime.fromisoformat(text.replace('Z', '+00:00'))
    except ValueError as exc:
        raise BadgeError(f'coverage badges: bad timestamp {text!r}') from exc
    if moment.tzinfo is None:
        moment = moment.replace(tzinfo=timezone.utc)
    return moment


def collect(
    core_path: str, bridge_path: str, gen_path: str, cpp_path: str, measured_at: str
) -> dict:
    """Read the gate's head reports; the figures dict, stamped, with the total."""
    _parse_moment(measured_at)
    try:
        totals = {
            'core': coverage_gate.read_totals('core', core_path),
            'bridge': coverage_gate.read_totals('bridge', bridge_path),
            'gen': coverage_gate.read_totals('gen', gen_path),
            'cpp': coverage_gate.read_totals('cpp', cpp_path),
        }
    except (OSError, ValueError, KeyError) as exc:
        raise BadgeError(f'coverage badges: cannot read a gate report: {exc}') from exc
    packages = {}
    for component in COMPONENTS:
        figure = totals[component]
        if figure.lines == 0 and figure.branches == 0:
            raise BadgeError(f'coverage badges: {component} measured no lines')
        packages[component] = {
            'line': round(figure.line, 2),
            'branch': round(figure.branch, 2),
        }
    # The gate reports full-precision floats, so multiplying back out and
    # rounding recovers the integer covered counts exactly.
    covered = sum(round(figure.line * figure.lines / 100) for figure in totals.values())
    measured = sum(figure.lines for figure in totals.values())
    if measured == 0:
        raise BadgeError('coverage badges: measured no lines')
    # A true total can sit exactly on a whole percent while the float sits
    # just below it, so the epsilon keeps the floor from slipping by one.
    total = math.floor(100.0 * covered / measured + 1e-9)
    return {
        'version': FORMAT_VERSION,
        'measured_at': measured_at,
        'total': total,
        'packages': packages,
    }


def check_figures(figures: dict) -> tuple:
    """Validate a figures dict; the packages, the total and the moment, or raise."""
    if not isinstance(figures, dict):
        raise BadgeError('coverage badges: figures must be a mapping')
    if figures.get('version') != FORMAT_VERSION:
        raise BadgeError('coverage badges: unknown figures version')
    if set(figures.get('packages', {})) != set(COMPONENTS):
        raise BadgeError('coverage badges: figures must hold core, bridge, gen and cpp')
    for component in COMPONENTS:
        entry = figures['packages'][component]
        for key in ('line', 'branch'):
            value = entry.get(key) if isinstance(entry, dict) else None
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise BadgeError(f'coverage badges: {component} {key} is not a number')
            if not 0 <= value <= 100:
                raise BadgeError(f'coverage badges: {component} {key} is outside 0 to 100')
    total = figures.get('total')
    if isinstance(total, bool) or not isinstance(total, int):
        raise BadgeError('coverage badges: total is not a whole percent')
    if not 0 <= total <= 100:
        raise BadgeError('coverage badges: total is outside 0 to 100')
    return figures['packages'], _parse_moment(figures['measured_at']), total


def badge_status(packages: dict) -> str:
    """Name the gate colour for the whole-project badge from the gate floors."""
    near = False
    for component in COMPONENTS:
        line_floor, branch_floor = coverage_gate.FLOORS[component]
        for figure, floor in (
            (packages[component]['line'], line_floor),
            (packages[component]['branch'], branch_floor),
        ):
            if figure < floor:
                return 'red'
            if figure - floor < 5:
                near = True
    return 'amber' if near else 'green'


def _color(line: float) -> str:
    if line >= 95:
        return '#4c1'
    if line >= 90:
        return '#97ca00'
    if line >= 80:
        return '#dfb317'
    if line >= 70:
        return '#fe7d37'
    return '#e05d44'


def _segment(text: str) -> int:
    return 6 * len(text) + 10


def badge_svg(
    component: str, line: float, measured: datetime, now: datetime, max_age_days: int
) -> str:
    """One flat badge: the label names the measure, the value is the line figure."""
    label = f'{component} line coverage'
    message = f'{line:.2f}%'
    if (now - measured).days > max_age_days:
        message = f'{message} {measured.date().isoformat()}'
    label_width = _segment(label)
    value_width = _segment(message)
    width = label_width + value_width
    label_text = escape(label)
    message_text = escape(message)
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="20"'
        f' role="img" aria-label="{label_text}: {message_text}">\n'
        f'<title>{label_text}: {message_text}</title>\n'
        f'<rect width="{label_width}" height="20" fill="#555"/>\n'
        f'<rect x="{label_width}" width="{value_width}" height="20" fill="{_color(line)}"/>\n'
        f'<text x="{label_width // 2}" y="14" fill="#fff"'
        ' font-family="Verdana,DejaVu Sans,sans-serif" font-size="11"'
        f' text-anchor="middle">{label_text}</text>\n'
        f'<text x="{label_width + value_width // 2}" y="14" fill="#fff"'
        ' font-family="Verdana,DejaVu Sans,sans-serif" font-size="11"'
        f' text-anchor="middle">{message_text}</text>\n'
        '</svg>\n'
    )


def total_badge_svg(
    total: int, status: str, measured: datetime, now: datetime, max_age_days: int
) -> str:
    """One flat badge: the label is the project, the value is the total."""
    label = 'coverage'
    message = f'{total}%'
    if (now - measured).days > max_age_days:
        message = f'{message} {measured.date().isoformat()}'
    label_width = _segment(label)
    value_width = _segment(message)
    width = label_width + value_width
    label_text = escape(label)
    message_text = escape(message)
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="20"'
        f' role="img" aria-label="{label_text}: {message_text}">\n'
        f'<title>{label_text}: {message_text}</title>\n'
        f'<rect width="{label_width}" height="20" fill="#555"/>\n'
        f'<rect x="{label_width}" width="{value_width}" height="20"'
        f' fill="{STATUS_COLORS[status]}"/>\n'
        f'<text x="{label_width // 2}" y="14" fill="#fff"'
        ' font-family="Verdana,DejaVu Sans,sans-serif" font-size="11"'
        f' text-anchor="middle">{label_text}</text>\n'
        f'<text x="{label_width + value_width // 2}" y="14" fill="#fff"'
        ' font-family="Verdana,DejaVu Sans,sans-serif" font-size="11"'
        f' text-anchor="middle">{message_text}</text>\n'
        '</svg>\n'
    )


def detail_html(figures: dict) -> str:
    """One small page naming every component figure, floor and the date."""
    packages, measured, total = check_figures(figures)
    rows = []
    for component in COMPONENTS:
        line_floor, branch_floor = coverage_gate.FLOORS[component]
        entry = packages[component]
        rows.append(
            f'<tr><td>{escape(component)}</td><td>{entry["line"]}%</td>'
            f'<td>{entry["branch"]}%</td><td>{line_floor:g}%</td>'
            f'<td>{branch_floor:g}%</td></tr>'
        )
    day = measured.date().isoformat()
    return (
        '<!DOCTYPE html>\n<html lang="en">\n<head>'
        '<meta charset="utf-8">\n<title>ros2serial coverage</title>\n</head>\n<body>\n'
        '<h1>ros2serial coverage</h1>\n'
        f'<p>Line-weighted total across core, bridge, gen and cpp: {total}%, '
        f'measured {day}, gate {badge_status(packages)}.</p>\n'
        '<table>\n<thead><tr><th>component</th><th>line</th><th>branch</th>'
        '<th>line floor</th><th>branch floor</th></tr></thead>\n<tbody>\n'
        + '\n'.join(rows)
        + '\n</tbody>\n</table>\n'
        '<p>Machine-readable figures: '
        f'<a href="{JSON_NAME}">{JSON_NAME}</a>.</p>\n'
        '</body>\n</html>\n'
    )


def render(figures: dict, out_dir, now: str, max_age_days: int = DEFAULT_MAX_AGE_DAYS) -> None:
    """Validate the figures, then write the badge, the page and the legacy SVGs."""
    packages, measured, total = check_figures(figures)
    moment = _parse_moment(now)
    svgs = {
        component: badge_svg(
            component, packages[component]['line'], measured, moment, max_age_days
        )
        for component in COMPONENTS
    }
    single = total_badge_svg(total, badge_status(packages), measured, moment, max_age_days)
    target = Path(out_dir)
    target.mkdir(parents=True, exist_ok=True)
    for component in COMPONENTS:
        (target / SVG_NAMES[component]).write_text(svgs[component], encoding='utf-8')
    (target / SVG_NAME).write_text(single, encoding='utf-8')
    (target / HTML_NAME).write_text(detail_html(figures), encoding='utf-8')


def publish(
    core_path: str,
    bridge_path: str,
    gen_path: str,
    cpp_path: str,
    out_dir: str,
    measured_at: str,
    now: str | None = None,
    max_age_days: int = DEFAULT_MAX_AGE_DAYS,
) -> dict:
    """Collect the gate's figures, then write the JSON file beside the badge."""
    figures = collect(core_path, bridge_path, gen_path, cpp_path, measured_at)
    check_figures(figures)
    target = Path(out_dir)
    target.mkdir(parents=True, exist_ok=True)
    (target / JSON_NAME).write_text(json.dumps(figures, indent=2) + '\n', encoding='utf-8')
    render(figures, target, now or measured_at, max_age_days)
    return figures


def main(argv: list | None = None) -> int:
    """Draw the badges from the gate's head reports into the output directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--core', required=True, help='gcovr summary JSON for the core')
    parser.add_argument('--bridge', required=True, help='gcovr summary JSON for the bridge')
    parser.add_argument('--gen', required=True, help='coverage.py JSON report for the generator')
    parser.add_argument('--cpp', required=True, help='gcovr summary JSON for the C++ layer')
    parser.add_argument(
        '--out-dir', required=True, help='directory for coverage.json, the SVGs and the page'
    )
    parser.add_argument('--measured-at', default=None, help='measurement timestamp, UTC ISO')
    parser.add_argument(
        '--max-age-days',
        type=int,
        default=DEFAULT_MAX_AGE_DAYS,
        help='days before the badge carries its measurement date',
    )
    args = parser.parse_args(argv)
    measured_at = args.measured_at or datetime.now(timezone.utc).isoformat()
    try:
        publish(
            args.core,
            args.bridge,
            args.gen,
            args.cpp,
            args.out_dir,
            measured_at,
            max_age_days=args.max_age_days,
        )
    except BadgeError as exc:
        print(str(exc), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
