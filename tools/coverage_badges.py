# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Render coverage badges from the gate's own figures.

Reads the gate's head reports (the gcovr summaries for the core, the
bridge and the C++ layer, the coverage.py JSON report for the generator),
writes one
machine-readable JSON file with the line and branch figure of each
package, and renders one SVG badge per package from it. The standard
library only: the badges are plain SVG text, so no renderer enters
ci/versions.env. A run that cannot read a report fails without writing
anything, so it never publishes a half-filled directory over the last
good badges. A figure older than the set age carries its measurement
date in the badge text.
"""

import argparse
import json
import sys
from datetime import datetime
from datetime import timezone
from pathlib import Path
from xml.sax.saxutils import escape

import coverage_gate

COMPONENTS = ('core', 'bridge', 'gen', 'cpp')
FORMAT_VERSION = 1
JSON_NAME = 'coverage.json'
SVG_NAMES = {
    'core': 'coverage-core.svg',
    'bridge': 'coverage-bridge.svg',
    'gen': 'coverage-gen.svg',
    'cpp': 'coverage-cpp.svg',
}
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
    """Read the gate's head reports; the figures dict, stamped."""
    _parse_moment(measured_at)
    try:
        figures = {
            'core': coverage_gate.read_totals('core', core_path),
            'bridge': coverage_gate.read_totals('bridge', bridge_path),
            'gen': coverage_gate.read_totals('gen', gen_path),
            'cpp': coverage_gate.read_totals('cpp', cpp_path),
        }
    except (OSError, ValueError, KeyError) as exc:
        raise BadgeError(f'coverage badges: cannot read a gate report: {exc}') from exc
    packages = {}
    for component in COMPONENTS:
        figure = figures[component]
        if figure.lines == 0 and figure.branches == 0:
            raise BadgeError(f'coverage badges: {component} measured no lines')
        packages[component] = {
            'line': round(figure.line, 2),
            'branch': round(figure.branch, 2),
        }
    return {'version': FORMAT_VERSION, 'measured_at': measured_at, 'packages': packages}


def check_figures(figures: dict) -> tuple:
    """Validate a figures dict; the packages and the moment, or raise."""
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
    return figures['packages'], _parse_moment(figures['measured_at'])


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


def render(figures: dict, out_dir, now: str, max_age_days: int = DEFAULT_MAX_AGE_DAYS) -> None:
    """Validate the figures, then write one SVG badge per package."""
    packages, measured = check_figures(figures)
    moment = _parse_moment(now)
    svgs = {
        component: badge_svg(
            component, packages[component]['line'], measured, moment, max_age_days
        )
        for component in COMPONENTS
    }
    target = Path(out_dir)
    target.mkdir(parents=True, exist_ok=True)
    for component in COMPONENTS:
        (target / SVG_NAMES[component]).write_text(svgs[component], encoding='utf-8')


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
    """Collect the gate's figures, then write the JSON file beside the badges."""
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
        '--out-dir', required=True, help='directory for coverage.json and the SVGs'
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
