# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The coverage badges come from the gate's own figures, never by hand.

The renderer turns the gate's head reports into one machine-readable JSON
file, one whole-project badge and one detail page, plus one legacy SVG
badge per package. A run that cannot read a report publishes nothing, and
a figure older than the set age carries its measurement date in the badge
text.
"""

import json
from pathlib import Path

import coverage_badges
import pytest


def write_gcovr_summary(path, covered, total, branch_covered, branch_total):
    path.write_text(
        json.dumps(
            {
                'line_covered': covered,
                'line_total': total,
                'branch_covered': branch_covered,
                'branch_total': branch_total,
            }
        )
    )
    return str(path)


def write_coveragepy(path, covered, total, branch_covered, branch_total):
    path.write_text(
        json.dumps(
            {
                'meta': {'format': 3},
                'files': {},
                'totals': {
                    'covered_lines': covered,
                    'num_statements': total,
                    'covered_branches': branch_covered,
                    'num_branches': branch_total,
                },
            }
        )
    )
    return str(path)


def make_reports(root):
    core = write_gcovr_summary(root / 'core.json', 9625, 10000, 901, 1000)
    bridge = write_gcovr_summary(root / 'bridge.json', 2710, 3000, 640, 800)
    gen = write_coveragepy(root / 'gen.json', 1920, 2000, 450, 500)
    cpp = write_gcovr_summary(root / 'cpp.json', 920, 1000, 680, 800)
    return core, bridge, gen, cpp


def test_collect_reads_each_package_from_the_gate_reports(tmp_path):
    core, bridge, gen, cpp = make_reports(tmp_path)
    figures = coverage_badges.collect(core, bridge, gen, cpp, '2026-12-01T00:00:00+00:00')
    assert figures == {
        'version': 2,
        'measured_at': '2026-12-01T00:00:00+00:00',
        'total': 94,
        'packages': {
            'core': {'line': 96.25, 'branch': 90.1},
            'bridge': {'line': 90.33, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }


def test_render_writes_the_pinned_svg(tmp_path):
    figures = {
        'version': 2,
        'total': 94,
        'measured_at': '2026-12-01T00:00:00+00:00',
        'packages': {
            'core': {'line': 96.25, 'branch': 90.1},
            'bridge': {'line': 90.33, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }
    coverage_badges.render(figures, tmp_path, '2026-12-02T00:00:00+00:00')
    assert (tmp_path / 'coverage.svg').is_file()
    assert (tmp_path / 'coverage.html').is_file()
    assert (tmp_path / 'coverage-core.svg').read_text() == (
        '<svg xmlns="http://www.w3.org/2000/svg" width="164" height="20"'
        ' role="img" aria-label="core line coverage: 96.25%">\n'
        '<title>core line coverage: 96.25%</title>\n'
        '<rect width="118" height="20" fill="#555"/>\n'
        '<rect x="118" width="46" height="20" fill="#4c1"/>\n'
        '<text x="59" y="14" fill="#fff"'
        ' font-family="Verdana,DejaVu Sans,sans-serif" font-size="11"'
        ' text-anchor="middle">core line coverage</text>\n'
        '<text x="141" y="14" fill="#fff"'
        ' font-family="Verdana,DejaVu Sans,sans-serif" font-size="11"'
        ' text-anchor="middle">96.25%</text>\n'
        '</svg>\n'
    )


def test_render_names_what_each_badge_measures(tmp_path):
    figures = {
        'version': 2,
        'total': 94,
        'measured_at': '2026-12-01T00:00:00+00:00',
        'packages': {
            'core': {'line': 96.25, 'branch': 90.1},
            'bridge': {'line': 90.33, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }
    coverage_badges.render(figures, tmp_path, '2026-12-02T00:00:00+00:00')
    names = {'core', 'bridge', 'gen', 'cpp'}
    assert names == {
        path.name.removeprefix('coverage-').removesuffix('.svg')
        for path in tmp_path.glob('coverage-*.svg')
    }
    for component in names:
        svg = (tmp_path / f'coverage-{component}.svg').read_text()
        assert f'{component} line coverage' in svg


def test_missing_report_publishes_nothing(tmp_path):
    out = tmp_path / 'site'
    with pytest.raises(coverage_badges.BadgeError):
        coverage_badges.collect(
            str(tmp_path / 'gone.json'), 'b', 'c', 'd', '2026-12-01T00:00:00+00:00'
        )
    assert not out.exists()
    assert list(tmp_path.glob('coverage*')) == []


def test_malformed_report_publishes_nothing(tmp_path):
    core, bridge, gen, cpp = make_reports(tmp_path)
    Path(core).write_text('{"line_covered": 3}')
    out = tmp_path / 'site'
    with pytest.raises(coverage_badges.BadgeError):
        coverage_badges.publish(core, bridge, gen, cpp, str(out), '2026-12-01T00:00:00+00:00')
    assert list(out.glob('*')) == [] if out.exists() else True
    assert (tmp_path / 'coverage.json').exists() is False


def test_render_refuses_a_figure_outside_zero_to_one_hundred(tmp_path):
    figures = {
        'version': 2,
        'measured_at': '2026-12-01T00:00:00+00:00',
        'total': 94,
        'packages': {
            'core': {'line': 101.0, 'branch': 90.0},
            'bridge': {'line': 90.0, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }
    with pytest.raises(coverage_badges.BadgeError):
        coverage_badges.render(figures, tmp_path, '2026-12-02T00:00:00+00:00')
    assert list(tmp_path.glob('coverage-*.svg')) == []


def test_old_figure_carries_its_measurement_date(tmp_path):
    figures = {
        'version': 2,
        'measured_at': '2026-10-01T00:00:00+00:00',
        'total': 94,
        'packages': {
            'core': {'line': 96.25, 'branch': 90.1},
            'bridge': {'line': 90.33, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }
    coverage_badges.render(figures, tmp_path, '2026-11-15T00:00:00+00:00', max_age_days=30)
    svg = (tmp_path / 'coverage-core.svg').read_text()
    assert '96.25% 2026-10-01' in svg


def test_fresh_figure_carries_no_date(tmp_path):
    figures = {
        'version': 2,
        'total': 94,
        'measured_at': '2026-12-01T00:00:00+00:00',
        'packages': {
            'core': {'line': 96.25, 'branch': 90.1},
            'bridge': {'line': 90.33, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }
    coverage_badges.render(figures, tmp_path, '2026-12-02T00:00:00+00:00', max_age_days=30)
    assert '2026-12-01' not in (tmp_path / 'coverage-core.svg').read_text()


def test_publish_writes_the_json_beside_the_badges(tmp_path):
    core, bridge, gen, cpp = make_reports(tmp_path)
    out = tmp_path / 'site' / 'coverage'
    coverage_badges.publish(core, bridge, gen, cpp, str(out), '2026-12-01T00:00:00+00:00')
    payload = json.loads((out / 'coverage.json').read_text())
    assert payload['packages']['gen'] == {'line': 96.0, 'branch': 90.0}
    assert payload['packages']['cpp'] == {'line': 92.0, 'branch': 85.0}
    assert (out / 'coverage-bridge.svg').is_file()
    assert (out / 'coverage-gen.svg').is_file()
    assert (out / 'coverage-cpp.svg').is_file()


def single_figures(**overrides):
    figures = {
        'version': 2,
        'measured_at': '2026-12-01T00:00:00+00:00',
        'total': 94,
        'packages': {
            'core': {'line': 96.25, 'branch': 90.1},
            'bridge': {'line': 90.33, 'branch': 80.0},
            'gen': {'line': 96.0, 'branch': 90.0},
            'cpp': {'line': 92.0, 'branch': 85.0},
        },
    }
    for component, entry in overrides.items():
        figures['packages'][component] = entry
    return figures


def test_collect_computes_the_line_weighted_total(tmp_path):
    core, bridge, gen, cpp = make_reports(tmp_path)
    figures = coverage_badges.collect(core, bridge, gen, cpp, '2026-12-01T00:00:00+00:00')
    assert figures['total'] == 94


def test_total_badge_is_green_when_every_component_clears_its_floor(tmp_path):
    core = write_gcovr_summary(tmp_path / 'core.json', 10000, 10000, 1000, 1000)
    bridge = write_gcovr_summary(tmp_path / 'bridge.json', 3000, 3000, 800, 800)
    gen = write_coveragepy(tmp_path / 'gen.json', 2000, 2000, 500, 500)
    cpp = write_gcovr_summary(tmp_path / 'cpp.json', 1000, 1000, 800, 800)
    figures = coverage_badges.collect(core, bridge, gen, cpp, '2026-12-01T00:00:00+00:00')
    assert figures['total'] == 100
    coverage_badges.render(figures, tmp_path, '2026-12-02T00:00:00+00:00')
    svg = (tmp_path / 'coverage.svg').read_text()
    assert 'aria-label="coverage: 100%"' in svg
    assert 'fill="#4c1"' in svg


def test_total_badge_is_amber_when_a_component_sits_near_its_floor(tmp_path):
    coverage_badges.render(single_figures(), tmp_path, '2026-12-02T00:00:00+00:00')
    svg = (tmp_path / 'coverage.svg').read_text()
    assert 'aria-label="coverage: 94%"' in svg
    assert 'fill="#dfb317"' in svg


def test_total_badge_is_red_when_a_component_misses_its_floor(tmp_path):
    figures = single_figures(core={'line': 94.0, 'branch': 90.1})
    figures['total'] = 93
    coverage_badges.render(figures, tmp_path, '2026-12-02T00:00:00+00:00')
    svg = (tmp_path / 'coverage.svg').read_text()
    assert 'aria-label="coverage: 93%"' in svg
    assert 'fill="#e05d44"' in svg


def test_old_total_badge_carries_its_measurement_date(tmp_path):
    figures = single_figures()
    figures['measured_at'] = '2026-10-01T00:00:00+00:00'
    coverage_badges.render(figures, tmp_path, '2026-11-15T00:00:00+00:00', max_age_days=30)
    assert '94% 2026-10-01' in (tmp_path / 'coverage.svg').read_text()


def test_fresh_total_badge_carries_no_date(tmp_path):
    coverage_badges.render(
        single_figures(), tmp_path, '2026-12-02T00:00:00+00:00', max_age_days=30
    )
    assert '2026-12-01' not in (tmp_path / 'coverage.svg').read_text()


def test_detail_page_lists_every_component_with_figures_floors_and_date(tmp_path):
    coverage_badges.render(single_figures(), tmp_path, '2026-12-02T00:00:00+00:00')
    page = (tmp_path / 'coverage.html').read_text()
    for component in ('core', 'bridge', 'gen', 'cpp'):
        assert component in page
    for figure in ('96.25%', '90.33%', '96.0%', '92.0%', '90.1%', '80.0%'):
        assert figure in page
    for floor in ('95%', '90%', '80%', '85%'):
        assert floor in page
    assert '2026-12-01' in page


def test_publish_writes_the_single_badge_and_the_detail_page(tmp_path):
    core, bridge, gen, cpp = make_reports(tmp_path)
    out = tmp_path / 'site' / 'coverage'
    figures = coverage_badges.publish(
        core, bridge, gen, cpp, str(out), '2026-12-01T00:00:00+00:00'
    )
    assert figures['total'] == 94
    assert json.loads((out / 'coverage.json').read_text())['total'] == 94
    assert 'aria-label="coverage: 94%"' in (out / 'coverage.svg').read_text()
    assert 'core' in (out / 'coverage.html').read_text()


def test_unreadable_report_writes_no_single_badge_files(tmp_path):
    core, bridge, gen, cpp = make_reports(tmp_path)
    Path(core).write_text('{"line_covered": 3}')
    out = tmp_path / 'site'
    with pytest.raises(coverage_badges.BadgeError):
        coverage_badges.publish(core, bridge, gen, cpp, str(out), '2026-12-01T00:00:00+00:00')
    assert (out / 'coverage.json').exists() is False
    assert (out / 'coverage.svg').exists() is False
    assert (out / 'coverage.html').exists() is False
