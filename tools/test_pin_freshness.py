# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The monthly freshness review names every stale or advisory-hit pin.

`tools/pin_freshness.py` compares each `ci/versions.env` pin against its
upstream source and the pinned Python packages against the OSV advisory
database, then files or updates one `needs-triage` issue. These tests pin
that contract with stubbed fetchers, so no test needs the network.
"""

import locale
import subprocess
from pathlib import Path

import pin_freshness
import pytest

ROOT = Path(__file__).resolve().parent.parent

PYPI_RUFF = 'https://pypi.org/pypi/ruff/json'
GITHUB_SHELLCHECK = 'https://api.github.com/repos/koalaman/shellcheck/releases/latest'
DOCKER_ROS_JAZZY = 'https://hub.docker.com/v2/repositories/library/ros/tags/jazzy-ros-base-noble'


def write_versions(tmp_path, text):
    versions = tmp_path / 'ci' / 'versions.env'
    versions.parent.mkdir(parents=True)
    versions.write_text(text, encoding='utf-8')
    return tmp_path


def test_later_assignments_win_and_comments_are_skipped(tmp_path):
    root = write_versions(tmp_path, '# a comment\nRUFF_VERSION=0.1.0\nRUFF_VERSION=0.2.0\n')
    assert pin_freshness.read_pins(root)['RUFF_VERSION'] == '0.2.0'


def test_versions_compare_across_schemes():
    assert pin_freshness.compare_versions('1.2.3', '1.2.3') == 0
    assert pin_freshness.compare_versions('v1.2.2', '1.2.3') == -1
    assert pin_freshness.compare_versions('15.2.0-1', '15.2.0-2') == -1
    assert pin_freshness.compare_versions('15.2.0-2', '15.2.0-1') == 1
    assert pin_freshness.compare_versions('3.12.1', '3.12.12') == -1
    assert (
        pin_freshness.compare_versions('esp-develop-9.2.2-20261109', 'esp-develop-9.2.2-20261201')
        == -1
    )


def test_every_pin_has_a_source_or_a_review_reason():
    pins = pin_freshness.read_pins(ROOT)
    uncovered = [
        pin
        for pin in pins
        if pin.endswith(('_VERSION', '_COMMIT', '_IMAGE'))
        and pin not in pin_freshness.SOURCES
        and pin not in pin_freshness.MANUAL
    ]
    assert not uncovered, 'pins the freshness review never looks at: ' + ', '.join(uncovered)
    for pin in list(pin_freshness.SOURCES) + list(pin_freshness.MANUAL):
        assert pin in pins, f'the review names a pin versions.env dropped: {pin}'


def stub_get(responses):
    def get(url, **kwargs):
        if url not in responses:
            raise pin_freshness.FetchError(f'no stub for {url}')
        response = responses[url]
        if isinstance(response, Exception):
            raise response
        return response

    return get


def test_a_newer_pypi_release_is_a_finding():
    get = stub_get({PYPI_RUFF: {'info': {'version': '0.18.0'}}})
    findings, unknown = pin_freshness.scan({'RUFF_VERSION': '0.17.1'}, get, lambda url: '')
    assert [finding.pin for finding in findings] == ['RUFF_VERSION']
    assert findings[0].latest == '0.18.0'
    assert not unknown


def test_a_matching_pin_is_quiet_and_a_dead_source_is_unknown():
    get = stub_get(
        {
            'https://pypi.org/pypi/ruff/json': {'info': {'version': '0.17.1'}},
            GITHUB_SHELLCHECK: pin_freshness.FetchError('down'),
        }
    )
    findings, unknown = pin_freshness.scan(
        {'RUFF_VERSION': '0.17.1', 'SHELLCHECK_VERSION': '0.12.0'}, get, lambda url: ''
    )
    assert not findings
    assert unknown == ['SHELLCHECK_VERSION']


def test_a_newer_github_tag_strips_its_v():
    get = stub_get(
        {
            'https://api.github.com/repos/koalaman/shellcheck/releases/latest': {
                'tag_name': 'v0.13.0'
            }
        }
    )
    findings, _ = pin_freshness.scan({'SHELLCHECK_VERSION': '0.12.0'}, get, lambda url: '')
    assert [(finding.pin, finding.latest) for finding in findings] == [
        ('SHELLCHECK_VERSION', '0.13.0')
    ]


def test_a_moved_image_digest_is_a_finding():
    get = stub_get(
        {
            DOCKER_ROS_JAZZY: {
                'digest': 'sha256:' + '1' * 64,
                'images': [{'digest': 'sha256:' + '2' * 64}],
            }
        }
    )
    pins = {'ROS_IMAGE': 'ros:jazzy-ros-base-noble@sha256:' + '0' * 64}
    findings, _ = pin_freshness.scan(pins, get, lambda url: '')
    assert [finding.pin for finding in findings] == ['ROS_IMAGE']


def test_a_series_pin_stays_out_of_the_automatic_scan():
    get = stub_get({})
    findings, unknown = pin_freshness.scan({'PYTHON_VERSION': '3.12'}, get, lambda url: '')
    assert not findings and not unknown
    assert 'PYTHON_VERSION' in pin_freshness.MANUAL


def test_the_github_getter_sends_the_token_only_to_github(monkeypatch):
    seen = {}

    def fake_get_json(url, token=None):
        seen[url] = token
        return {}

    monkeypatch.setattr(pin_freshness, '_get_json', fake_get_json)
    getter = pin_freshness.make_getter('secret')
    getter('https://api.github.com/repos/o/r/releases/latest')
    getter('https://pypi.org/pypi/ruff/json')
    assert seen == {
        'https://api.github.com/repos/o/r/releases/latest': 'secret',
        'https://pypi.org/pypi/ruff/json': None,
    }


def test_an_image_without_a_digest_is_unknown_not_stale():
    get = stub_get({})
    findings, unknown = pin_freshness.scan(
        {'ROS_IMAGE': 'ros:jazzy-ros-base'}, get, lambda url: ''
    )
    assert not findings
    assert unknown == ['ROS_IMAGE']


def test_a_missing_gh_cli_raises_instead_of_filing_a_duplicate():
    def run(argv):
        raise OSError('no gh on PATH')

    with pytest.raises(pin_freshness.FetchError):
        pin_freshness.open_issue_number('owner/repo', run)


def test_a_release_outside_the_fork_prefix_is_unknown_not_stale():
    get = stub_get(
        {'https://api.github.com/repos/espressif/qemu/releases/latest': {'tag_name': 'v10.2.0'}}
    )
    findings, unknown = pin_freshness.scan(
        {'ESP_QEMU_VERSION': 'esp-develop-9.2.2-20261109'}, get, lambda url: ''
    )
    assert not findings
    assert unknown == ['ESP_QEMU_VERSION']


def test_a_matching_digest_is_quiet():
    digest = 'sha256:' + '0' * 64
    get = stub_get(
        {
            DOCKER_ROS_JAZZY: {
                'digest': digest,
                'images': [{'digest': 'sha256:' + 'f' * 64}],
            }
        }
    )
    pins = {'ROS_IMAGE': 'ros:jazzy-ros-base-noble@' + digest}
    findings, unknown = pin_freshness.scan(pins, get, lambda url: '')
    assert not findings and not unknown


def test_osv_vulns_become_advisory_findings():
    def post(url, payload):
        assert url == 'https://api.osv.dev/v1/query'
        assert payload['package'] == {'name': 'pyyaml', 'ecosystem': 'PyPI'}
        return {'vulns': [{'id': 'GHSA-xxxx-yyyy', 'summary': 'bad parse'}]}

    hits = pin_freshness.scan_osv({'PYYAML_VERSION': '6.0.3'}, post)
    assert [(hit.pin, hit.advisory) for hit in hits] == [('PYYAML_VERSION', 'GHSA-xxxx-yyyy')]


def test_a_clean_osv_answer_is_quiet():
    hits = pin_freshness.scan_osv({'PYYAML_VERSION': '6.0.3'}, lambda url, payload: {})
    assert not hits


def test_a_malformed_osv_answer_fails_the_pin_loudly():
    with pytest.raises(pin_freshness.FetchError):
        pin_freshness.scan_osv({'PYYAML_VERSION': '6.0.3'}, lambda url, payload: [{'id': 'x'}])


def test_the_body_names_every_finding_and_the_unknown():
    findings = [pin_freshness.Finding('RUFF_VERSION', '0.17.1', '0.18.0', 'pypi:ruff')]
    advisories = [pin_freshness.Advisory('PYYAML_VERSION', '6.0.3', 'GHSA-xxxx-yyyy', 'bad parse')]
    body = pin_freshness.render_body(findings, advisories, ['SHELLCHECK_VERSION'], 'run-1')
    for token in (
        'RUFF_VERSION',
        '0.17.1',
        '0.18.0',
        'GHSA-xxxx-yyyy',
        'SHELLCHECK_VERSION',
        'run-1',
    ):
        assert token in body, f'the body misses {token}'


def test_alert_lines_name_package_severity_and_summary():
    alerts = [
        {
            'package': {'name': 'pyyaml'},
            'security_advisory': {'severity': 'high', 'summary': 'bad parse'},
            'html_url': 'https://example.test/alert',
        }
    ]
    assert pin_freshness.alert_lines(alerts) == [
        '- pyyaml: high bad parse (https://example.test/alert)'
    ]


def test_fetch_alerts_returns_none_when_the_api_refuses():
    def fail(argv):
        raise RuntimeError('403')

    assert pin_freshness.fetch_alerts('owner/repo', fail) is None


def test_fetch_alerts_rejects_a_non_list_answer():
    assert pin_freshness.fetch_alerts('owner/repo', lambda argv: '{"message": "no"}') is None


UNREACHABLE_NOTE = 'The Dependabot alerts API could not be reached, so open alerts are unknown.'


def test_unreachable_alerts_api_says_so_in_one_line():
    body = pin_freshness.render_body([], [], [], 'run-1', None)
    assert body.count(UNREACHABLE_NOTE) == 1
    note_line = next(line for line in body.splitlines() if 'alerts API' in line)
    assert 'setting' not in note_line.lower()


def test_unreachable_note_renders_once_between_the_other_sections():
    findings = [pin_freshness.Finding('SHELLCHECK_VERSION', '0.9.0', '0.10.0', 'github')]
    body = pin_freshness.render_body(findings, [], ['OTHER_PIN'], 'run-1', None)
    assert body.count(UNREACHABLE_NOTE) == 1
    assert body.index('## Stale pins') < body.index(UNREACHABLE_NOTE) < body.index('## Unchecked')


def test_empty_alert_list_renders_no_alerts_section_and_no_note():
    body = pin_freshness.render_body([], [], [], 'run-1', [])
    assert '## Dependabot alerts' not in body
    assert UNREACHABLE_NOTE not in body


def test_alerts_section_is_empty_for_an_empty_alert_list():
    assert pin_freshness.alerts_section([]) == []


def test_alerts_section_carries_the_note_when_the_api_was_unreachable():
    assert pin_freshness.alerts_section(None) == [
        '## Dependabot alerts',
        '',
        UNREACHABLE_NOTE,
        '',
    ]


def test_alerts_section_lists_each_alert_under_its_heading():
    alert = {
        'package': {'name': 'requests'},
        'security_advisory': {'severity': 'high', 'summary': 'a summary'},
    }
    section = pin_freshness.alerts_section([alert])
    assert section[:2] == ['## Dependabot alerts', '']
    assert section[2:-1] == pin_freshness.alert_lines([alert])
    assert section[-1] == ''


def run_gh_factory(state):
    """A stub gh CLI: records calls, answers issue list from state."""

    def run(argv):
        state['calls'].append(argv)
        if argv[:3] == ['gh', 'issue', 'list']:
            if state['open']:
                return f'[{{"number": 7, "title": "{pin_freshness.TITLE}"}}]'
            return '[]'
        return ''

    return run


def test_findings_create_the_issue_when_none_is_open():
    state = {'open': False, 'calls': []}
    outcome = pin_freshness.sync_issue('owner/repo', 'body', True, run_gh_factory(state))
    assert outcome == 'created'
    assert [
        'gh',
        'issue',
        'create',
        '--title',
        pin_freshness.TITLE,
        '--label',
        'needs-triage',
    ] == (state['calls'][-1][:7])


def test_findings_comment_when_one_is_open():
    state = {'open': True, 'calls': []}
    outcome = pin_freshness.sync_issue('owner/repo', 'body', True, run_gh_factory(state))
    assert outcome == 'commented'
    assert ['gh', 'issue', 'comment', '7'] == state['calls'][-1][:4]


def test_the_comment_reapplies_the_label_first():
    state = {'open': True, 'calls': []}
    pin_freshness.sync_issue('owner/repo', 'body', True, run_gh_factory(state))
    assert ['gh', 'issue', 'edit', '7', '--add-label', 'needs-triage'] in state['calls']


def test_a_dead_issue_lookup_raises_instead_of_filing_a_duplicate():
    def run(argv):
        if argv[:3] == ['gh', 'issue', 'list']:
            raise subprocess.CalledProcessError(1, argv)
        return ''

    with pytest.raises(pin_freshness.FetchError):
        pin_freshness.sync_issue('owner/repo', 'body', True, run)


def test_open_alerts_alone_sustain_the_issue():
    assert pin_freshness.has_reportable([], [], [{'package': {'name': 'pyyaml'}}])
    assert not pin_freshness.has_reportable([], [], [])
    assert not pin_freshness.has_reportable([], [], None)


def test_a_clean_run_closes_the_open_issue():
    state = {'open': True, 'calls': []}
    outcome = pin_freshness.sync_issue('owner/repo', 'body', False, run_gh_factory(state))
    assert outcome == 'closed'
    assert any(call[:3] == ['gh', 'issue', 'close'] for call in state['calls'])


def test_a_clean_run_without_an_issue_does_nothing():
    state = {'open': False, 'calls': []}
    assert pin_freshness.sync_issue('owner/repo', 'body', False, run_gh_factory(state)) == 'none'
    assert len(state['calls']) == 1


def test_a_non_ascii_body_syncs_under_the_c_locale():
    previous = locale.setlocale(locale.LC_ALL)
    locale.setlocale(locale.LC_ALL, 'C')
    try:
        state = {'open': False, 'calls': []}
        outcome = pin_freshness.sync_issue('owner/repo', 'Grüße', True, run_gh_factory(state))
    finally:
        locale.setlocale(locale.LC_ALL, previous)
    assert outcome == 'created'
