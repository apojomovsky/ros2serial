# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The monthly freshness review of ci/versions.env pins.

Dependabot watches the Actions and the Dockerfiles it can parse, but the
pins in ci/versions.env are invisible to it. This script compares each pin
against its upstream source and the pinned Python packages against the OSV
advisory database, then files or updates one needs-triage issue. The
scheduled pin-freshness workflow runs it; nothing here gates a pull
request, so an unreachable source reports unknown instead of failing.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import urllib.request
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VERSIONS = ROOT / 'ci' / 'versions.env'

TITLE = 'Pins stale or advisory-hit'
LABEL = 'needs-triage'

PYPI_API = 'https://pypi.org/pypi/{name}/json'
GITHUB_API = 'https://api.github.com'
DOCKER_HUB_API = 'https://hub.docker.com/v2/repositories/{repo}/tags/{tag}'
OSV_API = 'https://api.osv.dev/v1/query'

TIMEOUT = 30


class FetchError(Exception):
    """An upstream source could not be read."""


@dataclass
class Finding:
    pin: str
    current: str
    latest: str
    source: str


@dataclass
class Advisory:
    pin: str
    current: str
    advisory: str
    summary: str


# Every version, commit and image pin with the upstream that moves it.
# Hash pins ride their version pin and need no entry of their own.
SOURCES = {
    'SETUPTOOLS_VERSION': ('pypi', 'setuptools'),
    'RUFF_VERSION': ('pypi', 'ruff'),
    'PYTEST_VERSION': ('pypi', 'pytest'),
    'ACTIONLINT_PY_VERSION': ('pypi', 'actionlint-py'),
    'ZIZMOR_VERSION': ('github-release', 'zizmorcore/zizmor'),
    'SHELLCHECK_VERSION': ('github-release', 'koalaman/shellcheck'),
    'GIT_CLIFF_VERSION': ('github-release', 'orhun/git-cliff'),
    'PYYAML_VERSION': ('pypi', 'pyyaml'),
    'JSONSCHEMA_VERSION': ('pypi', 'jsonschema'),
    'HYPOTHESIS_VERSION': ('pypi', 'hypothesis'),
    'ROS_IMAGE': ('dockerhub', 'library/ros'),
    'UBUNTU_IMAGE': ('dockerhub', 'library/ubuntu'),
    'ROS_JAZZY_IMAGE': ('dockerhub', 'library/ros'),
    'ROS_LYRICAL_IMAGE': ('dockerhub', 'library/ros'),
    'ROS_ROLLING_IMAGE': ('dockerhub', 'library/ros'),
    'CH32FUN_COMMIT': ('git-head', 'https://github.com/cnlohr/ch32fun.git'),
    'RISCV_XPACK_VERSION': ('github-release', 'xpack-dev-tools/riscv-none-elf-gcc-xpack'),
    'ARDUINO_CLI_VERSION': ('github-release', 'arduino/arduino-cli'),
    'ARDUINO_AVR_CORE_VERSION': ('arduino', 'avr'),
    'ARDUINO_ESP32_CORE_VERSION': ('arduino', 'esp32'),
    'ESP_QEMU_VERSION': ('github-release', 'espressif/qemu', 'esp-develop-'),
    'PLATFORMIO_VERSION': ('pypi', 'platformio'),
    'PLATFORMIO_ATMELAVR_VERSION': ('platformio-platform', 'atmelavr'),
    'PLATFORMIO_CH32V_PLATFORM_COMMIT': (
        'git-head',
        'https://github.com/Community-PIO-CH32V/platform-ch32v.git',
    ),
    'EPIC_CC_VERSION': ('github-release', 'apojomovsky/epic-cc'),
    'ARM_GCC_VERSION': ('github-release', 'xpack-dev-tools/arm-none-eabi-gcc-xpack'),
    'PICO_SDK_VERSION': ('github-release', 'raspberrypi/pico-sdk'),
    'PYSERIAL_VERSION': ('pypi', 'pyserial'),
    'GCOVR_VERSION': ('pypi', 'gcovr'),
    'COVERAGE_VERSION': ('pypi', 'coverage'),
    'TASK_VERSION': ('github-release', 'go-task/task'),
    'NODE_IMAGE': ('dockerhub', 'library/node'),
    'ROSDOC2_VERSION': ('pypi', 'rosdoc2'),
    'MULL_VERSION': ('github-release', 'mull-project/mull'),
    'MUTMUT_VERSION': ('pypi', 'mutmut'),
}

# Pins no public API moves past: the image build fails loudly when an apt
# toolchain drifts, the RISC-V compiler asserts from its own tarball, and
# the LLVM release rides the Mull debs that name it.
MANUAL = {
    'PYTHON_VERSION': 'series pin: setup-python floats the patch; a new cycle means a bump',
    'AVR_GCC_VERSION': 'Ubuntu noble archive; the image build fails when it drifts',
    'QEMU_VERSION': 'Ubuntu noble archive for the big-endian leg; apt carries no pin',
    'GCC_S390X_VERSION': 'Ubuntu noble archive for the big-endian leg; apt carries no pin',
    'CLANG_VERSION': 'Ubuntu noble archive for the nightly mutation image; major only',
    'LLVM_VERSION': 'rides MULL_VERSION: the Mull debs name the LLVM they build against',
    'RISCV_GCC_VERSION': 'asserted from the RISC-V xPack tarball; follows RISCV_XPACK_VERSION',
}

ARDUINO_INDEXES = {
    'avr': 'https://downloads.arduino.cc/packages/package_index.json',
    'esp32': 'https://espressif.github.io/arduino-esp32/package_esp32_index.json',
}
PLATFORMIO_API = 'https://api.registry.platformio.org/v3/packages/platformio/platform/{platform}'


def parse_pins(lines):
    """Pin assignments, later ones winning as in a shell."""
    found = {}
    for line in lines:
        line = line.strip()
        if not line or line.startswith('#') or '=' not in line:
            continue
        key, value = line.split('=', 1)
        found[key.strip()] = value.strip()
    return found


def read_pins(root=ROOT):
    """The ci/versions.env pins under root."""
    return parse_pins((root / 'ci' / 'versions.env').read_text().splitlines())


def split_version(text):
    """The numeric and text runs of a version, for ordering."""
    tokens = []
    cleaned = str(text).strip()
    if cleaned[:1] in ('v', 'V'):
        cleaned = cleaned[1:]
    for chunk in cleaned.replace('-', '.').split('.'):
        tokens.append(int(chunk) if chunk.isdigit() else chunk.lower())
    return tokens


def compare_versions(pinned, latest):
    """Order two versions: -1 when the pin is older, 0 when even, 1 when newer."""
    mine, theirs = split_version(pinned), split_version(latest)
    for position in range(max(len(mine), len(theirs))):
        left = mine[position] if position < len(mine) else 0
        right = theirs[position] if position < len(theirs) else 0
        if type(left) is not type(right):
            return 1 if isinstance(left, int) else -1
        if left != right:
            return -1 if left < right else 1
    return 0


def _get_json(url, token=None):
    """Fetch decoded JSON, raising FetchError on any failure."""
    request = urllib.request.Request(url, headers={'User-Agent': 'ros2serial-pin-freshness'})
    if token:
        request.add_header('Authorization', f'Bearer {token}')
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT) as response:
            return json.load(response)
    except Exception as err:
        raise FetchError(f'cannot read {url}: {err}') from err


def make_getter(token=None):
    """A JSON getter that authenticates GitHub API calls when a token is set."""

    def get_json(url):
        if token and url.startswith(GITHUB_API):
            return _get_json(url, token)
        return _get_json(url)

    return get_json


def _post_json(url, payload):
    """Post JSON and decode the answer, raising FetchError on any failure."""
    data = json.dumps(payload).encode()
    request = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(request, timeout=TIMEOUT) as response:
            return json.load(response)
    except Exception as err:
        raise FetchError(f'cannot query {url}: {err}') from err


def latest_pypi(name, get_json):
    """The newest release of a PyPI package."""
    try:
        return get_json(PYPI_API.format(name=name))['info']['version']
    except (KeyError, TypeError) as err:
        raise FetchError(f'no version in the {name} answer: {err}') from err


def latest_github_release(repo, get_json, only_prefix=None):
    """The newest GitHub release tag with its leading v stripped.

    Forks that tag beside upstream keep a prefix of their own, so a newest
    release outside it reports unknown instead of a false stale.
    """
    try:
        tag = get_json(f'{GITHUB_API}/repos/{repo}/releases/latest')['tag_name']
    except (KeyError, TypeError) as err:
        raise FetchError(f'no tag in the {repo} answer: {err}') from err
    if only_prefix is not None and not tag.startswith(only_prefix):
        raise FetchError(f'the newest {repo} release left the {only_prefix} series')
    return tag[1:] if tag.startswith('v') else tag


def latest_endoflife(product, cycle, get_json):
    """The newest release in a product cycle, from the endoflife.date tracker."""
    try:
        return get_json(f'https://endoflife.date/api/{product}/{cycle}.json')['latest']
    except (KeyError, TypeError) as err:
        raise FetchError(f'no latest in the {product} {cycle} answer: {err}') from err


def latest_arduino(architecture, get_json):
    """The newest core for one architecture in its Arduino package index."""
    try:
        packages = get_json(ARDUINO_INDEXES[architecture])['packages']
        versions = [
            platform['version']
            for package in packages
            for platform in package['platforms']
            if platform.get('architecture') == architecture
        ]
    except (KeyError, TypeError) as err:
        raise FetchError(f'no {architecture} core in its index: {err}') from err
    if not versions:
        raise FetchError(f'no {architecture} core in its index')
    newest = versions[0]
    for version in versions[1:]:
        if compare_versions(newest, version) < 0:
            newest = version
    return newest


def latest_platformio_platform(platform, get_json):
    """The newest release of a PlatformIO platform."""
    try:
        return get_json(PLATFORMIO_API.format(platform=platform))['version']
    except (KeyError, TypeError) as err:
        raise FetchError(f'no version in the {platform} answer: {err}') from err


def latest_dockerhub_digest(repo, tag, get_json):
    """The manifest digest a registry tag points at today.

    The tag entry carries the multi-arch manifest digest beside its
    per-architecture image list; the FROM pins name the manifest, so the
    per-architecture entries would flag every pin stale on every run.
    """
    try:
        return get_json(DOCKER_HUB_API.format(repo=repo, tag=tag))['digest']
    except (KeyError, TypeError) as err:
        raise FetchError(f'no digest for {repo}:{tag}: {err}') from err


def split_image(value):
    """The tag and digest of a digest-pinned image value."""
    name, _, pinned = value.partition('@')
    tag = name.split(':')[1] if ':' in name else 'latest'
    return tag, pinned


def scan(pins, get_json, run_git):
    """Compare each sourced pin; returns (findings, unknown)."""
    findings = []
    unknown = []
    for pin, source in SOURCES.items():
        if pin not in pins:
            continue
        current = pins[pin]
        try:
            kind = source[0]
            if kind == 'pypi':
                latest = latest_pypi(source[1], get_json)
            elif kind == 'github-release':
                latest = latest_github_release(source[1], get_json, *source[2:])
            elif kind == 'endoflife':
                latest = latest_endoflife(source[1], source[2], get_json)
            elif kind == 'arduino':
                latest = latest_arduino(source[1], get_json)
            elif kind == 'platformio-platform':
                latest = latest_platformio_platform(source[1], get_json)
            elif kind == 'git-head':
                head = run_git(source[1]).strip().split()[0]
                if current.lower() == head.lower() or (
                    len(current) >= 7 and head.lower().startswith(current.lower())
                ):
                    continue
                findings.append(Finding(pin, current[:12], head[:12], f'git:{source[1]}'))
                continue
            elif kind == 'dockerhub':
                tag, pinned = split_image(current)
                if not pinned:
                    unknown.append(pin)
                    continue
                digest = latest_dockerhub_digest(source[1], tag, get_json)
                if digest.lower() != pinned.lower():
                    findings.append(
                        Finding(pin, pinned[:19], digest[:19], f'docker:{source[1]}:{tag}')
                    )
                continue
            else:
                unknown.append(pin)
                continue
            if compare_versions(current, latest) < 0:
                label = source[1] if kind != 'arduino' else f'arduino:{source[1]}'
                findings.append(Finding(pin, current, latest, label))
        except FetchError:
            unknown.append(pin)
        except (KeyError, TypeError, IndexError, AttributeError):
            unknown.append(pin)
    return findings, unknown


def scan_osv(pins, post_json):
    """Advisories touching the pinned PyPI packages."""
    hits = []
    for pin, source in SOURCES.items():
        if pin not in pins or source[0] != 'pypi':
            continue
        answer = post_json(
            OSV_API, {'package': {'name': source[1], 'ecosystem': 'PyPI'}, 'version': pins[pin]}
        )
        if not isinstance(answer, dict):
            raise FetchError(f'no vulns in the {source[1]} answer')
        for vuln in answer.get('vulns') or []:
            if not isinstance(vuln, dict):
                raise FetchError(f'no vulns in the {source[1]} answer')
            hits.append(
                Advisory(
                    pin, pins[pin], vuln.get('id', 'unknown'), vuln.get('summary', '').strip()
                )
            )
    return hits


def fetch_alerts(repo, run):
    """Open Dependabot alerts, or None when the API is unreachable."""
    try:
        payload = run(['gh', 'api', f'repos/{repo}/dependabot/alerts?state=open&per_page=100'])
        alerts = json.loads(payload)
    except Exception:
        return None
    return alerts if isinstance(alerts, list) else None


def alert_lines(alerts):
    """One line per open Dependabot alert."""
    lines = []
    for alert in alerts:
        package = (alert.get('package') or {}).get('name', 'unknown')
        advisory = alert.get('security_advisory') or {}
        severity = advisory.get('severity', 'unknown')
        summary = (advisory.get('summary') or '').strip()
        line = f'- {package}: {severity} {summary}'.rstrip()
        url = alert.get('html_url', '')
        lines.append(f'{line} ({url})' if url else line)
    return lines


def render_body(findings, advisories, unknown, run_ref, alerts=None):
    """The issue body: stale pins, advisory hits, unchecked sources, the run link."""
    lines = [
        'The monthly pin review compared ci/versions.env against upstream.',
        f'Run: {run_ref}',
        '',
    ]
    if findings:
        lines.append('## Stale pins')
        lines.append('')
        lines.append('| Pin | Pinned | Upstream | Source |')
        lines.append('| --- | --- | --- | --- |')
        for finding in findings:
            lines.append(
                f'| {finding.pin} | {finding.current} | {finding.latest} | {finding.source} |'
            )
        lines.append('')
    else:
        lines += ['No pin moved past its upstream.', '']
    if advisories:
        lines.append('## Advisory hits')
        lines.append('')
        for hit in advisories:
            lines.append(f'- {hit.pin} {hit.current}: {hit.advisory} {hit.summary}'.rstrip())
        lines.append('')
    if alerts is None:
        lines += [
            '## Dependabot alerts',
            '',
            'The alerts API did not answer; the repository setting may be off.',
            '',
        ]
    elif alerts:
        lines.append('## Dependabot alerts')
        lines.append('')
        lines += alert_lines(alerts)
        lines.append('')
    if unknown:
        lines.append('## Unchecked')
        lines.append('')
        lines.append('These sources did not answer; triage them by hand when they persist.')
        lines.append('')
        for pin in unknown:
            lines.append(f'- {pin}')
        lines.append('')
    if MANUAL:
        lines.append('## Hand-reviewed')
        lines.append('')
        lines.append('No public feed moves these; the reason says how each stays fresh.')
        lines.append('')
        for pin, reason in MANUAL.items():
            lines.append(f'- {pin}: {reason}')
        lines.append('')
    lines += [
        'Bumping a pin is its own pull request with the size report showing the effect.',
        'Dependabot pull requests and freshness bumps both run the usual gates.',
    ]
    return '\n'.join(lines) + '\n'


def open_issue_number(repo, run_gh):
    """The number of the open freshness issue, or None when none is open."""
    try:
        issues = json.loads(
            run_gh(['gh', 'issue', 'list', '--state', 'open', '--json', 'number,title'])
        )
    except (ValueError, OSError, subprocess.CalledProcessError) as err:
        raise FetchError(f'cannot list freshness issues: {err}') from err
    for issue in issues:
        if issue.get('title') == TITLE:
            return issue.get('number')
    return None


def has_reportable(findings, advisories, alerts):
    """Whether the review must file or keep the one freshness issue."""
    return bool(findings or advisories or alerts)


def sync_issue(repo, body, has_findings, run_gh):
    """Create, comment, or close the one freshness issue."""
    number = open_issue_number(repo, run_gh)
    if not has_findings and number is None:
        return 'none'
    with tempfile.NamedTemporaryFile('w', suffix='.md', delete=False) as handle:
        handle.write(body)
        path = handle.name
    try:
        if has_findings and number is None:
            run_gh(
                ['gh', 'issue', 'create', '--title', TITLE, '--label', LABEL, '--body-file', path]
            )
            return 'created'
        run_gh(['gh', 'issue', 'edit', str(number), '--add-label', LABEL])
        run_gh(['gh', 'issue', 'comment', str(number), '--body-file', path])
        if has_findings:
            return 'commented'
        run_gh(['gh', 'issue', 'close', str(number), '--reason', 'completed'])
        return 'closed'
    finally:
        os.unlink(path)


def run_git_ls_remote(url):
    """The HEAD commit of a git URL."""
    try:
        out = subprocess.run(
            ['git', 'ls-remote', url, 'HEAD'], capture_output=True, text=True, timeout=60
        )
    except (OSError, subprocess.TimeoutExpired) as err:
        raise FetchError(f'cannot list {url}: {err}') from err
    if out.returncode != 0 or not out.stdout.strip():
        raise FetchError(f'cannot list {url}: {out.stderr.strip()}')
    return out.stdout.strip()


def main(argv=None):
    """Compare the pins, print the report, and optionally sync the issue."""
    parser = argparse.ArgumentParser(description='Review ci/versions.env against upstream.')
    parser.add_argument('--versions', default=str(VERSIONS))
    parser.add_argument('--repo', default=None)
    parser.add_argument('--run-ref', default='local run')
    parser.add_argument('--write', default=None)
    parser.add_argument('--sync', action='store_true')
    args = parser.parse_args(argv)
    pins = parse_pins(Path(args.versions).read_text().splitlines())
    get_json = make_getter(os.environ.get('GH_TOKEN'))
    findings, unknown = scan(pins, get_json, run_git_ls_remote)
    try:
        advisories = scan_osv(pins, _post_json)
    except FetchError:
        advisories = []
        unknown += [pin for pin in pins if pin in SOURCES and SOURCES[pin][0] == 'pypi']
    unknown = sorted(set(unknown))
    repo = args.repo or os.environ.get('GH_REPO', '')

    def run_text(argv):
        out = subprocess.run(argv, capture_output=True, text=True, check=True)
        return out.stdout

    alerts = fetch_alerts(repo, run_text) if repo else None
    body = render_body(findings, advisories, unknown, args.run_ref, alerts)
    if args.write:
        Path(args.write).write_text(body, encoding='utf-8')
    else:
        sys.stdout.write(body)
    outcome = 'reported'
    if args.sync:
        if not repo:
            raise SystemExit('sync needs --repo or GH_REPO')
        outcome = sync_issue(repo, body, has_reportable(findings, advisories, alerts), run_text)
    print(
        f'findings={len(findings)} advisories={len(advisories)} unknown={len(unknown)} {outcome}'
    )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
