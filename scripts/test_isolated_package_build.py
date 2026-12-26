# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The isolated package build: every released package builds from its own directory.

Bloom builds a package from its own directory, so a package that builds only
inside the full checkout still passes CI. `scripts/isolated-package-build.sh`
is the shape check: it copies each released package's directory alone, plus
its declared dependencies installed from their own isolated builds, into a
fresh workspace, builds there, runs the package's tests and installed entry
points, and fails on any path outside the copy. The reusable workflow runs
it once per distro, called from release.yml on a version tag, from ci.yml
on one distro for pull requests, and from nightly.yml on every distro.
These tests pin that contract from the script and the file.
"""

import os
import re
import stat
import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'isolated-package-build.sh'
WORKFLOW = ROOT / '.github' / 'workflows' / 'isolated-package-build.yml'

# Every released package and the checkout directory bloom hands the release
# build, in the dependency order the script builds them: a package only needs
# the installs before it.
PACKAGES = (
    ('r2s_core', 'core'),
    ('r2s_cpp', 'cpp'),
    ('r2s_arduino', 'ports/arduino'),
    ('r2s_gen', 'gen'),
    ('r2s_rosidl', 'rosidl/r2s_rosidl'),
    ('r2s_bridge', 'bridge/r2s_bridge'),
)

CHECKOUT_ROOTS = ('core', 'cpp', 'ports/arduino', 'gen', 'rosidl', 'bridge')


def script_text():
    assert SCRIPT.is_file(), 'scripts/isolated-package-build.sh is missing'
    return SCRIPT.read_text(encoding='utf-8')


def workflow_doc():
    assert WORKFLOW.is_file(), '.github/workflows/isolated-package-build.yml is missing'
    return yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))


def package_table(text):
    """The name and source directory of every PACKAGES entry, in file order."""
    rows = []
    for line in text.splitlines():
        match = re.fullmatch(r'([a-z0-9_]+) ([a-z0-9_/]+)', line.strip())
        if match and ('/' in match.group(2) or match.group(1).startswith('r2s_')):
            rows.append((match.group(1), match.group(2)))
    return rows


def test_the_script_exists_and_is_executable():
    assert SCRIPT.is_file(), 'scripts/isolated-package-build.sh is missing'
    mode = os.stat(SCRIPT).st_mode
    assert mode & stat.S_IXUSR, 'the script must be executable'
    text = SCRIPT.read_text(encoding='utf-8')
    assert text.startswith('#!/usr/bin/env bash'), 'the script runs under bash'
    assert 'SPDX-License-Identifier: MIT' in '\n'.join(text.splitlines()[:4]), (
        'the script carries the SPDX header'
    )


def test_the_script_builds_every_released_package_in_dependency_order():
    rows = package_table(script_text())
    assert rows == list(PACKAGES), f'the script must stage {list(PACKAGES)} in order: {rows}'


def test_each_build_sees_only_its_own_package_directory():
    text = script_text()
    assert 'cp -a' in text, 'each package is copied alone into its fresh workspace'
    assert '--base-paths' in text, 'colcon builds from the staged copy'
    for line in text.splitlines():
        if '--base-paths' in line and 'rosdep' not in line:
            named = [root for root in CHECKOUT_ROOTS if root in line]
            assert len(named) <= 1, f'one build must never see two checkout roots: {line.strip()}'
    assert 'ports/arduino gen rosidl bridge' not in text, (
        'the farm multi-root build must not leak into the isolated script'
    )
    assert text.count('cp -a ') == 1, (
        'each iteration stages exactly one leaf directory with one copy'
    )
    (copy,) = [line for line in text.splitlines() if 'cp -a ' in line]
    assert '$stage/src/' in copy, 'the one copy stages into the per-package workspace sources'


def test_each_build_runs_the_package_tests():
    text = script_text()
    assert 'colcon' in text and ' build' in text, 'the script builds each staged package'
    assert 'colcon' in text and ' test' in text, 'the script runs each package tests'
    assert '--python-testing' not in text, (
        'the script runs the same plain colcon test as the farm and the '
        'release: forcing a runner would mask a repeat of #1003'
    )
    assert 'test-result' in text, 'the script reports the test results'
    assert 'spec/vectors' in text, (
        'the script says vector conformance stays a checkout-CI job: the staged '
        'copy carries no vectors, so those tests skip here by design'
    )


def test_each_build_installs_declared_dependencies_from_isolated_builds():
    text = script_text()
    assert 'prefix/setup.bash' in text, (
        'each package builds against the installs of the isolated builds before it'
    )
    assert 'rosdep install' in text and '--from-paths' in text, (
        'remaining dependencies resolve through rosdep from the staged copy'
    )
    for line in text.splitlines():
        if 'rosdep install' in line:
            assert not any(root in line for root in CHECKOUT_ROOTS), (
                f'rosdep must see the staged copy, never the checkout roots: {line.strip()}'
            )


def test_the_script_smokes_the_installed_generator_entry_points():
    text = script_text()
    assert 'r2s-gen' in text and 'version' in text, (
        'the script smokes the installed r2s-gen entry point'
    )
    assert 'r2s-arduino' in text and 'library' in text, (
        'the script stages a library from the installed shares, proving '
        'r2s-arduino works without the checkout trees'
    )
    assert 'rm -rf "$library"' in text, 'a re-run stages into a fresh directory'
    assert 'session.c' in text, 'the staged library carries the core sources'
    assert 'r2s_core/share/r2s_core' in text, (
        'the share smoke names the per-package prefix, never the bare install root'
    )


def test_the_script_smokes_the_installed_bridge():
    text = script_text()
    # Colcon installs each package under its own directory, so the smokes
    # name the per-package prefix, never the bare install root.
    assert 'r2s_bridge/lib/r2s_bridge/bridge' in text, (
        'the script checks the installed bridge executable without running it: '
        'the node spins instead of answering --help'
    )
    assert 'r2s_core/lib/libr2s_core_framing' in text, (
        'the script checks the installed framing library the bridge links'
    )


def test_the_script_builds_a_consumer_of_the_installed_bridge():
    text = script_text()
    assert 'cmake -S "$workspace/r2s_bridge/src/r2s_bridge/test/consumer"' in text, (
        'the script configures the consumer from the staged copy, against the installs'
    )
    assert 'cmake --build "$consumer"' in text, 'the script links the consumer'
    lists = ROOT / 'bridge' / 'r2s_bridge' / 'test' / 'consumer' / 'CMakeLists.txt'
    found = re.findall(r'^find_package\((\w+)', lists.read_text(encoding='utf-8'), re.M)
    assert found == ['r2s_bridge'], (
        f'any other find_package hides a dependency the bridge forgets to export: {found}'
    )


def test_the_script_fails_on_any_path_outside_the_copy():
    text = script_text()
    assert '-type l' in text, 'a symlink in the staged copy fails the build'
    assert '__pycache__' in text, 'copied bytecode would smuggle checkout paths in'
    assert 'grep -rFa -e "$root/"' in text, (
        'the gate searches the checkout root, so a staged build naming a sibling '
        'checkout path fails it too, not just its own directory'
    )


def _leak_grep_pattern(text):
    """The checkout pattern the script's leak grep searches, with $root expanded."""
    (pattern,) = re.findall(r'grep -rFa -e "([^"]+)"', text)
    return pattern.replace('$root', str(ROOT))


def test_the_leak_check_fails_a_build_naming_a_sibling_checkout_path(tmp_path):
    """A staged r2s_gen build referencing $root/core must fail the gate."""
    pattern = _leak_grep_pattern(script_text())
    stage = tmp_path / 'stage'
    (stage / 'build').mkdir(parents=True)
    (stage / 'log').mkdir()
    (stage / 'build' / 'CMakeCache.txt').write_text(
        f'staged from: {ROOT}/gen\nsibling ref: {ROOT}/core/src/session.c\n',
        encoding='utf-8',
    )
    (stage / 'log' / 'events.log').write_text('staged copy paths only\n', encoding='utf-8')
    proc = subprocess.run(
        ['grep', '-rFa', '-e', pattern, str(stage / 'build'), str(stage / 'log')],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, 'the gate must fire on a sibling checkout path'
    assert 'core/src/session.c' in proc.stdout


def test_the_leak_check_passes_a_build_with_only_staged_paths(tmp_path):
    """A clean staged build passes the gate."""
    pattern = _leak_grep_pattern(script_text())
    stage = tmp_path / 'stage'
    (stage / 'build').mkdir(parents=True)
    (stage / 'log').mkdir()
    (stage / 'build' / 'CMakeCache.txt').write_text(
        'staged: isolated/r2s_gen/src/gen/CMakeLists.txt\n', encoding='utf-8'
    )
    proc = subprocess.run(
        ['grep', '-rFa', '-e', pattern, str(stage / 'build'), str(stage / 'log')],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 1, proc.stdout


def test_the_script_runs_no_docker_or_network_fetch():
    text = script_text()
    for banned in ('docker run', 'docker build', 'curl ', 'wget ', 'pip install'):
        assert banned not in text, f'isolated build must not run `{banned.strip()}`'


def test_the_script_leases_a_dedicated_domain_for_the_bridge_tests():
    text = script_text()
    assert 'e2e-lease.sh' in text, (
        'the bridge tests join real nodes, so the run leases a domain like the farm check'
    )
    assert 'ROS_DISTRO' in text, 'the script runs in a ROS container with the distro set'
    assert 'export R2S_BUILD_DIR' in text, (
        'downstream test tooling resolves its build dir from R2S_BUILD_DIR: an ad-hoc '
        'run without it must still skip cleanly instead of failing to locate a repository'
    )


def test_the_workflow_is_reusable_and_triggers_on_nothing():
    doc = workflow_doc()
    triggers = doc.get(True, doc.get('on'))
    assert set(triggers) == {'workflow_call'}, (
        f'the tag gate lives in the release caller: {triggers}'
    )


def test_the_workflow_covers_every_distro_in_a_clean_ros_image():
    doc = workflow_doc()
    jobs = doc['jobs']
    assert 'isolated' in jobs, 'isolated-package-build.yml names no isolated job'
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'bridge-images.sh' in text, 'the matrix resolves from ci/versions.env like the farm'
    assert 'matrix' in text and 'distro' in text, 'the job runs once per distro'
    job = jobs['isolated']
    assert 'container' in job or 'image' in str(job), 'each distro builds in its ROS image'
    assert 'actions/dev-image' not in text, (
        'the bloom shape needs a clean image, not the dev image'
    )
    assert 'docker run' not in text.lower(), 'the workflow runs no Docker inside'


def test_the_workflow_installs_dependencies_and_runs_the_script():
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'rosdep install' in text, 'dependencies resolve through rosdep'
    assert 'isolated-package-build.sh' in text, 'the workflow runs the isolated build script'
    for root in ('core', 'cpp', 'ports/arduino', 'gen', 'rosidl', 'bridge'):
        assert root in text, f'the workflow rosdep sees the {root} packages'


def test_every_workflow_job_sets_a_timeout():
    for name, job in workflow_doc()['jobs'].items():
        if 'uses' in job:
            continue
        assert 'timeout-minutes' in job, f'job {name} names no timeout-minutes'


def test_the_workflow_publishes_nothing():
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'contents: write' not in text, 'the gate builds and tests; it publishes nowhere'
    lowered = text.lower()
    assert 'pypi' not in lowered and 'twine' not in lowered, 'no Python publishing step'
