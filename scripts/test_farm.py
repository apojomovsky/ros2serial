# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The farm-shaped check: build and test the released packages outside the dev image.

The ROS build farm builds from a clean chroot with no Docker and no network
at build time. `scripts/farm-test.sh` is the same shape in CI
(`.github/workflows/farm.yml`): colcon build and test of `r2s_gen`,
`r2s_bridge` and `r2s_rosidl` in a clean ROS base image, then a smoke run of
the installed entry points. The dev-image paths stay; this job stands
alongside them.
"""

from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'farm.yml'
SCRIPT = ROOT / 'scripts' / 'farm-test.sh'


def workflow():
    return yaml.safe_load(WORKFLOW.read_text(encoding='utf-8'))


def script_text():
    return SCRIPT.read_text(encoding='utf-8')


def test_the_farm_workflow_exists_and_runs_on_pull_requests():
    assert WORKFLOW.is_file(), 'missing .github/workflows/farm.yml'
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'pull_request' in text, 'farm must run on pull requests'


def test_the_farm_job_runs_in_a_clean_ros_image_not_the_dev_image():
    jobs = workflow()['jobs']
    assert 'farm' in jobs, 'farm.yml names no farm job'
    job = jobs['farm']
    assert 'container' in job or 'image' in str(job), 'farm must run in a clean ROS container'
    text = WORKFLOW.read_text(encoding='utf-8')
    assert 'actions/dev-image' not in text, 'farm must not use the dev image'
    assert 'docker run' not in text.lower(), 'farm must not run Docker inside'
    assert 'docker/build' not in text.lower(), 'farm must not build images inside'


def test_the_farm_job_builds_tests_and_smokes_the_released_packages():
    text = WORKFLOW.read_text(encoding='utf-8') + '\n' + script_text()
    assert 'colcon' in text and 'build' in text, 'farm must colcon build'
    assert 'colcon' in text and 'test' in text, 'farm must colcon test'
    assert 'r2s-gen' in text or 'r2s_gen' in text, 'farm must smoke the installed generator'
    for package in ('r2s_gen', 'r2s_bridge', 'r2s_rosidl'):
        assert package in text, f'farm covers {package}'
    for root in ('core', 'cpp', 'ports/arduino'):
        assert root in text, f'farm covers the {root} firmware package'


def test_the_farm_job_installs_dependencies_from_every_source_root():
    text = WORKFLOW.read_text(encoding='utf-8')
    line = next(line for line in text.splitlines() if 'rosdep install' in line)
    for root in ('gen', 'rosidl', 'bridge', 'core', 'cpp', 'ports/arduino', 'ros2serial'):
        assert root in line, f'farm rosdep must see the {root} packages: {line}'


def test_the_farm_smokes_the_installed_metapackage():
    text = script_text()
    assert 'install/ros2serial' in text and 'ament_index' in text, (
        'farm must prove colcon discovered the ros2serial metapackage from '
        'its installed ament index entry'
    )


def test_the_farm_smokes_the_installed_arduino_library():
    text = script_text()
    assert 'r2s-arduino' in text and 'library' in text, (
        'farm must stage a library from the installed r2s_gen, proving the '
        'firmware shares resolve outside the checkout'
    )


def test_the_farm_job_refreshes_apt_lists_before_rosdep():
    text = WORKFLOW.read_text(encoding='utf-8')
    assert text.index('apt-install.sh update') < text.index('rosdep install'), (
        'rosdep installs from apt, so stale package lists fail the job'
    )


def test_the_farm_script_runs_no_docker_or_network_fetch():
    text = script_text()
    for banned in ('docker run', 'docker build', 'curl ', 'wget ', 'pip install'):
        assert banned not in text, f'farm build must not run `{banned.strip()}`'


def test_plain_colcon_test_selects_pytest_for_the_generator():
    script = (ROOT / 'scripts' / 'farm-test.sh').read_text(encoding='utf-8')
    assert '--python-testing' not in script, (
        'farm-test.sh must run the same plain colcon test as the farm: '
        'forcing a runner would mask a repeat of #1003'
    )
    setup = (ROOT / 'gen' / 'setup.py').read_text(encoding='utf-8')
    assert 'extras_require' in setup and "'pytest'" in setup, (
        'gen/setup.py must name pytest in a test extra, or plain colcon '
        'test falls back to unittest and collects no tests (#1003)'
    )


def test_the_generator_test_tooling_resolves_through_rosdep():
    text = (ROOT / 'gen' / 'package.xml').read_text(encoding='utf-8')
    for key in ('python3-pytest', 'python3-venv', 'python3-hypothesis', 'python3-wheel'):
        assert key in text, f'gen/package.xml names no {key} test dependency'


def test_the_farm_script_discovers_rosidl_beside_gen_not_inside_it():
    text = script_text()
    assert 'gen/r2s_rosidl' not in text
    assert '--base-paths core cpp ports/arduino gen rosidl bridge ros2serial' in text


def test_every_released_package_carries_the_farm_metadata():
    for manifest in (
        ROOT / 'core' / 'package.xml',
        ROOT / 'cpp' / 'package.xml',
        ROOT / 'ports' / 'arduino' / 'package.xml',
        ROOT / 'gen' / 'package.xml',
        ROOT / 'rosidl' / 'r2s_rosidl' / 'package.xml',
        ROOT / 'bridge' / 'r2s_bridge' / 'package.xml',
        ROOT / 'ros2serial' / 'package.xml',
    ):
        text = manifest.read_text(encoding='utf-8')
        assert '<maintainer' in text, manifest
        assert '<license>' in text, manifest
        assert '<export>' in text and 'build_type' in text, manifest
