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

import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))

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


def test_the_farm_smokes_the_installed_umbrella_package():
    text = script_text()
    assert 'install/ros2serial' in text and 'ament_index' in text, (
        'farm must prove colcon discovered the ros2serial umbrella package from '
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


def _package_tree(tmp_path, *names):
    for name in names:
        package = tmp_path / name
        package.mkdir()
        (package / 'package.xml').write_text(
            f'<?xml version="1.0"?>\n<package format="3">\n  <name>{name}</name>\n</package>\n',
            encoding='utf-8',
        )
    return tmp_path


def test_the_warning_scan_fails_on_each_warning_from_our_packages(tmp_path):
    import farm_warnings

    root = _package_tree(tmp_path, 'ros2serial', 'r2s_bridge', 'r2s_bench_nodes')
    manifest = 'Metapackage "ros2serial" must buildtool_depend on catkin'
    cmake = 'CMake Deprecation Warning at CMakeLists.txt:8 (cmake_minimum_required):'
    deprecated = (
        f'{root}/bridge/r2s_bridge/test/test_router.cpp:633:13: '
        'warning: using the deprecated free spin [-Wdeprecated-declarations]'
    )
    install = (
        "Could not run installation step for package 'r2s_bench_nodes' "
        "because it has no 'install' target"
    )
    log = '\n'.join(
        [
            manifest,
            'Starting >>> r2s_bench_nodes',
            cmake,
            'Finished <<< r2s_bench_nodes',
            deprecated,
            install,
        ]
    )
    assert farm_warnings.find_own_warnings(log, root) == [
        manifest,
        cmake,
        deprecated,
        install,
    ]


def test_the_warning_scan_ignores_third_party_output(tmp_path):
    import farm_warnings

    root = _package_tree(tmp_path, 'ros2serial', 'r2s_bridge')
    log = '\n'.join(
        [
            'Metapackage "rviz2" must buildtool_depend on catkin',
            'Starting >>> some_external',
            'CMake Deprecation Warning at CMakeLists.txt:8 (cmake_minimum_required):',
            'Finished <<< some_external',
            'Starting >>> r2s_bridge',
            '/opt/ros/rolling/include/rclcpp/rclcpp/node.hpp:1:1: '
            'warning: using the deprecated free spin [-Wdeprecated-declarations]',
            'Finished <<< r2s_bridge',
            "Could not run installation step for package 'some_external' "
            "because it has no 'install' target",
        ]
    )
    assert farm_warnings.find_own_warnings(log, root) == []


def test_the_warning_scan_attributes_a_bare_manifest_dir_only_without_foreign_paths(tmp_path):
    import farm_warnings

    package = tmp_path / 'core'
    package.mkdir()
    (package / 'package.xml').write_text(
        '<?xml version="1.0"?>\n<package format="3">\n  <name>r2s_core</name>\n</package>\n',
        encoding='utf-8',
    )
    root = tmp_path
    own = 'core/src/session.c:10:5: warning: implicit conversion [-Wdeprecated-declarations]'
    foreign = (
        '/opt/foreign/ws/core/src/other.c:10:5: warning: implicit conversion '
        '[-Wdeprecated-declarations]'
    )
    relative_foreign = (
        'something/core/src/other.c:10:5: warning: implicit conversion [-Wdeprecated-declarations]'
    )
    assert farm_warnings.find_own_warnings(own, root) == [own]
    assert farm_warnings.find_own_warnings(foreign, root) == []
    assert farm_warnings.find_own_warnings(relative_foreign, root) == []


def test_the_warning_scan_works_under_a_dotted_checkout_root(tmp_path):
    import farm_warnings

    root = tmp_path / '.worktrees' / '1059-x'
    package = root / 'ros2serial'
    package.mkdir(parents=True)
    (package / 'package.xml').write_text(
        '<?xml version="1.0"?>\n<package format="3">\n  <name>ros2serial</name>\n</package>\n',
        encoding='utf-8',
    )
    assert farm_warnings.own_package_names(str(root)) == {'ros2serial'}
    assert farm_warnings.own_package_dirs(str(root)) == {'ros2serial'}
    manifest = 'Metapackage "ros2serial" must buildtool_depend on catkin'
    assert farm_warnings.find_own_warnings(manifest, str(root)) == [manifest]


def test_the_scan_entry_point_fails_on_hits_and_passes_clean(tmp_path):
    import farm_warnings

    root = _package_tree(tmp_path, 'r2s_bridge')
    hit = tmp_path / 'hit.log'
    hit.write_text(
        'Starting >>> r2s_bridge\n'
        'CMake Deprecation Warning at CMakeLists.txt:8 (cmake_minimum_required):\n',
        encoding='utf-8',
    )
    assert farm_warnings.main(['--root', str(root), str(hit)]) == 1
    clean = tmp_path / 'clean.log'
    clean.write_text('Starting >>> r2s_bridge\n-- no warnings\n', encoding='utf-8')
    assert farm_warnings.main(['--root', str(root), str(clean)]) == 0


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


def test_our_own_builds_treat_warnings_as_errors():
    """Every build our CI configures passes R2S_WERROR=ON to CMake."""
    scripts = (
        'scripts/core-test.sh',
        'scripts/cpp-test.sh',
        'scripts/bridge-test.sh',
        'ports/posix/run.sh',
        'scripts/build-examples.sh',
        'scripts/fuzz-bridge.sh',
        'scripts/bigendian-suite.sh',
        'scripts/coverage-gate.sh',
        'scripts/ament-lint.sh',
        'benchmark/bridge/executor_bench.sh',
        'scripts/run-mutation.sh',
    )
    for script in scripts:
        text = (ROOT / script).read_text(encoding='utf-8')
        assert '-DR2S_WERROR=ON' in text, f'{script} must build with R2S_WERROR=ON'


def test_the_farm_builds_prove_the_default_off_shape():
    """The farm-shaped checks configure without R2S_WERROR, as the farm does."""
    for script in ('scripts/farm-test.sh', 'scripts/isolated-package-build.sh'):
        text = (ROOT / script).read_text(encoding='utf-8')
        assert 'R2S_WERROR' not in text, f'{script} must prove the default configure the farm runs'


def test_every_cmake_build_gates_werror_behind_one_option():
    """Each CMake build adds -Werror only through R2S_WERROR, off by default."""
    import re

    optioned = (
        'core/CMakeLists.txt',
        'cpp/CMakeLists.txt',
        'bridge/r2s_bridge/CMakeLists.txt',
        'ports/posix/CMakeLists.txt',
        'benchmark/bridge/bench_pkg/CMakeLists.txt',
        'examples/r2s_examples/custom_firmware/CMakeLists.txt',
        'examples/cmake_minimal/lib/CMakeLists.txt',
        'gen/tests/golden/custom_firmware/CMakeLists.txt',
    )
    for name in optioned:
        text = (ROOT / name).read_text(encoding='utf-8')
        assert re.search(r'option\(R2S_WERROR.*?OFF', text, re.DOTALL), (
            f'{name} must declare R2S_WERROR off by default'
        )
        for line in text.splitlines():
            assert '-Werror' not in line or 'R2S_WERROR' in line, (
                f'{name} adds a bare -Werror: {line.strip()}'
            )
    framing = (ROOT / 'core' / 'framing' / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert 'R2S_WERROR' in framing, 'framing must follow the core option'
    for line in framing.splitlines():
        assert '-Werror' not in line or 'R2S_WERROR' in line, (
            f'framing adds a bare -Werror: {line.strip()}'
        )
