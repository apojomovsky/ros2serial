# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The rosidl plugin wrapper: generation from `colcon build` in a test package.

`r2s_rosidl` is a thin shell over `r2s-gen generate --layout cmake`: a fixture
package with one custom message plus standard types builds with colcon, and
the generated files exist and are byte-identical to a direct `r2s-gen` run on
the same inputs. A bad `r2s.yaml` fails the build with `r2s-gen`'s message.
Touching a `.srv`, an `.action` or the generator itself regenerates the
sources, two firmware calls share one package, and the default search path
needs no `msg/` directory.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest
from support import checkout_tree

pytestmark = pytest.mark.skipif(
    checkout_tree('rosidl', 'r2s_rosidl') is None,
    reason='no checkout plugin here; an isolated build skips plugin-driven tests',
)

ROOT = Path(__file__).resolve().parents[2]
PACKAGE = ROOT / 'gen'
PLUGIN = ROOT / 'rosidl' / 'r2s_rosidl'

GOOD_CONFIG = """\
node: fw_fixture
topics:
  - name: status
    type: fw_fixture/msg/Custom
    direction: pub
  - name: battery
    type: std_msgs/msg/Float32
    direction: sub
"""

EXPLICIT_CONFIG = """\
node: fw_explicit
topics:
  - name: status
    type: fw_fixture/msg/Custom
    direction: sub
  - name: alive
    type: std_msgs/msg/Bool
    direction: pub
"""

CUSTOM_MSG = """\
float32 temperature
int16 rpm
"""

SRV_CONFIG = """\
node: fw_srv
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
services:
  - name: calibrate
    type: fw_srv/srv/Calibrate
    role: server
"""

CALIBRATE_SRV = """\
int32 order
---
int32 result
"""

CALIBRATE_SRV_TOUCHED = """\
int32 order
int32 extra
---
int32 result
"""

ACTION_CONFIG = """\
node: fw_action
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
actions:
  - name: run
    type: fw_action/action/Run
"""

RUN_ACTION = """\
int32 order
---
int32 sequence
---
int32 partial
"""

RUN_ACTION_TOUCHED = """\
int32 order
int32 extra
---
int32 sequence
---
int32 partial
"""

FW_A_CONFIG = """\
node: fw_a
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
"""

FW_B_CONFIG = """\
node: fw_b
topics:
  - name: alive
    type: std_msgs/msg/Bool
    direction: sub
"""

STD_CONFIG = """\
node: fw_std
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
  - name: alive
    type: std_msgs/msg/Bool
    direction: sub
"""

BAD_CONFIG = """\
node: fw_bad
topics:
  - name: broken
    type: nosuch_pkg/msg/Nope
    direction: pub
"""


def run(command, **kwargs):
    return subprocess.run(command, capture_output=True, text=True, **kwargs)


def distro() -> str | None:
    """Return the ROS distro under test, or None when it cannot be told."""
    name = os.environ.get('ROS_DISTRO', '')
    if name:
        return name
    candidates = (
        sorted(path.name for path in Path('/opt/ros').iterdir() if path.is_dir())
        if Path('/opt/ros').is_dir()
        else []
    )
    if len(candidates) == 1:
        return candidates[0]
    return None


def needs_ros() -> str | None:
    if shutil.which('colcon') is None:
        return 'colcon is not installed'
    if distro() is None:
        return 'no ROS distro can be told'
    return None


def ros_env() -> dict:
    """Return the environment with the underlay sourced, so ament_cmake resolves."""
    name = distro()
    setup = Path(f'/opt/ros/{name}/setup.bash')
    if 'AMENT_PREFIX_PATH' not in os.environ and setup.is_file():
        sourced = run(['bash', '-c', f'source {setup} && env'], cwd='/tmp')
        assert sourced.returncode == 0, sourced.stderr
        env = dict(os.environ)
        for line in sourced.stdout.splitlines():
            key, _, value = line.partition('=')
            if key in (
                'AMENT_PREFIX_PATH',
                'CMAKE_PREFIX_PATH',
                'PATH',
                'PYTHONPATH',
                'ROS_DISTRO',
            ):
                env[key] = value
        return env
    return dict(os.environ)


def package_sources(workspace: Path) -> Path:
    """Copy the generator and the plugin into the workspace sources."""
    src = workspace / 'src'
    package = src / 'r2s_gen'
    shutil.copytree(
        PACKAGE,
        package,
        ignore=shutil.ignore_patterns('__pycache__', '*.egg-info', 'build'),
    )
    plugin = src / 'r2s_rosidl'
    shutil.copytree(PLUGIN, plugin, ignore=shutil.ignore_patterns('__pycache__'))
    return src


def write_fixture(
    src: Path,
    name: str,
    config: str,
    with_msg: bool,
    call: str = 'r2s_generate_firmware(CONFIG r2s.yaml)',
    srv: tuple[str, str] | None = None,
    action: tuple[str, str] | None = None,
) -> Path:
    """Write a firmware package calling r2s_generate_firmware, returning its directory."""
    package = src / name
    package.mkdir(parents=True)
    (package / 'r2s.yaml').write_text(config, encoding='utf-8')
    if with_msg:
        (package / 'msg').mkdir()
        (package / 'msg' / 'Custom.msg').write_text(CUSTOM_MSG, encoding='utf-8')
    if srv is not None:
        stem, text = srv
        (package / 'srv').mkdir()
        (package / 'srv' / f'{stem}.srv').write_text(text, encoding='utf-8')
    if action is not None:
        stem, text = action
        (package / 'action').mkdir()
        (package / 'action' / f'{stem}.action').write_text(text, encoding='utf-8')
    (package / 'package.xml').write_text(
        f"""\
<?xml version="1.0"?>
<package format="3">
  <name>{name}</name>
  <version>0.1.0</version>
  <description>Fixture firmware package for the r2s_rosidl test.</description>
  <maintainer email="apojomovsky@gmail.com">Alexis Pojomovsky</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>r2s_rosidl</buildtool_depend>
  <depend>std_msgs</depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
""",
        encoding='utf-8',
    )
    (package / 'CMakeLists.txt').write_text(
        f"""\
cmake_minimum_required(VERSION 3.22)
project({name})
find_package(ament_cmake REQUIRED)
find_package(r2s_rosidl REQUIRED)
{call}
ament_package()
""",
        encoding='utf-8',
    )
    return package


def colcon_build(workspace: Path, *packages: str):
    """Build packages (with their dependencies) in the workspace, returning the result."""
    return run(
        [
            'colcon',
            '--log-base',
            str(workspace / 'log'),
            'build',
            '--base-paths',
            str(workspace / 'src'),
            '--build-base',
            str(workspace / 'build'),
            '--install-base',
            str(workspace / 'install'),
            '--packages-up-to',
            *packages,
            '--event-handlers',
            'console_direct+',
        ],
        cwd=workspace,
        env=ros_env(),
    )


def generated_files(out: Path) -> dict[str, bytes]:
    """Collect the three cmake-layout files the wrapper writes under `out`."""
    return {
        name: (out / name).read_bytes()
        for name in ('r2s_generated.h', 'r2s_generated.c', 'CMakeLists.txt')
    }


def check_wrapped_matches_direct(
    tmp_path: Path, workspace: Path, fixture: Path, out: Path, msg_path: Path
) -> None:
    """Check the wrapper output exists and is byte-identical to a direct r2s-gen run."""
    try:
        wrapped = generated_files(out)
    except FileNotFoundError as error:
        pytest.fail(f'the wrapper generated nothing: {error}')
    assert all(wrapped.values())

    script = next((workspace / 'install' / 'r2s_gen' / 'lib').glob('python*/site-packages'))
    program = workspace / 'install' / 'r2s_gen' / 'lib' / 'r2s_gen' / 'r2s-gen'
    config = str(fixture / 'r2s.yaml')
    direct_dir = tmp_path / f'direct-{fixture.name}'
    direct = run(
        [
            sys.executable,
            str(program),
            'generate',
            '--config',
            config,
            '--out',
            str(direct_dir),
            '--layout',
            'cmake',
            '--msg-path',
            str(msg_path),
        ],
        env={**ros_env(), 'PYTHONPATH': str(script)},
    )
    assert direct.returncode == 0, direct.stdout + direct.stderr
    for name, text in wrapped.items():
        assert (direct_dir / name).read_bytes() == text


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_generates_firmware_sources(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    fixture = write_fixture(src, 'fw_fixture', GOOD_CONFIG, with_msg=True)

    built = colcon_build(workspace, 'fw_fixture')

    assert built.returncode == 0, built.stdout + built.stderr
    check_wrapped_matches_direct(
        tmp_path,
        workspace,
        fixture,
        workspace / 'build' / 'fw_fixture' / 'r2s_generated',
        src,
    )


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_honors_explicit_paths(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    write_fixture(src, 'fw_fixture', GOOD_CONFIG, with_msg=True)
    fixture = write_fixture(
        src,
        'fw_explicit',
        EXPLICIT_CONFIG,
        with_msg=False,
        call='r2s_generate_firmware(CONFIG r2s.yaml MSG_PATHS .. OUTPUT_DIR custom_out)',
    )

    built = colcon_build(workspace, 'fw_explicit')

    assert built.returncode == 0, built.stdout + built.stderr
    check_wrapped_matches_direct(
        tmp_path,
        workspace,
        fixture,
        workspace / 'build' / 'fw_explicit' / 'custom_out',
        src,
    )


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_covers_a_package_without_local_messages(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    fixture = write_fixture(src, 'fw_std', STD_CONFIG, with_msg=False)

    built = colcon_build(workspace, 'fw_std')

    assert built.returncode == 0, built.stdout + built.stderr
    check_wrapped_matches_direct(
        tmp_path,
        workspace,
        fixture,
        workspace / 'build' / 'fw_std' / 'r2s_generated',
        src,
    )


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_fails_on_a_bad_config(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    write_fixture(src, 'fw_bad', BAD_CONFIG, with_msg=False)

    built = colcon_build(workspace, 'fw_bad')

    assert built.returncode != 0
    assert 'r2s-gen: error:' in built.stdout + built.stderr


def resolved_generator(workspace: Path, package: str) -> Path:
    """Return the r2s-gen program the package build resolved, from its CMake cache."""
    cache = workspace / 'build' / package / 'CMakeCache.txt'
    for line in cache.read_text(encoding='utf-8').splitlines():
        name, _, value = line.partition('=')
        if name == 'R2S_GEN_EXECUTABLE:FILEPATH':
            program = Path(value)
            assert program.is_file(), f'build resolved a missing r2s-gen at {program}'
            return program
    raise AssertionError(f'{package} build resolved no r2s-gen program')


def cmake_build_tool() -> str | None:
    """Return a build tool cmake can drive here, or None when there is none."""
    for tool in ('ninja', 'make'):
        if shutil.which(tool) is not None:
            return tool
    return None


def needs_cmake() -> str | None:
    """Return why a plain cmake build cannot run here, or None when it can."""
    if shutil.which('cmake') is None:
        return 'cmake is not installed'
    if cmake_build_tool() is None:
        return 'neither ninja nor make is installed'
    return None


@pytest.mark.skipif(needs_cmake() is not None, reason=needs_cmake() or 'no cmake here')
def test_cmake_build_is_steady_without_changes(tmp_path):
    package = tmp_path / 'fw_steady'
    package.mkdir()
    (package / 'r2s.yaml').write_text(STD_CONFIG, encoding='utf-8')
    wrapper = package / 'r2s_gen_wrapper.py'
    wrapper.write_text(
        'import sys\n'
        f'sys.path.insert(0, {str(PACKAGE)!r})\n'
        'from r2s_gen import cli\n'
        'sys.exit(cli.main())\n',
        encoding='utf-8',
    )
    (package / 'CMakeLists.txt').write_text(
        'cmake_minimum_required(VERSION 3.22)\n'
        'project(fw_steady)\n'
        f'include({PLUGIN}/cmake/r2s_generate_firmware.cmake)\n'
        'r2s_generate_firmware(CONFIG r2s.yaml)\n',
        encoding='utf-8',
    )

    build = package / 'build'
    generator = {'ninja': 'Ninja', 'make': 'Unix Makefiles'}[cmake_build_tool()]
    configured = run(
        [
            'cmake',
            '-S',
            str(package),
            '-B',
            str(build),
            '-G',
            generator,
            f'-DR2S_GEN_EXECUTABLE={wrapper}',
            f'-DPython3_EXECUTABLE={sys.executable}',
        ],
        cwd=package,
    )
    assert configured.returncode == 0, configured.stdout + configured.stderr
    assert (build / 'r2s_generated.d').is_file() is False

    first = run(['cmake', '--build', str(build)], cwd=package)
    assert first.returncode == 0, first.stdout + first.stderr
    outputs = [
        build / 'r2s_generated' / name
        for name in ('r2s_generated.h', 'r2s_generated.c', 'CMakeLists.txt')
    ]
    assert (build / 'r2s_generated.d').is_file()
    before = [output.stat().st_mtime for output in outputs]

    second = run(['cmake', '--build', str(build)], cwd=package)
    assert second.returncode == 0, second.stdout + second.stderr
    for output, stamp in zip(outputs, before, strict=True):
        assert output.stat().st_mtime == stamp

    old = 1_000_000_000
    for output in outputs:
        os.utime(output, (old, old))
    (package / 'r2s.yaml').write_text(STD_CONFIG, encoding='utf-8')
    third = run(['cmake', '--build', str(build)], cwd=package)
    assert third.returncode == 0, third.stdout + third.stderr
    for output in outputs:
        assert output.stat().st_mtime > old


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_regenerates_after_a_srv_change(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    write_fixture(src, 'fw_srv', SRV_CONFIG, with_msg=False, srv=('Calibrate', CALIBRATE_SRV))

    built = colcon_build(workspace, 'fw_srv')
    assert built.returncode == 0, built.stdout + built.stderr
    header = workspace / 'build' / 'fw_srv' / 'r2s_generated' / 'r2s_generated.h'
    assert 'extra' not in header.read_text(encoding='utf-8')

    (src / 'fw_srv' / 'srv' / 'Calibrate.srv').write_text(CALIBRATE_SRV_TOUCHED, encoding='utf-8')
    rebuilt = colcon_build(workspace, 'fw_srv')

    assert rebuilt.returncode == 0, rebuilt.stdout + rebuilt.stderr
    assert 'extra' in header.read_text(encoding='utf-8')


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_regenerates_after_an_action_change(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    write_fixture(src, 'fw_action', ACTION_CONFIG, with_msg=False, action=('Run', RUN_ACTION))

    built = colcon_build(workspace, 'fw_action')
    assert built.returncode == 0, built.stdout + built.stderr
    header = workspace / 'build' / 'fw_action' / 'r2s_generated' / 'r2s_generated.h'
    assert 'extra' not in header.read_text(encoding='utf-8')

    (src / 'fw_action' / 'action' / 'Run.action').write_text(RUN_ACTION_TOUCHED, encoding='utf-8')
    rebuilt = colcon_build(workspace, 'fw_action')

    assert rebuilt.returncode == 0, rebuilt.stdout + rebuilt.stderr
    assert 'extra' in header.read_text(encoding='utf-8')


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_regenerates_after_the_generator_changes(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    write_fixture(src, 'fw_fixture', GOOD_CONFIG, with_msg=True)

    built = colcon_build(workspace, 'fw_fixture')
    assert built.returncode == 0, built.stdout + built.stderr
    outputs = [
        workspace / 'build' / 'fw_fixture' / 'r2s_generated' / name
        for name in ('r2s_generated.h', 'r2s_generated.c', 'CMakeLists.txt')
    ]
    # Colcon reinstalls the workspace generator on every build, so a quiet
    # rebuild is never steady here; stamping the outputs newer than the config
    # leaves the touched generator as the only rebuild trigger. Touch the
    # executable the build resolved: an outer install earlier on the prefix
    # path shadows the workspace copy, as in the farm job.
    now = time.time()
    for output in outputs:
        os.utime(output, (now, now))

    program = resolved_generator(workspace, 'fw_fixture')
    os.utime(program, None)
    rebuilt = colcon_build(workspace, 'fw_fixture')

    assert rebuilt.returncode == 0, rebuilt.stdout + rebuilt.stderr
    states = {str(output): output.stat().st_mtime for output in outputs}
    assert all(mtime > now for mtime in states.values()), (
        f'r2s-gen resolved to {program} (mtime {program.stat().st_mtime}); '
        f'outputs stamped at {now}: {states}\n' + rebuilt.stdout[-4000:]
    )


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_supports_two_firmwares_in_one_package(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    fixture = write_fixture(
        src,
        'fw_two',
        FW_A_CONFIG,
        with_msg=False,
        call=(
            'r2s_generate_firmware(CONFIG r2s_a.yaml OUTPUT_DIR fw_a/r2s_generated)\n'
            'r2s_generate_firmware(CONFIG r2s_b.yaml OUTPUT_DIR fw_b/r2s_generated)'
        ),
    )
    (fixture / 'r2s_a.yaml').write_text(FW_A_CONFIG, encoding='utf-8')
    (fixture / 'r2s_b.yaml').write_text(FW_B_CONFIG, encoding='utf-8')
    os.remove(fixture / 'r2s.yaml')

    built = colcon_build(workspace, 'fw_two')

    assert built.returncode == 0, built.stdout + built.stderr
    header_a = (
        workspace / 'build' / 'fw_two' / 'fw_a' / 'r2s_generated' / 'r2s_generated.h'
    ).read_text(encoding='utf-8')
    header_b = (
        workspace / 'build' / 'fw_two' / 'fw_b' / 'r2s_generated' / 'r2s_generated.h'
    ).read_text(encoding='utf-8')
    assert 'r2s_a.yaml' in header_a
    assert 'r2s_b.yaml' in header_b
    assert header_a != header_b


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_rejects_two_firmwares_sharing_an_output_dir(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    fixture = write_fixture(
        src,
        'fw_dup',
        FW_A_CONFIG,
        with_msg=False,
        call=(
            'r2s_generate_firmware(CONFIG r2s_a.yaml OUTPUT_DIR shared)\n'
            'r2s_generate_firmware(CONFIG r2s_b.yaml OUTPUT_DIR shared)'
        ),
    )
    (fixture / 'r2s_a.yaml').write_text(FW_A_CONFIG, encoding='utf-8')
    (fixture / 'r2s_b.yaml').write_text(FW_B_CONFIG, encoding='utf-8')
    os.remove(fixture / 'r2s.yaml')

    built = colcon_build(workspace, 'fw_dup')

    assert built.returncode != 0
    assert 'give each call its own' in built.stdout + built.stderr


@pytest.mark.skipif(needs_ros() is not None, reason=needs_ros() or 'no ROS underlay')
def test_colcon_build_resolves_interfaces_without_a_msg_directory(tmp_path):
    workspace = tmp_path / 'ws'
    src = package_sources(workspace)
    write_fixture(src, 'fw_srv', SRV_CONFIG, with_msg=False, srv=('Calibrate', CALIBRATE_SRV))

    built = colcon_build(workspace, 'fw_srv')

    assert built.returncode == 0, built.stdout + built.stderr
    header = (workspace / 'build' / 'fw_srv' / 'r2s_generated' / 'r2s_generated.h').read_text(
        encoding='utf-8'
    )
    assert 'fw_srv__srv__Calibrate_Request' in header
