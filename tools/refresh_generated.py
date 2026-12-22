#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Regenerate every version-stamped generated file in the tree.

The emitted banners carry the generator version, so a version bump without
this step leaves the golden files, the example libraries and the posix
sources behind. `make regen` runs this for developers; scripts/release.sh
runs it as part of the cut. Each group mirrors its golden test's inputs, so
a drift between this script and the tests fails the suite.
"""

import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'gen'))

from r2s_gen import actions  # noqa: E402
from r2s_gen import bounds  # noqa: E402
from r2s_gen import bundle  # noqa: E402
from r2s_gen import config  # noqa: E402
from r2s_gen import cpp  # noqa: E402
from r2s_gen import descriptors  # noqa: E402
from r2s_gen import emit  # noqa: E402
from r2s_gen import layouts  # noqa: E402
from r2s_gen import limits  # noqa: E402
from r2s_gen import msgs  # noqa: E402
from r2s_gen import services  # noqa: E402
from r2s_gen import topics  # noqa: E402
from r2s_gen.bounds import ResolvedMessage  # noqa: E402

GOLDEN = ROOT / 'gen' / 'tests' / 'golden'
EXAMPLES = ROOT / 'examples'
POSIX = ROOT / 'ports' / 'posix'
CPP = ROOT / 'cpp'

HEADER_BOUNDS = {'std_msgs/msg/Header.frame_id': 24}
TF_BOUNDS = {
    **HEADER_BOUNDS,
    'geometry_msgs/msg/TransformStamped.child_frame_id': 24,
    'tf2_msgs/msg/TFMessage.transforms': 4,
}
STAMPED_BOUNDS = {
    **HEADER_BOUNDS,
    'geometry_msgs/msg/TransformStamped.child_frame_id': 24,
}
TYPES_CASES = [
    ('std_msgs/msg/Float32', {}, 'float32.h'),
    ('geometry_msgs/msg/Transform', {}, 'transform.h'),
    ('geometry_msgs/msg/TransformStamped', STAMPED_BOUNDS, 'transform_stamped.h'),
    ('geometry_msgs/msg/Twist', {}, 'twist.h'),
    ('std_msgs/msg/Header', HEADER_BOUNDS, 'header.h'),
    ('tf2_msgs/msg/TFMessage', TF_BOUNDS, 'tf_message.h'),
    (
        'sensor_msgs/msg/JointState',
        {
            **HEADER_BOUNDS,
            'sensor_msgs/msg/JointState.name': [4, 12],
            'sensor_msgs/msg/JointState.position': 4,
            'sensor_msgs/msg/JointState.velocity': 4,
            'sensor_msgs/msg/JointState.effort': 4,
        },
        'joint_state.h',
    ),
    ('sensor_msgs/msg/Imu', HEADER_BOUNDS, 'imu.h'),
    ('sensor_msgs/msg/Range', HEADER_BOUNDS, 'range.h'),
]
DESCRIPTOR_ROOTS = ['std_msgs/msg/Float32', 'geometry_msgs/msg/Twist']

TOPICS_TEXT = """\
node: r2s_posix
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
  - name: cmd_vel
    type: geometry_msgs/msg/Twist
    direction: sub
  - name: log_text
    type: std_msgs/msg/String
    direction: pub
bounds:
  std_msgs/msg/String.data: 8
"""


def _write(path: Path, text: str) -> bool:
    """Write the regenerated file, reporting whether it changed."""
    try:
        old = path.read_text(encoding='utf-8')
    except OSError:
        old = None
    if old == text:
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    return True


def _resolve(loaded: config.Config) -> tuple[msgs.MessageRepository, dict[str, ResolvedMessage]]:
    # The snapshots carry no services, so service definitions resolve from
    # the installed distro, the same source the firmware's distro reads.
    prefixes = [
        Path(entry) for entry in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if entry
    ]
    repository = msgs.MessageRepository(ament_prefix_path=prefixes, distro=loaded.distro)
    roots = (
        [topic.type_name for topic in loaded.topics]
        + services.roots(loaded)
        + actions.roots(loaded)
    )
    return repository, bounds.resolve(repository, roots, bounds=dict(loaded.bounds))


def _refresh_types() -> bool:
    changed = False
    for type_name, bound_map, golden in TYPES_CASES:
        resolved = bounds.resolve(msgs.MessageRepository(), [type_name], bounds=bound_map)
        changed |= _write(GOLDEN / 'types' / golden, emit.emit_types(resolved))
    return changed


ACTION_BOUNDS = {
    'tf2_msgs/action/LookupTransform_Goal.target_frame': 16,
    'tf2_msgs/action/LookupTransform_Goal.source_frame': 16,
    'tf2_msgs/action/LookupTransform_Goal.fixed_frame': 16,
    'tf2_msgs/msg/TF2Error.error_string': 16,
    'std_msgs/msg/Header.frame_id': 16,
    'geometry_msgs/msg/TransformStamped.child_frame_id': 16,
}
ACTION_ROOTS = [
    'tf2_msgs/action/LookupTransform_Goal',
    'tf2_msgs/action/LookupTransform_Result',
    'tf2_msgs/action/LookupTransform_Feedback',
]


def _refresh_actions() -> bool:
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ACTION_ROOTS, bounds=ACTION_BOUNDS)
    actions = GOLDEN / 'actions'
    changed = _write(
        actions / 'lookup_transform.hpp',
        cpp.emit_action_hpp(
            resolved,
            'tf2_msgs/action/LookupTransform',
            repository,
            bundle.banner(bundle.bundled_library()),
        ),
    )
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp) / 'messages'
        action_dir = root / 'demo_msgs' / 'action'
        action_dir.mkdir(parents=True)
        (action_dir / 'Spin.action').write_text(
            'int32 order\n---\nint32[] sequence\n---\nint32[] partial_sequence\n', encoding='utf-8'
        )
        user_repo = msgs.MessageRepository(msg_paths=[root])
        user_roots = [
            'demo_msgs/action/Spin_Goal',
            'demo_msgs/action/Spin_Result',
            'demo_msgs/action/Spin_Feedback',
        ]
        user_resolved = bounds.resolve(
            user_repo,
            user_roots,
            bounds={
                'demo_msgs/action/Spin_Result.sequence': 4,
                'demo_msgs/action/Spin_Feedback.partial_sequence': 4,
            },
        )
        changed |= _write(
            actions / 'spin.hpp',
            cpp.emit_action_hpp(
                user_resolved,
                'demo_msgs/action/Spin',
                user_repo,
                bundle.banner(bundle.bundled_library()),
            ),
        )
    return changed


def _refresh_descriptors() -> bool:
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, DESCRIPTOR_ROOTS, bounds={})
    table = descriptors.build(resolved, DESCRIPTOR_ROOTS)
    return _write(GOLDEN / 'descriptors' / 'float32_twist.c', descriptors.emit_c(table))


def _load_text(text: str) -> config.Config:
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'r2s.yaml'
        path.write_text(text, encoding='utf-8')
        return config.load(path)


ACTION_EMIT_TEXT = """\
node: base_controller
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
actions:
  - name: spin
    type: tf2_msgs/action/LookupTransform
bounds:
  tf2_msgs/action/LookupTransform_Goal.target_frame: 16
  tf2_msgs/action/LookupTransform_Goal.source_frame: 16
  tf2_msgs/action/LookupTransform_Goal.fixed_frame: 16
  tf2_msgs/msg/TF2Error.error_string: 16
  std_msgs/msg/Header.frame_id: 16
  geometry_msgs/msg/TransformStamped.child_frame_id: 16
"""


def _refresh_action_emit() -> bool:
    loaded = _load_text(ACTION_EMIT_TEXT)
    repository = msgs.MessageRepository(distro=loaded.distro)
    resolved = bounds.resolve(
        repository,
        [topic.type_name for topic in loaded.topics] + actions.roots(loaded),
        bounds=dict(loaded.bounds),
    )
    table = actions.build(loaded, resolved, repository)
    target = GOLDEN / 'actions_emit'
    changed = _write(target / 'actions.h', actions.emit_h(table))
    changed |= _write(target / 'actions.c', actions.emit_c(table))
    return changed


SERVICE_EMIT_TEXT = """\
node: base_controller
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
services:
  - name: reset
    type: demo_srvs/srv/Spin
    role: server
  - name: trigger
    type: demo_srvs/srv/Spin
    role: client
bounds:
  demo_srvs/srv/Spin_Response.sequence: 4
"""
SPIN_SERVICE = 'int32 order\n---\nint32[] sequence\n'
TIME_MESSAGE = 'int32 sec\nuint32 nanosec\n'


def _write_type(root: Path, type_name: str, text: str) -> None:
    package, kind, name = type_name.split('/')
    path = root / package / kind / f'{name}.{kind}'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')


def _refresh_service_emit() -> bool:
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        _write_type(root, 'demo_srvs/srv/Spin', SPIN_SERVICE)
        _write_type(root, 'builtin_interfaces/msg/Time', TIME_MESSAGE)
        config_path = root / 'r2s.yaml'
        config_path.write_text(SERVICE_EMIT_TEXT, encoding='utf-8')
        loaded = config.load(config_path)
        repository = msgs.MessageRepository(msg_paths=[root], distro=loaded.distro)
        resolved = bounds.resolve(
            repository,
            [topic.type_name for topic in loaded.topics] + services.roots(loaded),
            bounds=dict(loaded.bounds),
        )
        table = services.build(loaded, resolved, repository)
    target = GOLDEN / 'services'
    changed = _write(target / 'services.h', services.emit_h(table))
    changed |= _write(target / 'services.c', services.emit_c(table))
    return changed


def _refresh_topics() -> bool:
    loaded = _load_text(TOPICS_TEXT)
    repository, resolved = _resolve(loaded)
    header, source = topics.generate(loaded, resolved, repository)
    changed = _write(GOLDEN / 'topics' / 'posix.h', header)
    changed |= _write(GOLDEN / 'topics' / 'posix.c', source)
    return changed


def _refresh_bundle() -> bool:
    changed = False
    for name, text in bundle.bundle().items():
        if name == 'library.properties':
            changed |= _write(GOLDEN / 'bundle' / name, text)
        elif name == 'src/r2s_config.h':
            # The limits header belongs to the staged library alone. cpp/ is
            # the C++ layer's include root, which other builds put on their
            # path with no limits of their own, so a copy here would configure
            # them behind their back (the PIC tier S build).
            changed |= _write(GOLDEN / 'bundle' / Path(name).name, text)
        elif name in (
            'src/ros2serial.h',
            'src/ros2serial.hpp',
            'src/r2s_bundled.h',
            'src/r2s_bundled.c',
        ):
            changed |= _write(GOLDEN / 'bundle' / Path(name).name, text)
            if name != 'src/r2s_bundled.c':
                changed |= _write(CPP / 'include' / Path(name).name, text)
        else:
            target = CPP / 'include' / Path(name).relative_to('src')
            changed |= _write(target, text)
    return changed


def _refresh_layouts() -> bool:
    config_path = EXAMPLES / 'cmake_minimal' / 'r2s.yaml'
    loaded = config.load(config_path)
    repository, resolved = _resolve(loaded)
    files = layouts.generate(loaded, resolved, repository, 'arduino', source=config_path.name)
    changed = _write(GOLDEN / 'layouts' / 'library.properties', files['library.properties'])
    pio_files = layouts.generate(
        loaded, resolved, repository, 'platformio', source=config_path.name
    )
    changed |= _write(GOLDEN / 'layouts' / 'library.json', pio_files['library.json'])
    return changed


def _refresh_example(name: str, layout: str) -> bool:
    loaded = config.load(EXAMPLES / name / 'r2s.yaml')
    repository, resolved = _resolve(loaded)
    changed = False
    for rel, text in layouts.generate(loaded, resolved, repository, layout).items():
        changed |= _write(EXAMPLES / name / 'lib' / rel, text)
    return changed


def _refresh_custom_example() -> bool:
    """The custom-interface example's pair, pinned under the goldens.

    The example's types come from the package beside it, so the repository
    resolves them from `examples/` before the snapshots.
    """
    config_path = EXAMPLES / 'r2s_examples' / 'custom_firmware' / 'r2s.yaml'
    loaded = config.load(config_path)
    prefixes = [
        Path(entry) for entry in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if entry
    ]
    repository = msgs.MessageRepository(
        msg_paths=[EXAMPLES], ament_prefix_path=prefixes, distro=loaded.distro
    )
    roots = (
        [topic.type_name for topic in loaded.topics]
        + services.roots(loaded)
        + actions.roots(loaded)
    )
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    target = GOLDEN / 'custom_firmware'
    changed = False
    for rel, text in layouts.generate(
        loaded, resolved, repository, 'cmake', source=config_path.name
    ).items():
        changed |= _write(target / rel, text)
    return changed


def _refresh_posix() -> bool:
    loaded = config.load(POSIX / 'r2s.yaml')
    repository, resolved = _resolve(loaded)
    header, source = topics.generate(loaded, resolved, repository)
    changed = _write(POSIX / 'src' / 'r2s_generated.h', header)
    changed |= _write(POSIX / 'src' / 'r2s_generated.c', source)
    return changed


def _refresh_limits() -> bool:
    target = GOLDEN / 'limits'
    changed = False
    for distro in bundle.DISTROS:
        changed |= _write(target / f'{distro}.txt', limits.table(distro))
    return changed


def _refresh_all() -> list[str]:
    """Run every refresh group, returning the names of the groups that changed."""
    groups = []
    if _refresh_types():
        groups.append('types')
    if _refresh_actions():
        groups.append('actions')
    if _refresh_action_emit():
        groups.append('actions_emit')
    if _refresh_descriptors():
        groups.append('descriptors')
    if _refresh_service_emit():
        groups.append('services')
    if _refresh_topics():
        groups.append('topics')
    if _refresh_bundle():
        groups.append('bundle')
    if _refresh_limits():
        groups.append('limits')
    if _refresh_layouts():
        groups.append('layouts')
    if _refresh_example('cmake_minimal', 'cmake'):
        groups.append('cmake_minimal')
    if _refresh_custom_example():
        groups.append('custom_firmware')
    if _refresh_posix():
        groups.append('posix')
    return groups


def main() -> int:
    changed = _refresh_all()
    if changed:
        print(f'regen: changed {" ".join(changed)}')
    else:
        print('regen: no changes')
    return 0


if __name__ == '__main__':
    sys.exit(main())
