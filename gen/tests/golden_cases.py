# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The golden inputs every golden test and the refresh tool share.

Each case lives here once: the type tables, the descriptor roots, the
topic and action/service texts, and the user action and service texts.
Tests import the tables for their golden comparisons and
`tools/refresh_generated.py` imports the same tables to rewrite the
golden files, so a drift between the two fails the orphan test instead
of shipping stale bytes. `golden_files` names every file the cases pin
under `gen/tests/golden`, and `bundle_frame` derives the frame limit
the bundled library emits, so the capacity report never hard-codes it.
"""

from __future__ import annotations

import re
from pathlib import Path

HEADER_BOUNDS = {'std_msgs/msg/Header.frame_id': 24}
STAMPED_BOUNDS = {
    **HEADER_BOUNDS,
    'geometry_msgs/msg/TransformStamped.child_frame_id': 24,
}
TF_BOUNDS = {
    **HEADER_BOUNDS,
    'geometry_msgs/msg/TransformStamped.child_frame_id': 24,
    'tf2_msgs/msg/TFMessage.transforms': 4,
}
JOINT_STATE_BOUNDS = {
    **HEADER_BOUNDS,
    'sensor_msgs/msg/JointState.name': [4, 12],
    'sensor_msgs/msg/JointState.position': 4,
    'sensor_msgs/msg/JointState.velocity': 4,
    'sensor_msgs/msg/JointState.effort': 4,
}

TYPES_CASES = (
    ('std_msgs/msg/Float32', {}, 'float32.h'),
    ('geometry_msgs/msg/Transform', {}, 'transform.h'),
    ('geometry_msgs/msg/TransformStamped', STAMPED_BOUNDS, 'transform_stamped.h'),
    ('geometry_msgs/msg/Twist', {}, 'twist.h'),
    ('std_msgs/msg/Header', HEADER_BOUNDS, 'header.h'),
    ('tf2_msgs/msg/TFMessage', TF_BOUNDS, 'tf_message.h'),
    ('sensor_msgs/msg/JointState', JOINT_STATE_BOUNDS, 'joint_state.h'),
    ('sensor_msgs/msg/Imu', HEADER_BOUNDS, 'imu.h'),
    ('sensor_msgs/msg/Range', HEADER_BOUNDS, 'range.h'),
)

DESCRIPTOR_ROOTS = ('std_msgs/msg/Float32', 'geometry_msgs/msg/Twist')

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

ACTION_NAME = 'tf2_msgs/action/LookupTransform'
ACTION_BOUNDS = {
    'tf2_msgs/action/LookupTransform_Goal.target_frame': 16,
    'tf2_msgs/action/LookupTransform_Goal.source_frame': 16,
    'tf2_msgs/action/LookupTransform_Goal.fixed_frame': 16,
    'tf2_msgs/msg/TF2Error.error_string': 16,
    'std_msgs/msg/Header.frame_id': 16,
    'geometry_msgs/msg/TransformStamped.child_frame_id': 16,
}
ACTION_ROOTS = (
    'tf2_msgs/action/LookupTransform_Goal',
    'tf2_msgs/action/LookupTransform_Result',
    'tf2_msgs/action/LookupTransform_Feedback',
)

SPIN_ACTION_NAME = 'demo_msgs/action/Spin'
SPIN_ACTION_TEXT = 'int32 order\n---\nint32[] sequence\n---\nint32[] partial_sequence\n'
SPIN_USER_ROOTS = (
    'demo_msgs/action/Spin_Goal',
    'demo_msgs/action/Spin_Result',
    'demo_msgs/action/Spin_Feedback',
)
SPIN_USER_BOUNDS = {
    'demo_msgs/action/Spin_Result.sequence': 4,
    'demo_msgs/action/Spin_Feedback.partial_sequence': 4,
}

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
SPIN_SERVICE_TEXT = 'int32 order\n---\nint32[] sequence\n'
TIME_MESSAGE_TEXT = 'int32 sec\nuint32 nanosec\n'

BUNDLE_GOLDENS = (
    'library.properties',
    'r2s_bundled.c',
    'r2s_bundled.h',
    'r2s_config.h',
    'r2s_sources.txt',
    'ros2serial.h',
    'ros2serial.hpp',
)

CUSTOM_FIRMWARE_GOLDENS = (
    'CMakeLists.txt',
    'r2s_generated.c',
    'r2s_generated.h',
    'r2s_sources.txt',
)

LAYOUTS_GOLDENS = (
    'generate_help.txt',
    'library.json',
    'library.properties',
)


def bundle_frame(distro: str = 'jazzy') -> int:
    """The frame limit the bundled library emits, overhead included."""
    from r2s_gen import bundle

    text = bundle.bundle(distro)['src/r2s_config.h']
    match = re.search(r'#define R2S_MAX_FRAME (\d+)u', text)
    if match is None:
        raise ValueError('the bundled config names no R2S_MAX_FRAME')
    return int(match.group(1))


def golden_files() -> tuple[str, ...]:
    """Every file under `gen/tests/golden` the cases pin, relative to it."""
    from r2s_gen import bundle

    names: list[str] = []
    names += [f'types/{golden}' for _, _, golden in TYPES_CASES]
    names += ['actions/lookup_transform.hpp', 'actions/spin.hpp']
    names += ['actions_emit/actions.h', 'actions_emit/actions.c']
    names += [f'bundle/{name}' for name in BUNDLE_GOLDENS]
    names += [f'custom_firmware/{name}' for name in CUSTOM_FIRMWARE_GOLDENS]
    names += ['descriptors/float32_twist.c']
    names += [f'layouts/{name}' for name in LAYOUTS_GOLDENS]
    names += [f'limits/{distro}.txt' for distro in bundle.DISTROS]
    names += ['services/services.h', 'services/services.c']
    names += ['topics/posix.h', 'topics/posix.c']
    return tuple(sorted(names))


def golden_root() -> Path:
    """The golden directory beside this module."""
    return Path(__file__).parent / 'golden'
