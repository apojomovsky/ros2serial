# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Wire frame sizing: the largest decoded frame a build must hold.

Every frame on the wire is the topic byte, the sequence byte, the system
payload and the two CRC bytes (spec/protocol.md, [FRM-2]), so a decoded
frame is its system payload plus `FRAME_OVERHEAD`. `frame_need` returns the
largest decoded frame a configuration can send or receive: topic payloads,
the HELLO and TOPIC announces, and the service and action declares, calls,
goals, results and feedbacks with their fixed per-opcode header bytes. Both
`generate` and `bundle` size `R2S_MAX_FRAME` from it, so the two routes
agree on one set of numbers.
"""

from __future__ import annotations

from collections.abc import Mapping
from collections.abc import Sequence

from r2s_gen import descriptors
from r2s_gen.bounds import ResolvedMessage
from r2s_gen.msgs import check_depth

# A decoded frame around its system payload ([FRM-2]).
FRAME_OVERHEAD = 4
# The largest decoded frame the wire carries ([FRM-9]).
FRAME_LIMIT = 65277

# Fixed system-payload bytes before the variable part of each frame, from
# the opcode tables in spec/protocol.md, sections 7.1, 7.2, 7.8 and 7.9.
HELLO_FIXED = 20
TOPIC_FIXED = 12
SVC_DECLARE_FIXED = 11
ACT_DECLARE_FIXED = 10
SVC_CALL_FIXED = 4
ACT_GOAL_FIXED = 4
ACT_RESULT_FIXED = 4
ACT_FEEDBACK_FIXED = 3


def varint_len(value: int) -> int:
    """Return the wire bytes of the varint encoding `value`."""
    if value < 128:
        return 1
    if value < 16384:
        return 2
    return 3


def string_wire_size(text: str) -> int:
    """Return the wire bytes of `text`: its length varint and its bytes."""
    return varint_len(len(text)) + len(text)


def payload_size(
    resolved: Mapping[str, ResolvedMessage], name: str, narrow: bool, memo: dict, depth: int = 0
) -> int:
    """Return the largest wire payload of `name`: bounds, not values, set the size."""
    key = (name, narrow)
    if key not in memo:
        check_depth(depth, name)
        memo[key] = sum(
            _field_wire(resolved, field, narrow, memo, depth + 1)
            for field in resolved[name].fields
        )
    return memo[key]


def _field_wire(
    resolved: Mapping[str, ResolvedMessage], field, narrow: bool, memo: dict, depth: int = 0
) -> int:
    if field.type_name == 'string':
        element = varint_len(field.string_bound) + field.string_bound
    elif field.type_name in descriptors._ELEMENT_BYTES:
        element = descriptors._ELEMENT_BYTES[field.type_name]
        if field.type_name == 'float64' and narrow:
            element = 4
    else:
        element = payload_size(resolved, field.type_name, narrow, memo, depth)
    if not field.is_array:
        return element
    if not field.is_sequence:
        return field.array_bound * element
    return varint_len(field.array_bound) + field.array_bound * element


def frame_need(
    node: str,
    topics: Sequence[tuple[str, str, bool]],
    services: Sequence[tuple[str, str]],
    actions: Sequence[tuple[str, str]],
    resolved: Mapping[str, ResolvedMessage],
) -> int:
    """Return the minimum decoded frame the configuration needs, overhead included.

    :param node: the announced node name.
    :param topics: one `(type name, topic name, narrow)` per topic.
    :param services: one `(type name, service name)` per service.
    :param actions: one `(type name, action name)` per action.
    :param resolved: the resolved messages.
    :return: the largest frame any listed channel moves, framing included.
    """
    memo: dict = {}
    need = HELLO_FIXED + string_wire_size(node)
    for type_name, topic_name, narrow in topics:
        need = max(need, payload_size(resolved, type_name, narrow, memo))
        need = max(need, TOPIC_FIXED + string_wire_size(type_name) + string_wire_size(topic_name))
    for type_name, service_name in services:
        need = max(
            need,
            SVC_DECLARE_FIXED + string_wire_size(type_name) + string_wire_size(service_name),
        )
        need = max(need, SVC_CALL_FIXED + _widest(resolved, f'{type_name}_Request', memo))
        need = max(need, SVC_CALL_FIXED + _widest(resolved, f'{type_name}_Response', memo))
    for type_name, action_name in actions:
        need = max(
            need,
            ACT_DECLARE_FIXED + string_wire_size(type_name) + string_wire_size(action_name),
        )
        need = max(need, ACT_GOAL_FIXED + _widest(resolved, f'{type_name}_Goal', memo))
        need = max(need, ACT_RESULT_FIXED + _widest(resolved, f'{type_name}_Result', memo))
        need = max(need, ACT_FEEDBACK_FIXED + _widest(resolved, f'{type_name}_Feedback', memo))
    return need + FRAME_OVERHEAD


def _widest(resolved: Mapping[str, ResolvedMessage], name: str, memo: dict) -> int:
    """Return the largest payload of `name` in either float64 width."""
    return max(payload_size(resolved, name, narrow, memo) for narrow in (False, True))
