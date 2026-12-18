# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The runtime-API examples on an emulated Uno: minimal, button, button_led,
servo, range and tutorial.

Each sketch registers its topics while it runs, so the smoke test is the
same shape as the hello and blink one: the handshake announces exactly the
declared topics, one frame travels per declared direction, and no error
report appears. Assertions stay bounds-with-margin: decoded values and
lengths, never exact golden bytes, so the test proves the link works
without pinning content.

The handshake tolerates the session's own traffic the way the hello and
blink tests do: HELLO repeats while unconnected (SES-5) and heartbeats once
connected (SES-9). A drain to silence would hang on the first, so the test
reads until the unit it asked for and fails on anything unexpected. Garbled
units are skipped with a deadline: on unpaced simavr the solicited answers
race spontaneous traffic, and a corrupt unit is a countable link event the
heartbeat reports, not a sketch failure. Strict byte validation lives in
the vector, contract and e2e suites.

The button sketch publishes only on a debounced edge, so its press test
drives pin D2 through the harness pin toggle: the first toggle after READY
publishes exactly one frame, and two consecutive frames carry opposite
levels, which proves the press and the release both reached the link.

covers: SES-1, SES-2, SES-5, SES-9, FRM-4, CTL-18
"""

import time

import serial
from r2s_gen import msgs
from r2s_gen.reference import frames
from r2s_gen.reference import messages
from test_announce import read_string
from test_echo import Harness

REPOSITORY = msgs.MessageRepository()
PROTOCOL_VERSION = 5
RUN_MS = ('--run-ms', '60000')
READ_TIMEOUT = 10.0
ERROR_TOPIC = 5
HEARTBEAT_TOPIC = 4
OP_HELLO = 0x02
OP_TOPIC = 0x04
READY_TOKEN = (0x06, 0x2A, 0x00, 0x00, 0x00)
FEATURES_BASIC = 0x10

MINIMAL_NODE = 'base_controller'
MINIMAL_TOPICS = (
    (16, 0x02, 'std_msgs/msg/Float32', 'battery'),
    (17, 0x03, 'geometry_msgs/msg/Twist', 'cmd_vel'),
)
BUTTON_NODE = 'button'
BUTTON_TOPICS = ((16, 0x02, 'std_msgs/msg/Bool', 'button'),)
PANEL_NODE = 'panel'
PANEL_TOPICS = (
    (16, 0x02, 'std_msgs/msg/Bool', 'button'),
    (17, 0x03, 'std_msgs/msg/Bool', 'led'),
)
SERVO_NODE = 'servo'
SERVO_TOPICS = ((16, 0x03, 'std_msgs/msg/Float32', 'servo'),)
RANGE_NODE = 'range'
RANGE_TOPICS = ((16, 0x02, 'sensor_msgs/msg/Range', 'range'),)
TUTORIAL_NODE = 'tutorial'
TUTORIAL_TOPICS = (
    (16, 0x02, 'std_msgs/msg/UInt32', 'count'),
    (17, 0x03, 'std_msgs/msg/Bool', 'led'),
)


def next_unit(port, deadline):
    """The next decodable unit, skipping garbled ones until the deadline."""
    while True:
        remaining = deadline - time.monotonic()
        assert remaining > 0, 'no valid unit within the wait'
        unit = bytearray()
        unit_deadline = time.monotonic() + min(remaining, READ_TIMEOUT)
        while time.monotonic() < unit_deadline:
            unit += port.read(1)
            if unit.endswith(b'\x00') and len(unit) > 1:
                break
        if not unit.endswith(b'\x00'):
            continue
        try:
            return frames.decode(bytes(unit))
        except Exception:  # noqa: BLE001 - a garbled unit is skipped, not diagnosed here
            continue


def read_hello(port, deadline):
    """The next HELLO unit, skipping the session's own repeats (SES-5)."""
    while True:
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == ERROR_TOPIC:
            continue  # the sketch publishes before it connects
        assert topic_id == 0, f'unexpected topic {topic_id} while waiting for HELLO'
        if payload[0] == OP_HELLO:
            return payload
        raise AssertionError(f'unexpected op {payload[0]} while waiting for HELLO')


def solicit_hello(port, seq, node, topics, features=FEATURES_BASIC):
    """The HELLO answering a HELLO_REQ, with its features, counts and node name."""
    port.write(frames.encode_wire(0, seq, bytes((0x01, PROTOCOL_VERSION))))
    payload = read_hello(port, time.monotonic() + READ_TIMEOUT)
    assert payload[1] == PROTOCOL_VERSION
    assert payload[2] == 0x00  # full handshake mode
    assert int.from_bytes(payload[3:7], 'little') == 0, 'no token before the first READY'
    assert payload[15] == features, f'features {payload[15]:#04x} without the build flags'
    assert payload[16] == len(topics)
    assert payload[17] == 0, 'the runtime sketches announce no parameters'
    assert payload[18] == 0, 'the runtime sketches announce no services'
    assert payload[19] == 0, 'the runtime sketches announce no actions'
    name, _ = read_string(payload, 20)
    assert name == node


def read_topic(port, index, seq, topics, strict=False, data=()):
    """The TOPIC at index, skipping HELLO repeats and heartbeats on the way."""
    port.write(frames.encode_wire(0, seq, bytes((0x03, index))))
    deadline = time.monotonic() + READ_TIMEOUT
    while True:
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == HEARTBEAT_TOPIC:
            continue  # SES-9: the connected heartbeat shares the link
        if topic_id in data:
            continue  # the sketch keeps publishing while the walk runs
        if topic_id == ERROR_TOPIC and not strict:
            continue  # the sketch publishes before it connects
        assert topic_id == 0, f'unexpected topic {topic_id} while waiting for TOPIC'
        if payload[0] == OP_HELLO:
            continue  # SES-5: the unconnected repeat answers nothing
        assert payload[0] == OP_TOPIC, f'unexpected op {payload[0]} while waiting for TOPIC'
        break
    want_id, want_flags, want_type, want_name = topics[index]
    assert payload[1] == index
    assert payload[2] == want_id
    assert payload[3] == want_flags
    got_type, at = read_string(payload, 12)
    assert got_type == want_type
    got_name, at = read_string(payload, at)
    assert got_name == want_name
    assert at == len(payload)


def complete_handshake(port, node, topics, features=FEATURES_BASIC, seq=0):
    """The handshake the host runs: the announce, the topic walk, the READY."""
    solicit_hello(port, seq, node, topics, features)
    for index in range(len(topics)):
        read_topic(port, index, seq + index + 1, topics)
    next_seq = seq + len(topics) + 1
    for topic_id, _, _, _ in topics:
        port.write(frames.encode_wire(0, next_seq, bytes((0x05, topic_id, 0x00))))
        next_seq += 1
    port.write(frames.encode_wire(0, next_seq, bytes(READY_TOKEN)))


def read_data(port, deadline, want_topic):
    """The next data frame on one topic: heartbeats and stale units pass."""
    while True:
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == HEARTBEAT_TOPIC:
            continue  # SES-9: the connected heartbeat shares the link
        if topic_id == ERROR_TOPIC:
            continue  # a stale not-connected report from the backlog
        if topic_id == 0 and payload[0] == OP_HELLO:
            continue  # SES-5: a HELLO repeat queued before the READY
        assert topic_id == want_topic, f'unexpected topic {topic_id} after READY'
        return bytes(payload)


def twist_payload():
    """One Twist the host sends: narrow, the way an AVR build announces (ENC-12)."""
    return messages.encode(
        REPOSITORY,
        'geometry_msgs/msg/Twist',
        {
            'linear': {'x': 1.5, 'y': -2.0, 'z': 0.5},
            'angular': {'x': 1.0, 'y': 0.0, 'z': 3.0},
        },
        narrow=True,
    )


def test_minimal_announces_battery_and_cmd_vel():
    with Harness('atmega328p', *RUN_MS, image='minimal') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, MINIMAL_NODE, MINIMAL_TOPICS)
            read_topic(port, 0, 1, MINIMAL_TOPICS)
            read_topic(port, 1, 2, MINIMAL_TOPICS)
    assert harness.stop() == 0


def test_minimal_publishes_battery_and_takes_twist():
    with Harness('atmega328p', *RUN_MS, image='minimal') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, MINIMAL_NODE, MINIMAL_TOPICS)
            payload = read_data(port, time.monotonic() + READ_TIMEOUT, 16)
            decoded = messages.decode(REPOSITORY, 'std_msgs/msg/Float32', payload)
            assert decoded['data'] == 0.0
            port.write(frames.encode_wire(17, 0, twist_payload()))
            port.write(frames.encode_wire(17, 1, twist_payload()))
            # A TOPIC walk proves the dispatch survived: the answer arrives
            # while battery frames flood the link, and an error report fails
            # the wait naming the bound the firmware hit. The handshake spent
            # control seqs 0 to 5, so the walk continues at 6.
            read_topic(port, 0, 6, MINIMAL_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0


def test_button_announces_its_button_topic():
    with Harness('atmega328p', *RUN_MS, image='button') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, BUTTON_NODE, BUTTON_TOPICS)
            read_topic(port, 0, 1, BUTTON_TOPICS)
    assert harness.stop() == 0


def test_button_publishes_on_press():
    # The toggle period sits far below the link timeout: two edges always
    # land within one timeout of the READY, so the wait needs no host
    # traffic of its own, and far above the 20 ms debounce, so each edge
    # publishes exactly once.
    with Harness('atmega328p', *RUN_MS, '--pin-toggle', 'D2,200', image='button') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, BUTTON_NODE, BUTTON_TOPICS)
            deadline = time.monotonic() + 30.0
            first = read_data(port, deadline, 16)
            second = read_data(port, deadline, 16)
            # Successive toggles drive opposite levels, so two consecutive
            # frames prove the press and the release both published. A TOPIC
            # walk then proves the link stayed error-free: the handshake
            # spent control seqs 0 to 3, so the walk continues at 4.
            assert first in (b'\x00', b'\x01')
            assert second in (b'\x00', b'\x01')
            assert first != second
            read_topic(port, 0, 4, BUTTON_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0


def test_button_led_announces_both_topics():
    with Harness('atmega328p', *RUN_MS, image='button_led') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, PANEL_NODE, PANEL_TOPICS)
            read_topic(port, 0, 1, PANEL_TOPICS)
            read_topic(port, 1, 2, PANEL_TOPICS)
    assert harness.stop() == 0


def test_button_led_publishes_button_and_takes_led():
    with Harness('atmega328p', *RUN_MS, image='button_led') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, PANEL_NODE, PANEL_TOPICS)
            # The sketch repeats the debounced state for late subscribers,
            # so the unpressed pull-up reads back without any press.
            assert read_data(port, time.monotonic() + READ_TIMEOUT, 16) == b'\x00'
            port.write(frames.encode_wire(17, 0, bytes((0x01,))))
            port.write(frames.encode_wire(17, 1, bytes((0x00,))))
            read_topic(port, 1, 3, PANEL_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0


def test_servo_announces_its_servo_subscription():
    with Harness('atmega328p', *RUN_MS, image='servo') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, SERVO_NODE, SERVO_TOPICS)
            read_topic(port, 0, 1, SERVO_TOPICS)
    assert harness.stop() == 0


def test_servo_takes_float_without_an_error():
    with Harness('atmega328p', *RUN_MS, image='servo') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, SERVO_NODE, SERVO_TOPICS)
            payload = messages.encode(REPOSITORY, 'std_msgs/msg/Float32', {'data': 90.0})
            port.write(frames.encode_wire(16, 0, payload))
            port.write(frames.encode_wire(16, 1, payload))
            # The servo sketch never publishes, so no stale report can beat
            # the dispatch here.
            read_topic(port, 0, 2, SERVO_TOPICS, strict=True)
    assert harness.stop() == 0


def test_range_announces_its_range_topic():
    with Harness('atmega328p', *RUN_MS, image='range') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, RANGE_NODE, RANGE_TOPICS)
            read_topic(port, 0, 1, RANGE_TOPICS)
    assert harness.stop() == 0


def test_range_publishes_one_metre():
    with Harness('atmega328p', *RUN_MS, image='range') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, RANGE_NODE, RANGE_TOPICS)
            payload = read_data(port, time.monotonic() + READ_TIMEOUT, 16)
            decoded = messages.decode(REPOSITORY, 'sensor_msgs/msg/Range', payload)
            assert decoded['range'] == 1.0
            assert decoded['radiation_type'] == 0
            assert decoded['header']['stamp']['sec'] == 0
            # A TOPIC walk then proves the link stayed error-free: the
            # handshake spent control seqs 0 to 3, so the walk continues at 4.
            read_topic(port, 0, 4, RANGE_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0


def test_tutorial_announces_count_and_led():
    with Harness('atmega328p', *RUN_MS, image='tutorial') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, TUTORIAL_NODE, TUTORIAL_TOPICS)
            read_topic(port, 0, 1, TUTORIAL_TOPICS)
            read_topic(port, 1, 2, TUTORIAL_TOPICS)
    assert harness.stop() == 0


def test_tutorial_publishes_count_and_takes_led():
    with Harness('atmega328p', *RUN_MS, image='tutorial') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, TUTORIAL_NODE, TUTORIAL_TOPICS)
            # The counter starts at zero and climbs one step per publish,
            # so two frames prove the count travels in order.
            first = messages.decode(
                REPOSITORY,
                'std_msgs/msg/UInt32',
                read_data(port, time.monotonic() + READ_TIMEOUT, 16),
            )
            second = messages.decode(
                REPOSITORY,
                'std_msgs/msg/UInt32',
                read_data(port, time.monotonic() + READ_TIMEOUT, 16),
            )
            assert second['data'] == first['data'] + 1
            port.write(frames.encode_wire(17, 0, bytes((0x01,))))
            port.write(frames.encode_wire(17, 1, bytes((0x00,))))
            # A TOPIC walk then proves the link stayed error-free: the
            # handshake spent control seqs 0 to 5, so the walk continues at 6.
            read_topic(port, 0, 6, TUTORIAL_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0
