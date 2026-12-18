# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The declare-list examples on an emulated Uno: static, xmacro, xmacro_c and xmacro_custom.

Each sketch names its topics in an R2S_TOPICS list instead of registering
them while it runs, so the smoke test is the same shape as the runtime one:
the handshake announces exactly the declared topics, one frame travels per
declared direction, and no error report appears. Assertions stay
bounds-with-margin: decoded values and lengths, never exact golden bytes,
so the test proves the link works without pinning content.

The handshake tolerates the session's own traffic the way the hello and
blink tests do: HELLO repeats while unconnected (SES-5) and heartbeats once
connected (SES-9). A drain to silence would hang on the first, so the test
reads until the unit it asked for and fails on anything unexpected. Garbled
units are skipped with a deadline: on unpaced simavr the solicited answers
race spontaneous traffic, and a corrupt unit is a countable link event the
heartbeat reports, not a sketch failure. Strict byte validation lives in
the vector, contract and e2e suites.

The custom sketch carries the interface package's own message, so its
frames decode through a repository pointed at the examples tree, and two
consecutive readings prove the counter travels in order with the
temperature derived from it.

covers: SES-1, SES-2, SES-5, SES-9, FRM-4, CTL-18
"""

import time
from pathlib import Path

import serial
from r2s_gen import msgs
from r2s_gen.reference import frames
from r2s_gen.reference import messages
from test_announce import read_string
from test_echo import Harness

REPOSITORY = msgs.MessageRepository()
EXAMPLES = Path(__file__).resolve().parent.parent
CUSTOM_REPOSITORY = msgs.MessageRepository(msg_paths=(EXAMPLES,))
PROTOCOL_VERSION = 5
RUN_MS = ('--run-ms', '60000')
READ_TIMEOUT = 10.0
ERROR_TOPIC = 5
HEARTBEAT_TOPIC = 4
OP_HELLO = 0x02
OP_TOPIC = 0x04
READY_TOKEN = (0x06, 0x2A, 0x00, 0x00, 0x00)
FEATURES_BASIC = 0x10

STATIC_NODE = 'base_controller'
STATIC_TOPICS = (
    (16, 0x02, 'std_msgs/msg/Float32', 'battery'),
    (17, 0x03, 'geometry_msgs/msg/Twist', 'cmd_vel'),
)
XMACRO_TOPICS = (
    (16, 0x02, 'std_msgs/msg/Float32', 'battery'),
    (17, 0x02, 'std_msgs/msg/String', 'greeting'),
    (18, 0x03, 'geometry_msgs/msg/Twist', 'cmd_vel'),
    (19, 0x03, 'sensor_msgs/msg/JointState', 'joints'),
)
XMACRO_NODE = 'hello_xmacro'
XMACRO_C_NODE = 'hello_xmacro_c'
CUSTOM_NODE = 'custom_xmacro'
CUSTOM_TOPICS = ((16, 0x02, 'r2s_examples/msg/SensorReading', 'reading'),)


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


def solicit_hello(port, seq, node, topics):
    """The HELLO answering a HELLO_REQ, with its features, counts and node name."""
    port.write(frames.encode_wire(0, seq, bytes((0x01, PROTOCOL_VERSION))))
    payload = read_hello(port, time.monotonic() + READ_TIMEOUT)
    assert payload[1] == PROTOCOL_VERSION
    assert payload[2] == 0x00  # full handshake mode
    assert int.from_bytes(payload[3:7], 'little') == 0, 'no token before the first READY'
    assert payload[15] == FEATURES_BASIC, f'features {payload[15]:#04x} without the build flags'
    assert payload[16] == len(topics)
    assert payload[17] == 0, 'the declare-list sketches announce no parameters'
    assert payload[18] == 0, 'the declare-list sketches announce no services'
    assert payload[19] == 0, 'the declare-list sketches announce no actions'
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


def complete_handshake(port, node, topics, seq=0):
    """The handshake the host runs: the announce, the topic walk, the READY."""
    solicit_hello(port, seq, node, topics)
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


def joints_payload():
    """One empty JointState the host sends: the sketch counts frames, not content."""
    return messages.encode(
        REPOSITORY,
        'sensor_msgs/msg/JointState',
        {
            'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': ''},
            'name': [],
            'position': [],
            'velocity': [],
            'effort': [],
        },
        narrow=True,
    )


def collect_data(port, deadline, want_topics):
    """One frame per listed topic: heartbeats pass, errors fail."""
    got = {}
    while len(got) < len(want_topics):
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == HEARTBEAT_TOPIC:
            continue  # SES-9: the connected heartbeat shares the link
        assert topic_id != ERROR_TOPIC, 'the sketch reported an error after READY'
        if topic_id == 0 and payload[0] == OP_HELLO:
            continue  # SES-5: a HELLO repeat queued before the READY
        assert topic_id in want_topics, f'unexpected topic {topic_id} after READY'
        got.setdefault(topic_id, bytes(payload))
    return got


def check_xmacro_exchange(port, topics):
    """One publish per declared publisher and one send per subscription."""
    deadline = time.monotonic() + READ_TIMEOUT
    got = collect_data(port, deadline, (topics[0][0], topics[1][0]))
    battery = messages.decode(REPOSITORY, 'std_msgs/msg/Float32', got[topics[0][0]])
    assert battery['data'] == 0.0
    greeting = messages.decode(REPOSITORY, 'std_msgs/msg/String', got[topics[1][0]])
    assert greeting['data'] == b''
    port.write(frames.encode_wire(topics[2][0], 0, twist_payload()))
    port.write(frames.encode_wire(topics[3][0], 0, joints_payload()))
    # A TOPIC walk proves the dispatch survived: the answer arrives while
    # the interval publishes share the link, and an error report fails the
    # wait naming the bound the firmware hit.
    read_topic(port, 0, 4, topics, strict=True, data=(16, 17))


def test_static_example_announces_battery_and_cmd_vel():
    with Harness('atmega328p', *RUN_MS, image='static') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, STATIC_NODE, STATIC_TOPICS)
            read_topic(port, 0, 1, STATIC_TOPICS)
            read_topic(port, 1, 2, STATIC_TOPICS)
    assert harness.stop() == 0


def test_static_example_publishes_battery_and_takes_twist():
    with Harness('atmega328p', *RUN_MS, image='static') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, STATIC_NODE, STATIC_TOPICS)
            payload = read_data(port, time.monotonic() + READ_TIMEOUT, 16)
            decoded = messages.decode(REPOSITORY, 'std_msgs/msg/Float32', payload)
            assert decoded['data'] == 0.0
            port.write(frames.encode_wire(17, 0, twist_payload()))
            port.write(frames.encode_wire(17, 1, twist_payload()))
            # A TOPIC walk proves the dispatch survived: the answer arrives
            # while battery frames flood the link, and an error report fails
            # the wait naming the bound the firmware hit. The handshake spent
            # control seqs 0 to 5, so the walk continues at 6.
            read_topic(port, 0, 6, STATIC_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0


def test_xmacro_announces_four_topics():
    with Harness('atmega328p', *RUN_MS, image='xmacro') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, XMACRO_NODE, XMACRO_TOPICS)
            for index in range(len(XMACRO_TOPICS)):
                read_topic(port, index, index + 1, XMACRO_TOPICS)
    assert harness.stop() == 0


def test_xmacro_publishes_both_and_takes_both():
    with Harness('atmega328p', *RUN_MS, image='xmacro') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, XMACRO_NODE, XMACRO_TOPICS)
            check_xmacro_exchange(port, XMACRO_TOPICS)
    assert harness.stop() == 0


def test_xmacro_c_announces_four_topics():
    with Harness('atmega328p', *RUN_MS, image='xmacro_c') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, XMACRO_C_NODE, XMACRO_TOPICS)
            for index in range(len(XMACRO_TOPICS)):
                read_topic(port, index, index + 1, XMACRO_TOPICS)
    assert harness.stop() == 0


def test_xmacro_c_publishes_both_and_takes_both():
    with Harness('atmega328p', *RUN_MS, image='xmacro_c') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, XMACRO_C_NODE, XMACRO_TOPICS)
            check_xmacro_exchange(port, XMACRO_TOPICS)
    assert harness.stop() == 0


def test_custom_xmacro_announces_reading():
    with Harness('atmega328p', *RUN_MS, image='xmacro_custom') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0, CUSTOM_NODE, CUSTOM_TOPICS)
            read_topic(port, 0, 1, CUSTOM_TOPICS)
    assert harness.stop() == 0


def test_custom_xmacro_reading_counts_up():
    with Harness('atmega328p', *RUN_MS, image='xmacro_custom') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, CUSTOM_NODE, CUSTOM_TOPICS)
            deadline = time.monotonic() + READ_TIMEOUT
            first = messages.decode(
                CUSTOM_REPOSITORY,
                'custom_interfaces/msg/SensorReading',
                read_data(port, deadline, 16),
            )
            second = messages.decode(
                CUSTOM_REPOSITORY,
                'custom_interfaces/msg/SensorReading',
                read_data(port, deadline, 16),
            )
            # The counter travels in order with the temperature derived
            # from it, so the reader proves it decoded both fields. A TOPIC
            # walk then proves the link stayed error-free: the handshake
            # spent control seqs 0 to 3, so the walk continues at 4.
            assert second['status'] == first['status'] + 1
            for reading in (first, second):
                assert abs(reading['temperature'] - reading['status'] / 10.0) < 1e-6
            read_topic(port, 0, 4, CUSTOM_TOPICS, strict=True, data=(16,))
    assert harness.stop() == 0
