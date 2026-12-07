# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The cmake example keeps every host frame while it publishes.

The firmware publishes battery at 10 Hz and counts cmd_vel frames. The
host sends cmd_vel continuously while the publishes go out, then reads
the heartbeat counters: rx_frames grows by every frame sent, and the
drop counters stay zero. The battery count proves the firmware kept
publishing through the burst. The build gates beside this test fail a
firmware without the interrupt-fed ring, which is what keeps a real
two-byte UART from overrunning mid-publish.

covers: SES-9, HB-2, HB-4, HB-5, HB-6, HB-7
"""

import struct
import threading
import time

import serial
from r2s_gen import msgs
from r2s_gen.reference import frames
from r2s_gen.reference import messages
from test_announce import read_string
from test_echo import Harness

PROTOCOL_VERSION = 4
RUN_MS = ('--run-ms', '60000')
NODE = 'hello_cmake'
BATTERY_TOPIC = 16
CMD_VEL_TOPIC = 17
HEARTBEAT_TOPIC = 4
ERROR_TOPIC = 5
TOPICS = (
    (BATTERY_TOPIC, 0x02, 'std_msgs/msg/Float32', 'battery'),
    (CMD_VEL_TOPIC, 0x03, 'geometry_msgs/msg/Twist', 'cmd_vel'),
)
OP_HELLO = 0x02
OP_TOPIC = 0x04
READ_TIMEOUT = 10.0
TRAFFIC_BUDGET = 90.0
SEND_COUNT = 400
# Frames the handshake puts through before the burst: one HELLO_REQ, one
# TOPIC_REQ and one STATUS per topic, and one READY.
HANDSHAKE_FRAMES = len(TOPICS) * 2 + 2

REPOSITORY = msgs.MessageRepository()


def _twist_payload():
    """One cmd_vel payload, with values binary32 holds exactly."""
    return messages.encode(
        REPOSITORY,
        'geometry_msgs/msg/Twist',
        {
            'linear': {'x': 1.5, 'y': -2.25, 'z': 3.125},
            'angular': {'x': -0.5, 'y': 100.25, 'z': -0.0078125},
        },
        narrow=True,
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
            decoded = frames.decode(bytes(unit))
        except Exception:  # noqa: BLE001 - a garbled unit is skipped, not diagnosed here
            continue
        if decoded is not None:
            return decoded


def read_hello(port, deadline):
    """The next HELLO unit, skipping error reports on the way."""
    while True:
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == ERROR_TOPIC:
            continue  # the firmware publishes before it connects
        assert topic_id == 0, f'unexpected topic {topic_id} while waiting for HELLO'
        if payload[0] == OP_HELLO:
            return payload
        raise AssertionError(f'unexpected op {payload[0]} while waiting for HELLO')


def solicit_hello(port, seq, node, topics):
    """The HELLO answering a HELLO_REQ, with its count and node name."""
    port.write(frames.encode_wire(0, seq, bytes((0x01, PROTOCOL_VERSION))))
    payload = read_hello(port, time.monotonic() + READ_TIMEOUT)
    assert payload[1] == PROTOCOL_VERSION
    assert payload[2] == 0x00  # full handshake mode
    assert int.from_bytes(payload[3:7], 'little') == 0, 'no token before the first READY'
    assert payload[16] == len(topics)
    name, _ = read_string(payload, 17)
    assert name == node


def read_topic(port, seq, index, topics):
    """The TOPIC at index, skipping HELLO repeats and heartbeats on the way."""
    port.write(frames.encode_wire(0, seq, bytes((0x03, index))))
    deadline = time.monotonic() + READ_TIMEOUT
    while True:
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == HEARTBEAT_TOPIC:
            continue  # SES-9: the connected heartbeat shares the link
        if topic_id == ERROR_TOPIC:
            continue  # the firmware publishes before it connects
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
        read_topic(port, seq + index + 1, index, topics)
    next_seq = seq + len(topics) + 1
    for topic_id, _, _, _ in topics:
        port.write(frames.encode_wire(0, next_seq, bytes((0x05, topic_id, 0x00))))
        next_seq += 1
    port.write(frames.encode_wire(0, next_seq, bytes((0x06, 0x2A, 0x00, 0x00, 0x00))))


def send_cmd_vel(port, payload, done):
    """Four hundred cmd_vel frames with no gap, so bytes are always pending.

    The simulator feeds a pending byte every baud tick, so a publish that
    busy-waits on the transmitter overruns a polled reader mid-burst. A
    paced sender would let a fast simulator drain between bytes and hide
    the loss, which is why the burst never sleeps."""
    for i in range(SEND_COUNT):
        port.write(frames.encode_wire(CMD_VEL_TOPIC, i & 0xFF, payload))
    done.set()


def check_heartbeat(payload):
    """Zero in every drop counter, with the accepted count to compare."""
    assert len(payload) == 8, f'heartbeat carries 8 bytes, not {len(payload)}'
    rx_frames, crc_errors, rx_overflows, dropped = struct.unpack('<HHHH', bytes(payload))
    assert crc_errors == 0, f'the link dropped {crc_errors} frames to bad CRC'
    assert rx_overflows == 0, f'the link dropped {rx_overflows} frames to overflows'
    assert dropped == 0, f'the link refused {dropped} frames'
    return rx_frames


def test_continuous_cmd_vel_loses_no_frame():
    with Harness('atmega328p', *RUN_MS, image='cmake') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            complete_handshake(port, NODE, TOPICS)
            done = threading.Event()
            writer = threading.Thread(target=send_cmd_vel, args=(port, _twist_payload(), done))
            writer.start()
            try:
                seen_battery = 0
                accepted = 0
                deadline = time.monotonic() + TRAFFIC_BUDGET
                while not (done.is_set() and accepted >= SEND_COUNT + HANDSHAKE_FRAMES):
                    topic_id, _, payload = next_unit(port, deadline)
                    if topic_id == HEARTBEAT_TOPIC:
                        accepted = check_heartbeat(payload)
                    elif topic_id == BATTERY_TOPIC:
                        seen_battery += 1
                    elif topic_id == ERROR_TOPIC:
                        raise AssertionError('the firmware reported an error mid-burst')
                    elif topic_id == 0:
                        continue  # SES-5: the unconnected repeat answers nothing
                    else:
                        raise AssertionError(f'unexpected topic {topic_id} mid-burst')
            finally:
                writer.join(timeout=10)
                assert not writer.is_alive(), 'the sender never finished its burst'
            assert seen_battery >= 1, 'the firmware stopped publishing mid-burst'
    assert harness.stop() == 0
