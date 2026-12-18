# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The service example on an emulated Uno: reset served, trigger called.

The firmware announces no topics and serves reset while calling trigger
(both std_srvs Trigger). The test drives the whole exchange from the host
side of the pty: the service walk declares both entries, the host calls
reset and reads the MCU's answer, and the MCU's own trigger call arrives
and is answered, proving both directions of the service wire path without
any ROS installation.

Every payload is computed by the reference codec from the interface the
service's own generated header names, so the test pins the wire form and
not a transcription of it.

The handshake tolerates the session's own traffic the way the hello and
blink tests do: HELLO repeats while unconnected (SES-5) and heartbeats once
connected (SES-9). Reliable answers are acked as they arrive, so the MCU
never retransmits into the assertions; a duplicate reliable frame is
re-acked and skipped, and anything else unexpected fails. Error reports fail
the wait naming the bound the firmware hit: the trigger call carries no
payload the sketch could refuse.

covers: SES-1, SES-5, SES-17, SVR-1, SVR-4, SVR-5, SVR-6, SVR-7, CTL-18
"""

import threading
import time

import serial
from r2s_gen import msgs
from r2s_gen import typehash
from r2s_gen.reference import frames
from r2s_gen.reference import messages
from test_announce import read_string
from test_echo import Harness

REPOSITORY = msgs.MessageRepository()
PROTOCOL_VERSION = 5
RUN_MS = ('--run-ms', '60000')
SERVICE_NODE = 'service_demo'
SERVICE_CHANNEL = 7
ACK_CHANNEL = 6
ERROR_TOPIC = 5
HEARTBEAT_TOPIC = 4
READ_TIMEOUT = 10.0
FEATURES_SERVICES = 0x58

SERVICE_TYPE = 'std_srvs/srv/Trigger'
RESET_NAME = 'reset'
TRIGGER_NAME = 'trigger'


def _declare(index, role, name):
    """The DECLARE for one service: its index, role, hash and both names."""
    digest = typehash.service_hash(REPOSITORY, SERVICE_TYPE)
    return (
        bytes((0x02, index, role))
        + bytes.fromhex(digest[len('RIHS01_') :])[:8]
        + bytes((len(SERVICE_TYPE),))
        + SERVICE_TYPE.encode()
        + bytes((len(name),))
        + name.encode()
    )


RESET_DECLARE = _declare(0, 0, RESET_NAME)
TRIGGER_DECLARE = _declare(1, 1, TRIGGER_NAME)


def _trigger_request():
    """The Trigger request payload both sides send: the request is empty.

    The generated C struct carries a dummy member for its empty struct, but
    the wire form of an empty message is no bytes at all.
    """
    return b''


def _trigger_response(message):
    """A Trigger response payload carrying the given message text."""
    return messages.encode(
        REPOSITORY, f'{SERVICE_TYPE}_Response', {'success': True, 'message': message}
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
        assert topic_id != ERROR_TOPIC, 'the sketch reported an error before connecting'
        assert topic_id == 0, f'unexpected topic {topic_id} while waiting for HELLO'
        if payload[0] == 0x02:
            return payload
        raise AssertionError(f'unexpected op {payload[0]} while waiting for HELLO')


def read_controlled(port, deadline):
    """The next unit past the HELLO repeats and heartbeats (SES-5, SES-9)."""
    while True:
        topic_id, _, payload = next_unit(port, deadline)
        if topic_id == HEARTBEAT_TOPIC:
            continue  # SES-9: the connected heartbeat shares the link
        assert topic_id != ERROR_TOPIC, 'the sketch reported an error'
        if topic_id == 0 and payload[0] == 0x02:
            continue  # SES-5: the unconnected repeat answers nothing
        return topic_id, bytes(payload)


def solicit_hello(port, seq):
    """The HELLO answering a HELLO_REQ: the service features, no topics, two services."""
    port.write(frames.encode_wire(0, seq, bytes((0x01, PROTOCOL_VERSION))))
    payload = read_hello(port, time.monotonic() + READ_TIMEOUT)
    assert payload[1] == PROTOCOL_VERSION
    assert payload[2] == 0x00  # full handshake mode
    assert int.from_bytes(payload[3:7], 'little') == 0, 'no token before the first READY'
    assert payload[15] == FEATURES_SERVICES, (
        f'service firmware without services: {payload[15]:#04x}'
    )
    assert payload[16] == 0, 'the service sketch announces no topics'
    assert payload[17] == 0, 'the service sketch announces no parameters'
    assert payload[18] == 2, 'the service sketch announces reset and trigger'
    assert payload[19] == 0, 'the service sketch announces no actions'
    name, _ = read_string(payload, 20)
    assert name == SERVICE_NODE


def walk_services(port):
    """The service walk: both DECLAREs with their ok verdicts, then STATUS 1."""
    port.write(frames.encode_wire(SERVICE_CHANNEL, 0, bytes((0x01, 0x00))))
    topic_id, payload = read_controlled(port, time.monotonic() + READ_TIMEOUT)
    assert topic_id == SERVICE_CHANNEL, f'unexpected topic {topic_id} on the service walk'
    assert bytes(payload) == RESET_DECLARE, f'unexpected DECLARE {payload.hex()}'
    port.write(frames.encode_wire(SERVICE_CHANNEL, 1, bytes((0x03, 0x00, 0x00, 0x00))))
    port.write(frames.encode_wire(SERVICE_CHANNEL, 2, bytes((0x01, 0x01))))
    topic_id, payload = read_controlled(port, time.monotonic() + READ_TIMEOUT)
    assert topic_id == SERVICE_CHANNEL, f'unexpected topic {topic_id} on the service walk'
    assert bytes(payload) == TRIGGER_DECLARE, f'unexpected DECLARE {payload.hex()}'
    port.write(frames.encode_wire(SERVICE_CHANNEL, 3, bytes((0x03, 0x00, 0x01, 0x00))))
    port.write(frames.encode_wire(SERVICE_CHANNEL, 4, bytes((0x01, 0x02))))
    topic_id, payload = read_controlled(port, time.monotonic() + READ_TIMEOUT)
    assert topic_id == SERVICE_CHANNEL
    assert bytes(payload) == bytes((0x03, 0x00, 0x02, 0x01)), f'unexpected STATUS {payload.hex()}'


def send_ack(port, seq, channel, rel):
    """Ack one reliable frame, so the MCU never retransmits it (REL-2)."""
    port.write(frames.encode_wire(ACK_CHANNEL, seq, bytes((channel, rel))))


def test_service_walk_declares_reset_and_trigger():
    with Harness('atmega328p', *RUN_MS, image='service') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0)
            walk_services(port)
    assert harness.stop() == 0


def test_reset_call_round_trip_and_trigger_call():
    with Harness('atmega328p', *RUN_MS, image='service') as harness:
        with serial.Serial(harness.pty, 115200, timeout=2) as port:
            solicit_hello(port, 0)
            walk_services(port)
            # The host heartbeats while it waits (SES-18): the trigger call
            # lands on the MCU's own schedule, and a silent host would lose
            # the link before it fires.
            stop = threading.Event()
            beat_seq = 0

            def beat():
                nonlocal beat_seq
                while not stop.wait(0.1):
                    try:
                        port.write(frames.encode_wire(HEARTBEAT_TOPIC, beat_seq, b''))
                    except Exception:  # noqa: BLE001 - the port is gone, so the wait ends
                        break
                    beat_seq = (beat_seq + 1) % 256

            pulse = threading.Thread(target=beat, daemon=True)
            pulse.start()
            try:
                exchange(port)
            finally:
                stop.set()
                pulse.join(timeout=5)
    assert harness.stop() == 0


def exchange(port):
    """The reset call out and the trigger call back, sharing one wait."""
    port.write(frames.encode_wire(0, 1, bytes((0x06, 0x2A, 0x00, 0x00, 0x00))))
    ack_seq = 0
    host_rel = 0
    # The walk above spent channel seqs 0 to 4, so the call continues the
    # stream at 5.
    port.write(
        frames.encode_wire(
            SERVICE_CHANNEL, 5, bytes((0x04, host_rel, 0x11, 0x00)) + _trigger_request()
        )
    )
    host_rel += 1
    seen_trigger = False
    seen_trigger_rel = set()
    seen_reset = False
    deadline = time.monotonic() + 60.0
    while not (seen_reset and seen_trigger):
        topic_id, payload = read_controlled(port, deadline)
        if topic_id == ACK_CHANNEL:
            # The MCU acks the call and the trigger answer (REL-3).
            assert payload[0] == SERVICE_CHANNEL, f'unexpected ack {payload.hex()}'
            continue
        assert topic_id == SERVICE_CHANNEL, f'unexpected topic {topic_id} during the call'
        if payload[0] == 0x04:
            # The MCU's own trigger call: ack every copy, answer once.
            send_ack(port, ack_seq, SERVICE_CHANNEL, payload[1])
            ack_seq += 1
            assert payload[3] == 0x01, f'unexpected service {payload[3]} calling out'
            if payload[1] not in seen_trigger_rel:
                seen_trigger_rel.add(payload[1])
                seen_trigger = True
                port.write(
                    frames.encode_wire(
                        SERVICE_CHANNEL,
                        6,
                        bytes((0x05, host_rel, payload[2], 0x00)) + _trigger_response('host-ok'),
                    )
                )
                host_rel += 1
        elif payload[0] == 0x05:
            # Our reset answer: ack every copy, accept the first.
            send_ack(port, ack_seq, SERVICE_CHANNEL, payload[1])
            ack_seq += 1
            assert payload[2] == 0x11, f'unexpected req_id {payload[2]} in the answer'
            assert payload[3] == 0x00, f'unexpected status {payload[3]} in the answer'
            if not seen_reset:
                seen_reset = True
                decoded = messages.decode(
                    REPOSITORY, f'{SERVICE_TYPE}_Response', bytes(payload[4:])
                )
                assert decoded['success'] is True
                assert decoded['message'] == b'ok'
        else:
            raise AssertionError(f'unexpected service op {payload[0]} during the call')
