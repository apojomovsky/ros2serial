# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The session state machine: random event sequences against libr2s_host.

Each rule feeds one event to the C core and to the Python model and compares
every observable after it. The event set covers the implemented session: the
handshake, heartbeats, user traffic, corrupted input, the timers, publish
calls, the error reports they can trigger, the parameter walk answers and
the reliable SET and ack exchange with its retransmit timers, the services
REQUEST and RESPONSE paths with short frames refused, the actions GOAL and
CANCEL paths with their retry timer and short frames refused, and the time
PING and CORRECTION frames. Log traffic stays out:
it carries no session state. The firmware announces no service and no action,
so every REQUEST refuses and every GOAL answers unknown.
"""

import os
import struct
from pathlib import Path

import pytest
from hypothesis import HealthCheck
from hypothesis import seed
from hypothesis import settings
from hypothesis import strategies as st
from hypothesis.database import DirectoryBasedExampleDatabase
from hypothesis.stateful import RuleBasedStateMachine
from hypothesis.stateful import initialize
from hypothesis.stateful import invariant
from hypothesis.stateful import rule
from hypothesis.stateful import run_state_machine_as_test
from r2s_gen.reference import host as host_mod
from r2s_gen.reference import rcobs as rcobs_mod
from r2s_gen.reference import session as model
from session_harness import TOPIC_IDS
from session_harness import Pair
from session_harness import wire
from support import SEED


@pytest.fixture(autouse=True)
def _needs_host_lib():
    """Skip when libr2s_host is absent: an isolated build stages no C core."""
    try:
        host_mod.find_library()
    except FileNotFoundError as err:
        pytest.skip(f'no libr2s_host here; an isolated build skips model tests: {err}')


PR_EXAMPLES = 30

# Failing examples persist here, committed, and replay on every run.
EXAMPLE_DB = Path(__file__).resolve().parent / 'session_model_db'

MAX_TICK = 0xFFFFFFFF

# Start ticks the machine draws: zero, anywhere in the range, and values
# near the wrap, so timer arithmetic crosses 2**32 in some examples.
START_TICKS = st.one_of(
    st.just(0),
    st.integers(min_value=0, max_value=MAX_TICK),
    st.sampled_from([0, 1, MAX_TICK - 2000, MAX_TICK - 1000, MAX_TICK - 1, MAX_TICK]),
)

VALID_MSS = [0, 1, 99, 100, 499, 500, 999, 1000, 1500, 1999, 2000, 2001, 5000]


def valid_twist(narrow: bool) -> bytes:
    """Build a decodable cmd_vel payload for the announced width."""
    return bytes(24 if narrow else 48)


PARAM_REQ = 0x01
PARAM_SET = 0x03


class SessionMachine(RuleBasedStateMachine):
    """Random sequences through the pair; every rule ends in a comparison."""

    def __init__(self) -> None:
        super().__init__()
        self.pair = Pair()
        self.host_seq = {0: 0, 1: 0, 3: 0, 4: 0, 6: 0, 7: 0, 8: 0, 17: 0}
        self.set_rel = 0
        self.status_rel = 0
        self.svc_rel = 0
        self.act_rel = 0
        self.act_sent: list[int] = []
        self.led = 1
        self.name_value = b'hi'
        self.last_set: bytes | None = None

    @initialize(tick=START_TICKS)
    def boot(self, tick: int) -> None:
        self.pair.reset(tick)
        self.host_seq = {0: 0, 1: 0, 3: 0, 4: 0, 6: 0, 7: 0, 8: 0, 17: 0}
        self.set_rel = 0
        self.status_rel = 0
        self.svc_rel = 0
        self.act_rel = 0
        self.act_sent = []
        self.led = 1
        self.name_value = b'hi'
        self.last_set = None

    @rule()
    def hello_req(self) -> None:
        self.pair.feed_frame(0, self._seq(0), bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))

    @rule(index=st.sampled_from([0, 1, 2, 3, 9]))
    def topic_req(self, index: int) -> None:
        self.pair.feed_frame(0, self._seq(0), bytes((model.OP_TOPIC_REQ, index)))

    @rule(
        topic_id=st.sampled_from([16, 17, 18, 0x42]), status=st.sampled_from([0, 0, 0, 1, 2, 3, 4])
    )
    def topic_status(self, topic_id: int, status: int) -> None:
        self.pair.feed_frame(0, self._seq(0), bytes((model.OP_TOPIC_STATUS, topic_id, status)))

    @rule(token=st.sampled_from([1, 0xAABBCCDD, 0, 0xFFFFFFFF]))
    def ready(self, token: int) -> None:
        self.pair.feed_frame(
            0, self._seq(0), bytes((model.OP_READY,)) + token.to_bytes(4, 'little')
        )

    @rule(empty=st.booleans())
    def heartbeat(self, empty: bool) -> None:
        self.pair.feed_frame(4, self._seq(4), b'' if empty else b'\x01')

    @rule(kind=st.sampled_from(['valid', 'short', 'long', 'gap']))
    def cmd_vel(self, kind: str) -> None:
        narrow = bool(self.pair.model.topics[1].flags & 0x02)
        if kind == 'valid':
            payload = valid_twist(narrow)
        elif kind == 'short':
            payload = bytes(3)
        elif kind == 'long':
            payload = valid_twist(narrow) + b'\x00' * 4
        else:
            payload = valid_twist(narrow)
            self.host_seq[17] = (self.host_seq[17] + 7) & 0xFF
        self.pair.feed_frame(17, self._seq(17), payload)

    @rule(topic_id=st.sampled_from([16, 18]))
    def pub_topic_from_host(self, topic_id: int) -> None:
        """Host frames on MCU-published topics are refused, not dispatched."""
        self.pair.feed_frame(topic_id, 0, bytes(8))

    @rule(index=st.sampled_from([0, 1, 2, 3, 9]))
    def param_req(self, index: int) -> None:
        self.pair.feed_frame(3, self._seq(3), bytes((PARAM_REQ, index)))

    def _send_set(self, payload: bytes) -> None:
        """One new-rel SET through both sides, tracking both rel streams."""
        self.pair.feed_frame(3, self._seq(3), payload)
        self.last_set = payload
        self.set_rel = (self.set_rel + 1) & 0xFF
        self.status_rel = (self.status_rel + 1) & 0xFF

    @rule()
    def param_set_led(self) -> None:
        self.led = 1 - self.led
        self._send_set(bytes((PARAM_SET, self.set_rel, 0, self.led)))

    @rule()
    def param_set_name(self) -> None:
        self.name_value = b'xy' if self.name_value == b'hi' else b'hi'
        value = self.name_value
        self._send_set(bytes((PARAM_SET, self.set_rel, 2, len(value))) + value)

    @rule()
    def param_set_readonly(self) -> None:
        self._send_set(bytes((PARAM_SET, self.set_rel, 1)) + (7).to_bytes(8, 'little'))

    @rule()
    def param_set_unknown_index(self) -> None:
        self._send_set(bytes((PARAM_SET, self.set_rel, 9, 0)))

    @rule()
    def param_set_duplicate(self) -> None:
        """Replay the last SET: acked by both, applied by neither."""
        if self.last_set is None:
            return
        self.pair.feed_frame(3, self._seq(3), self.last_set)

    @rule()
    def param_set_future(self) -> None:
        """Send a rel seq past a dropped one: acked by both, applied by both."""
        self.pair.feed_frame(3, self._seq(3), bytes((PARAM_SET, (self.set_rel + 5) & 0xFF, 0, 0)))

    @rule()
    def param_ack_status(self) -> None:
        """Ack the newest STATUS both sides sent, when one went out."""
        if self.status_rel == 0:
            return
        self.pair.feed_frame(6, self._seq(6), bytes((3, (self.status_rel - 1) & 0xFF)))

    @rule(index=st.sampled_from([0, 1]))
    def svc_query(self, index: int) -> None:
        self.pair.feed_frame(7, self._seq(7), bytes((model.OP_SVC_QUERY, index)))

    @rule(index=st.sampled_from([0, 1]), status=st.sampled_from([0, 1, 2, 3, 4]))
    def svc_status(self, index: int, status: int) -> None:
        self.pair.feed_frame(7, self._seq(7), bytes((model.OP_SVC_STATUS, 0, index, status)))

    @rule(
        req_id=st.sampled_from([0, 1, 7]),
        index=st.sampled_from([0, 1]),
        body=st.sampled_from([b'', b'\x00']),
    )
    def svc_request(self, req_id: int, index: int, body: bytes) -> None:
        self.pair.feed_frame(
            7,
            self._seq(7),
            bytes((model.OP_SVC_REQUEST, self._next_svc_rel(), req_id, index)) + body,
        )

    @rule(
        req_id=st.sampled_from([0, 1, 7]),
        status=st.sampled_from([0, 0, 1, 2, 3, 4]),
        body=st.sampled_from([b'', b'\x00']),
    )
    def svc_response(self, req_id: int, status: int, body: bytes) -> None:
        self.pair.feed_frame(
            7,
            self._seq(7),
            bytes((model.OP_SVC_RESPONSE, self._next_svc_rel(), req_id, status)) + body,
        )

    @rule(shape=st.sampled_from(['one_byte', 'three_byte']))
    def svc_short(self, shape: str) -> None:
        """Short service frames are refused without an ack on both sides."""
        if shape == 'one_byte':
            payload = bytes((model.OP_SVC_REQUEST,))
        else:
            payload = bytes((model.OP_SVC_REQUEST, 0, 0))
        self.pair.feed_frame(7, self._seq(7), payload)

    @rule(index=st.sampled_from([0, 1]))
    def act_query(self, index: int) -> None:
        self.pair.feed_frame(8, self._seq(8), bytes((model.OP_ACT_QUERY, index)))

    @rule(index=st.sampled_from([0, 1]), status=st.sampled_from([0, 1, 2, 3, 4]))
    def act_status(self, index: int, status: int) -> None:
        self.pair.feed_frame(8, self._seq(8), bytes((model.OP_ACT_STATUS, 0, index, status)))

    @rule(
        goal_seq=st.sampled_from([0, 1, 2]),
        index=st.sampled_from([0, 1]),
        body=st.sampled_from([b'', b'\x05\x00\x00\x00']),
    )
    def act_goal(self, goal_seq: int, index: int, body: bytes) -> None:
        rel = self._next_act_rel()
        self.act_sent.append(rel)
        self.pair.feed_frame(
            8, self._seq(8), bytes((model.OP_ACT_GOAL, rel, goal_seq, index)) + body
        )

    @rule(goal_seq=st.sampled_from([0, 1, 2]))
    def act_cancel(self, goal_seq: int) -> None:
        rel = self._next_act_rel()
        self.act_sent.append(rel)
        self.pair.feed_frame(8, self._seq(8), bytes((model.OP_ACT_CANCEL, rel, goal_seq)))

    @rule()
    def act_short_goal(self) -> None:
        """A three-byte GOAL is refused without an ack on both sides."""
        self.pair.feed_frame(8, self._seq(8), bytes((model.OP_ACT_GOAL, self._next_act_rel(), 0)))

    @rule(shape=st.sampled_from(['two_byte', 'four_byte']))
    def act_bad_cancel(self, shape: str) -> None:
        """A CANCEL past three bytes is refused without an ack on both sides."""
        if shape == 'two_byte':
            payload = bytes((model.OP_ACT_CANCEL, self._next_act_rel()))
        else:
            payload = bytes((model.OP_ACT_CANCEL, self._next_act_rel(), 0, 0))
        self.pair.feed_frame(8, self._seq(8), payload)

    @rule()
    def act_ack_last(self) -> None:
        """Ack the newest GOAL or CANCEL, freeing the response both sides queued."""
        if not self.act_sent:
            return
        self.pair.feed_frame(6, self._seq(6), bytes((model.ACT_CHANNEL, self.act_sent[-1])))

    @rule(rel=st.sampled_from([0, 1, 0xFF]))
    def act_ack_any(self, rel: int) -> None:
        self.pair.feed_frame(6, self._seq(6), bytes((model.ACT_CHANNEL, rel)))

    @rule(
        ping_id=st.sampled_from([0, 1, 0xFF]),
        shape=st.sampled_from(['ok', 'short', 'long']),
    )
    def ping(self, ping_id: int, shape: str) -> None:
        if shape == 'short':
            payload = bytes((model.OP_PING,))
        elif shape == 'long':
            payload = bytes((model.OP_PING, ping_id, 0x00))
        else:
            payload = bytes((model.OP_PING, ping_id))
        self.pair.feed_frame(1, self._seq(1), payload)

    @rule(kind=st.sampled_from(['valid', 'short', 'bad_drift', 'neg_drift', 'bad_nsec', 'bad_op']))
    def correction(self, kind: str) -> None:
        if kind == 'valid':
            payload = (
                bytes((model.OP_CORRECTION,))
                + (1000).to_bytes(4, 'little')
                + (1700000000).to_bytes(4, 'little', signed=True)
                + (123456789).to_bytes(4, 'little')
                + (10).to_bytes(2, 'little', signed=True)
            )
        elif kind == 'short':
            payload = bytes((model.OP_CORRECTION, 1, 2, 3))
        elif kind == 'bad_drift':
            payload = (
                bytes((model.OP_CORRECTION,))
                + (1000).to_bytes(4, 'little')
                + (1700000000).to_bytes(4, 'little', signed=True)
                + (123456789).to_bytes(4, 'little')
                + (20001).to_bytes(2, 'little', signed=True)
            )
        elif kind == 'neg_drift':
            payload = (
                bytes((model.OP_CORRECTION,))
                + (1000).to_bytes(4, 'little')
                + (1700000000).to_bytes(4, 'little', signed=True)
                + (123456789).to_bytes(4, 'little')
                + (-20001).to_bytes(2, 'little', signed=True)
            )
        elif kind == 'bad_nsec':
            payload = (
                bytes((model.OP_CORRECTION,))
                + (1000).to_bytes(4, 'little')
                + (1700000000).to_bytes(4, 'little', signed=True)
                + (1000000000).to_bytes(4, 'little')
                + (10).to_bytes(2, 'little', signed=True)
            )
        else:
            payload = bytes((0x09, 1, 2, 3))
        self.pair.feed_frame(1, self._seq(1), payload)

    @rule()
    def corrupt_crc(self) -> None:
        frame = bytearray(wire(4, self._seq(4), b''))
        frame[2] ^= 0xFF
        self.pair.feed_raw(bytes(frame))

    @rule()
    def corrupt_rcobs(self) -> None:
        self.pair.feed_raw(b'\x05\x01\x00')

    @rule()
    def truncated_frame(self) -> None:
        frame = wire(0, self._seq(0), bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))
        self.pair.feed_raw(frame[: len(frame) // 2])

    @rule()
    def oversized_frame(self) -> None:
        self.pair.feed_raw(bytes([0x41]) * 516 + b'\x00')

    @rule()
    def empty_frame(self) -> None:
        self.pair.feed_raw(b'\x00')

    @rule(ms=st.sampled_from(VALID_MSS))
    def advance(self, ms: int) -> None:
        self.pair.advance(ms)

    @rule(value=st.sampled_from([1.5, -0.0, 100.25]))
    def publish(self, value: float) -> None:
        self.pair.publish(value)

    @rule(tick=START_TICKS)
    def reboot(self, tick: int) -> None:
        self.pair.reset(tick)
        self.host_seq = {0: 0, 1: 0, 3: 0, 4: 0, 6: 0, 7: 0, 8: 0, 17: 0}
        self.set_rel = 0
        self.status_rel = 0
        self.svc_rel = 0
        self.act_rel = 0
        self.act_sent = []
        self.led = 1
        self.name_value = b'hi'
        self.last_set = None

    @invariant()
    def encoded_tx_holds_no_zero(self) -> None:
        """Check the rCOBS output of the last step carries no delimiter (COB-2)."""
        for frame in self.pair.last_host_tx + self.pair.last_model_tx:
            assert all(byte != 0 for byte in frame)

    def _seq(self, topic: int) -> int:
        seq = self.host_seq[topic]
        self.host_seq[topic] = (seq + 1) & 0xFF
        return seq

    def _next_svc_rel(self) -> int:
        rel = self.svc_rel
        self.svc_rel = (rel + 1) & 0xFF
        return rel

    def _next_act_rel(self) -> int:
        rel = self.act_rel
        self.act_rel = (rel + 1) & 0xFF
        return rel


# covers: SES-1, SES-2, SES-3, SES-4, SES-5, SES-6, SES-7, SES-8, SES-9, SES-10, SES-11
# covers: FRM-6, FRM-8, FRM-12, FRM-14, FRM-15
# covers: SYS-5, HB-2, HB-4, HB-5, HB-6, HB-7
# covers: REL-1, REL-2, REL-4, REL-5, REL-8, PAR-1, PAR-2, PAR-3, PAR-5, PAR-6, PAR-8
# covers: SVR-1, SVR-4, SVR-5, SVR-6, SVR-7, SVR-9
# covers: ACT-1, ACT-3, ACT-4, ACT-5, ACT-7, ACT-8
# covers: TIM-1, TIM-2, TIM-5, TIM-10, TIM-11
def test_session_matches_model():
    examples = _model_examples()
    seed_value = _model_seed()
    print(f'session model: {examples} examples, seed {seed_value}')
    run_state_machine_as_test(
        seed(seed_value)(SessionMachine),
        settings=settings(
            max_examples=examples,
            deadline=None,
            database=DirectoryBasedExampleDatabase(str(EXAMPLE_DB)),
            derandomize=False,
            suppress_health_check=[HealthCheck.too_slow],
        ),
    )


def _model_examples() -> int:
    """Examples to run: R2S_MODEL_EXAMPLES, or the PR default of 30."""
    raw = os.environ.get('R2S_MODEL_EXAMPLES')
    if raw is None:
        return PR_EXAMPLES
    if not raw.isdigit() or int(raw) < 1:
        raise ValueError(f'R2S_MODEL_EXAMPLES must be a positive integer, got {raw!r}')
    return int(raw)


def _model_seed() -> int:
    """Seed to run with: R2S_MODEL_SEED, or the fixed gen suite seed."""
    raw = os.environ.get('R2S_MODEL_SEED')
    if raw is None:
        return SEED
    if not raw.isdigit():
        raise ValueError(f'R2S_MODEL_SEED must be a non-negative integer, got {raw!r}')
    return int(raw)


def handshake(pair: Pair, token: int = 1) -> None:
    """Run the full handshake to CONNECTED, comparing after every step."""
    pair.feed_frame(0, 0, bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))
    for index in range(4):
        pair.feed_frame(0, 1 + index, bytes((model.OP_TOPIC_REQ, index)))
        pair.feed_frame(0, 5 + index, bytes((model.OP_TOPIC_STATUS, TOPIC_IDS[index], 0)))
    pair.feed_frame(0, 9, bytes((model.OP_READY,)) + token.to_bytes(4, 'little'))


# covers: SES-8, SES-9
def test_timer_boundaries_against_the_library():
    pair = Pair()
    handshake(pair)
    pair.advance(499)
    assert pair.host.take_tx() == []
    assert pair.model.take_tx() == []
    pair.advance(1)
    pair.check('heartbeat at exactly 500 ms')
    pair.feed_frame(4, 0, b'')
    pair.advance(1999)
    assert pair.host.snapshot()['connected'] == model.CONNECTED
    pair.feed_frame(4, 1, b'')
    pair.advance(1999)
    assert pair.host.snapshot()['connected'] == model.CONNECTED
    pair.advance(1)
    pair.check('link timeout at exactly 2000 ms')


# covers: SES-11
def test_seq_restarts_after_rehandshake():
    pair = Pair()
    handshake(pair)
    pair.publish(1.5)
    pair.feed_frame(0, 10, bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))
    pair.publish(1.5)
    pair.check('publish after re-handshake reuses seq 0')


# covers: ERR-3, ERR-6
def test_not_connected_count_wraps_past_65535():
    pair = Pair()
    payload = struct.pack('<f', 1.5)
    for _ in range(70000):
        assert pair.host.publish_battery(1.5) == model.ERR_NOT_CONNECTED
        assert pair.model.publish(16, payload) == model.ERR_NOT_CONNECTED
    # The first failure sends count 1; the other 69999 wait, and 69999
    # past the wrap reads back as 4463 in the next connection.
    pair.feed_frame(0, 0, bytes((model.OP_HELLO_REQ, 2)))
    for index in range(4):
        pair.feed_frame(0, 1 + index, bytes((model.OP_TOPIC_REQ, index)))
        pair.feed_frame(0, 5 + index, bytes((model.OP_TOPIC_STATUS, TOPIC_IDS[index], 0)))
    pair.host.feed(wire(0, 9, bytes((model.OP_READY,)) + (1).to_bytes(4, 'little')))
    pair.model.feed(wire(0, 9, bytes((model.OP_READY,)) + (1).to_bytes(4, 'little')))
    pair.host.spin_now()
    pair.model.spin()
    expected = [model.encode_frame(5, 0, bytes((5, 16, 0x6F, 0x11, 0xFF)))]
    assert pair.host.take_tx() == expected
    assert pair.model.take_tx() == expected
    pair.check('wrapped count flushes on READY')


# covers: REL-2, REL-8
def test_action_response_retransmits_then_gives_up():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0)))
    for seq in range(4):
        # Heartbeats hold the link while the timer runs the response out.
        pair.feed_frame(4, seq, b'')
        pair.advance(500)
        if seq == 0:
            pair.check('action response retransmits at 500 ms')
    pair.check('action response drops after its retries')


# covers: SES-3
def test_time_frame_in_announcing_answers_hello():
    pair = Pair()
    pair.feed_frame(1, 0, bytes((model.OP_PING, 3)))
    pair.check('PING in ANNOUNCING answers hello')


# covers: SVR-1, SVR-5, SVR-6, REL-8
def test_service_request_refuses_and_response_acks_once():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(7, 0, bytes((model.OP_SVC_REQUEST,)))
    pair.feed_frame(7, 1, bytes((model.OP_SVC_REQUEST, 0, 0, 0)))
    pair.feed_frame(7, 2, bytes((model.OP_SVC_RESPONSE, 0, 0, model.SVC_OK)))
    pair.feed_frame(7, 3, bytes((model.OP_SVC_RESPONSE, 0, 1, model.SVC_OK)))
    pair.feed_frame(7, 4, bytes((model.OP_SVC_RESPONSE, 1, 2, model.SVC_BUSY + 1)))
    pair.check('short REQUEST refuses, RESPONSE acks and dedupes')


# covers: ACT-3, ACT-8, REL-8, REL-9
def test_action_goal_and_cancel_duplicates_then_busy():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0)))
    pair.feed_frame(8, 1, bytes((model.OP_ACT_GOAL, 0, 1, 0)))
    pair.feed_frame(8, 2, bytes((model.OP_ACT_CANCEL, 1, 0)))
    pair.feed_frame(8, 3, bytes((model.OP_ACT_CANCEL, 1, 0)))
    pair.feed_frame(8, 4, bytes((model.OP_ACT_GOAL, 2, 2, 0)))
    pair.feed_frame(8, 5, bytes((model.OP_ACT_CANCEL, 3, 1)))
    pair.check('duplicates ack once, new frames past full slots report busy')


def _busy_reports(frames: list[bytes]) -> bool:
    """Whether any captured frame carries an error busy report."""
    for frame in frames:
        decoded = rcobs_mod.decode(bytes(frame))
        if decoded[0] == model.ERROR_TOPIC and decoded[2] == model.ERR_TX_BUSY:
            return True
    return False


# covers: ERR-3
def test_busy_note_waits_out_its_window_after_a_nonzero_reboot():
    pair = Pair()
    pair.reset(5000)
    handshake(pair)
    pair.feed_frame(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0)))
    pair.feed_frame(8, 1, bytes((model.OP_ACT_GOAL, 0, 1, 0)))
    pair.feed_frame(8, 2, bytes((model.OP_ACT_CANCEL, 1, 0)))
    pair.feed_frame(8, 3, bytes((model.OP_ACT_CANCEL, 1, 0)))
    pair.feed_frame(8, 4, bytes((model.OP_ACT_GOAL, 2, 2, 0)))
    pair.feed_frame(8, 5, bytes((model.OP_ACT_CANCEL, 3, 1)))
    pair.advance(999)
    assert not _busy_reports(pair.last_host_tx), 'busy held inside the window'
    assert not _busy_reports(pair.last_model_tx), 'busy held inside the window'
    pair.advance(1)
    assert _busy_reports(pair.last_host_tx), 'busy sent at the window'
    assert _busy_reports(pair.last_model_tx), 'busy sent at the window'


# covers: ACT-1, ACT-3
def test_action_bad_lengths_refuse():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(8, 0, bytes((model.OP_ACT_GOAL, 0, 0)))
    pair.feed_frame(8, 1, bytes((model.OP_ACT_CANCEL, 1)))
    pair.feed_frame(8, 2, bytes((model.OP_ACT_CANCEL, 2, 0, 0, 0)))
    pair.check('short GOAL and off-size CANCEL refuse without an ack')


# covers: REL-2, REL-8
def test_action_ack_frees_queued_and_pending():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0)))
    pair.feed_frame(8, 1, bytes((model.OP_ACT_GOAL, 1, 1, 0)))
    pair.feed_frame(6, 0, bytes((model.ACT_CHANNEL, 0)))
    pair.check('acking the first response sends the pending one')
    pair.feed_frame(6, 1, bytes((model.ACT_CHANNEL, 1)))
    pair.check('acking the second response clears the stream')


# covers: TIM-1, TIM-2, TIM-10
def test_time_ping_and_bad_shapes():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(1, 0, bytes((model.OP_PING, 7)))
    pair.feed_frame(1, 1, bytes((model.OP_PING,)))
    pair.feed_frame(1, 2, b'')
    pair.feed_frame(1, 3, bytes((model.OP_CORRECTION, 1, 2)))
    pair.feed_frame(1, 4, bytes((0x09, 1, 2, 3)))
    pair.check('PING answers, short and unknown time frames refuse')


# covers: SES-2
def test_spin_tx_budget_holds_backlog_answers():
    pair = Pair()
    handshake(pair, token=9)
    for seq in range(10):
        data = wire(0, 10 + seq, bytes((model.OP_TOPIC_REQ, 0)))
        pair.host.queue(data)
        pair.model.feed(data)
    pair.host.spin_now()
    pair.model.spin()
    pair.check('two of ten queued answers sent')
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    for _ in range(4):
        pair.host.spin_now()
        pair.model.spin()
        pair.check('the next answers drain')
    assert len(pair.host.take_tx()) == 0
    assert len(pair.model.take_tx()) == 0
    assert pair.host.snapshot()['tx_seq'] == pair.model.snapshot()['tx_seq']


# covers: REL-1, REL-8, REL-4, REL-2
def test_spin_tx_budget_holds_back_status():
    pair = Pair()
    handshake(pair, token=9)
    pair.host.queue(wire(0, 10, bytes((model.OP_TOPIC_REQ, 0))))
    pair.model.feed(wire(0, 10, bytes((model.OP_TOPIC_REQ, 0))))
    pair.host.queue(wire(3, 0, bytes((PARAM_SET, 0, 0, 0))))
    pair.model.feed(wire(3, 0, bytes((PARAM_SET, 0, 0, 0))))
    pair.host.spin_now()
    pair.model.spin()
    pair.check('topic and ack sent, status held')
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('status sent next')


# covers: SES-9
def test_spin_tx_budget_holds_back_heartbeat():
    pair = Pair()
    handshake(pair, token=9)
    pair.advance(500)
    for seq in range(2):
        data = wire(0, 10 + seq, bytes((model.OP_TOPIC_REQ, 0)))
        pair.host.queue(data)
        pair.model.feed(data)
    pair.host.spin_now()
    pair.model.spin()
    pair.check('two answers sent, heartbeat held')
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('heartbeat sent next')


# covers: REL-2
def test_spin_tx_budget_holds_back_retry():
    pair = Pair()
    handshake(pair, token=9)
    pair.feed_frame(3, 0, bytes((PARAM_SET, 0, 0, 0)))
    for seq in range(2):
        data = wire(0, 10 + seq, bytes((model.OP_TOPIC_REQ, 0)))
        pair.host.queue(data)
        pair.model.feed(data)
    pair.advance(500)
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('retry and heartbeat sent next')


# covers: ERR-2, ERR-6
def test_spin_tx_budget_holds_back_error_report():
    pair = Pair()
    for seq in range(3):
        data = wire(0, seq, bytes((model.OP_TOPIC_STATUS, 0x42, 0)))
        pair.host.queue(data)
        pair.model.feed(data)
    pair.host.spin_now()
    pair.model.spin()
    pair.check('two reports sent, third held')
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('third report sent next')


# covers: REL-9, ERR-3
def test_spin_tx_budget_holds_back_busy_note():
    pair = Pair()
    handshake(pair, token=9)
    pair.feed_frame(3, 0, bytes((PARAM_SET, 0, 0, 0)))
    pair.feed_frame(3, 1, bytes((PARAM_SET, 1, 0, 1)))
    pair.advance(1001)
    pair.host.queue(wire(0, 2, bytes((model.OP_TOPIC_REQ, 0))))
    pair.model.feed(wire(0, 2, bytes((model.OP_TOPIC_REQ, 0))))
    pair.host.queue(wire(3, 2, bytes((PARAM_SET, 2, 0, 0))))
    pair.model.feed(wire(3, 2, bytes((PARAM_SET, 2, 0, 0))))
    pair.host.spin_now()
    pair.model.spin()
    pair.check('topic and ack sent, busy note held')
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('busy note and retry sent next')


# covers: SES-2, REL-2, REL-8
def test_spin_tx_budget_holds_back_act_response():
    pair = Pair()
    handshake(pair, token=9)
    pair.host.queue(wire(0, 10, bytes((model.OP_TOPIC_REQ, 0))))
    pair.model.feed(wire(0, 10, bytes((model.OP_TOPIC_REQ, 0))))
    pair.host.queue(wire(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0))))
    pair.model.feed(wire(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0))))
    pair.host.spin_now()
    pair.model.spin()
    pair.check('topic and ack sent, act response held')
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('act response sent next')


# covers: SES-2, REL-2
def test_spin_tx_budget_holds_back_act_retry():
    pair = Pair()
    handshake(pair, token=9)
    pair.feed_frame(8, 0, bytes((model.OP_ACT_GOAL, 0, 0, 0)))
    for seq in range(2):
        data = wire(0, 10 + seq, bytes((model.OP_TOPIC_REQ, 0)))
        pair.host.queue(data)
        pair.model.feed(data)
    pair.advance(500)
    assert len(pair.last_host_tx) == model.SPIN_MAX_TX
    pair.host.spin_now()
    pair.model.spin()
    pair.check('act retry and heartbeat sent next')


# covers: SES-1
def test_spin_limit_holds_backlog_frames():
    pair = Pair()
    handshake(pair, token=9)
    for seq in range(10):
        pair.host.queue(wire(4, seq, b''))
        pair.model.feed(wire(4, seq, b''))
    pair.host.spin_now()
    pair.model.spin()
    pair.check('eight of ten queued units processed')
    assert pair.host.snapshot()['counters'][0] == 18
    pair.host.spin_now()
    pair.model.spin()
    pair.check('the last two units processed')
    assert pair.host.snapshot()['counters'][0] == 20


# covers: FRM-4, FRM-5
def test_tx_seq_wraps_at_256():
    pair = Pair()
    handshake(pair)
    for _ in range(256):
        pair.publish(1.5)
    assert pair.host.snapshot()['tx_seq'] == [0, 0, 0, 0]
    pair.publish(1.5)
    pair.check('publish after the seq wraps reuses seq 0')


# covers: SES-1, FRM-14
def test_spin_budget_skips_dropped_units():
    pair = Pair()
    handshake(pair)
    pair.feed_raw(b'\x00' * 8 + wire(4, 0, b''))
    assert pair.host.snapshot()['counters'] == (11, 0, 0, 0)


# covers: PAR-1, PAR-2, PAR-6
def test_declare_answers_every_configured_type():
    pair = Pair()
    pair.feed_frame(3, 0, bytes((PARAM_REQ, 0)))
    pair.feed_frame(3, 1, bytes((PARAM_REQ, 1)))
    pair.feed_frame(3, 2, bytes((PARAM_REQ, 2)))
    assert pair.last_model_tx == [
        model.encode_frame(
            3,
            2,
            bytes((model.OP_PARAM_DECLARE, 2, model.PARAM_STRING, 0, 4))
            + b'name'
            + bytes((2,))
            + b'ab',
        )
    ]
    pair.feed_frame(3, 3, bytes((PARAM_REQ, 3)))
    assert pair.last_model_tx == [
        model.encode_frame(3, 3, bytes((model.OP_PARAM_STATUS, 0, 3, model.PARAM_UNKNOWN_INDEX)))
    ]


# covers: SES-10
def test_reserved_channel_in_announcing_answers_hello():
    pair = Pair()
    pair.feed_frame(2, 0, b'')
    assert len(pair.last_model_tx) == 1


# covers: ERR-2
def test_unknown_topic_status_reports_code_2():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(0, 10, bytes((model.OP_TOPIC_STATUS, 0x42, 0)))
    assert pair.last_model_tx == [model.encode_frame(5, 0, bytes((2, 0x42, 1, 0, 0xFF)))]


def _send_set(pair: Pair, seq: int, rel: int, index: int, value: bytes) -> None:
    """One SET through both sides; the check after it compares everything."""
    pair.feed_frame(3, seq, bytes((PARAM_SET, rel, index)) + value)


def _send_ack(pair: Pair, seq: int, rel: int) -> None:
    """One channel 6 ack through both sides."""
    pair.feed_frame(6, seq, bytes((model.PARAM_CHANNEL, rel)))


# covers: PAR-3, PAR-4, PAR-5, PAR-8, REL-1, REL-8, REL-4
def test_set_verdicts_cover_every_type_rule():
    pair = Pair()
    handshake(pair)
    seq3, seq6 = 0, 0
    _send_set(pair, seq3, 0, 0, b'\x01')
    seq3 += 1
    assert pair.model.snapshot()['params'][0] == (model.PARAM_BOOL, 1)
    _send_ack(pair, seq6, 0)
    seq6 += 1
    _send_set(pair, seq3, 1, 0, b'\x02')
    seq3 += 1
    _send_set(pair, seq3, 1, 0, b'')
    seq3 += 1
    _send_ack(pair, seq6, 1)
    seq6 += 1
    _send_set(pair, seq3, 2, 1, b'\x01\x02\x03\x04')
    seq3 += 1
    _send_ack(pair, seq6, 2)
    seq6 += 1
    _send_set(pair, seq3, 3, 1, (7).to_bytes(8, 'little'))
    seq3 += 1
    _send_ack(pair, seq6, 3)
    seq6 += 1
    _send_set(pair, seq3, 4, 2, b'\x80')
    seq3 += 1
    _send_set(pair, seq3, 4, 2, b'\x03ab\x00')
    seq3 += 1
    _send_set(pair, seq3, 4, 2, b'\x05ab')
    seq3 += 1
    _send_set(pair, seq3, 4, 2, b'\x08' + b'12345678')
    seq3 += 1
    _send_ack(pair, seq6, 4)
    seq6 += 1
    _send_set(pair, seq3, 5, 2, b'\x02xy')
    seq3 += 1
    assert pair.model.snapshot()['params'][2] == (model.PARAM_STRING, b'xy')
    _send_ack(pair, seq6, 5)
    seq6 += 1
    _send_set(pair, seq3, 6, 9, b'\x00')
    seq3 += 1
    _send_ack(pair, seq6, 6)
    seq6 += 1
    _send_set(pair, seq3, 6, 9, b'\x00')
    _send_set(pair, seq3 + 1, 11, 0, b'\x00')


# covers: REL-1, REL-2, REL-4
def test_pending_retransmit_and_giveup():
    pair = Pair()
    handshake(pair)
    pair.feed_frame(3, 0, bytes((PARAM_SET, 0, 0, 0)))
    pair.feed_frame(3, 1, bytes((PARAM_SET, 1, 0, 1)))
    assert pair.last_model_tx == [model.encode_frame(6, 1, bytes((model.PARAM_CHANNEL, 1)))]
    pair.feed_frame(6, 0, bytes((model.PARAM_CHANNEL, 9)))
    pair.feed_frame(6, 1, bytes((model.PARAM_CHANNEL + 1, 0)))
    pair.feed_frame(6, 2, bytes((model.PARAM_CHANNEL,)))
    pair.feed_frame(6, 3, bytes((model.PARAM_CHANNEL, 0)))
    assert pair.last_model_tx == [
        model.encode_frame(3, 1, bytes((model.OP_PARAM_STATUS, 1, 0, 0)))
    ]
    pair.advance(499)
    assert pair.last_model_tx == []
    pair.advance(1)
    assert model.encode_frame(3, 2, bytes((model.OP_PARAM_STATUS, 1, 0, 0))) in pair.last_model_tx
    seq4 = 0
    for _ in range(3):
        pair.feed_frame(4, seq4, b'')
        seq4 += 1
        pair.advance(500)
    assert pair.model.snapshot()['counters'][3] == 1
    pair.advance(500)
    assert pair.model.snapshot()['counters'][3] == 1
