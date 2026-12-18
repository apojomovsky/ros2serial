# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The deliberately injected session bugs, found through the same comparison.

libr2s_host_injected.so builds the same sources with
R2S_TEST_INJECT_READY_ZERO_TOKEN, which accepts a READY token of 0 against
SES-10. The first tests drive the zero-token READY at both libraries: the
clean one agrees with the model, the injected one diverges, and the shared
comparison reports it. A short READY is refused by both builds.

libr2s_host_retry.so builds the same sources with
R2S_TEST_INJECT_KEEP_RXREL, which keeps the last applied rel_seq past a
re-handshake against REL-5. The last tests drive a SET, a re-handshake and
the same SET again: the clean library applies it twice and agrees with the
model, while the injected one mistakes it for a duplicate, acks it without
applying it, and sends no verdict, so a real caller would exhaust its
request retry. The sequence needs a SET, a re-handshake and the same rel
again in one run, which the 30-example PR profile rarely assembles; the
3000-example nightly profile covers such runs against the clean library,
and the tests below pin the exact sequence against the injected one.
"""

import pytest
from r2s_gen.reference import host as host_mod
from r2s_gen.reference import session as model
from session_harness import TOPIC_IDS
from session_harness import Pair
from session_harness import wire


def handshake_to_ready(pair: Pair, token: bytes) -> None:
    """Every step but the READY, compared; the caller sends the READY."""
    pair.feed_frame(0, 0, bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))
    for index in range(4):
        pair.feed_frame(0, 1 + index, bytes((model.OP_TOPIC_REQ, index)))
        pair.feed_frame(0, 5 + index, bytes((model.OP_TOPIC_STATUS, TOPIC_IDS[index], 0)))
    pair.host.feed(wire(0, 9, bytes((model.OP_READY,)) + token))
    pair.model.feed(wire(0, 7, bytes((model.OP_READY,)) + token))
    pair.model.spin()


def injected_pair() -> Pair:
    """Build the pair on the injected-bug library, built by build-host-lib.sh."""
    try:
        return Pair(host_mod.find_library('libr2s_host_injected.so'))
    except FileNotFoundError as err:
        pytest.skip(f'no injected library here; an isolated build skips model tests: {err}')


def retry_pair() -> Pair:
    """Build the pair on the retry-injected library, built by build-host-lib.sh."""
    try:
        return Pair(host_mod.find_library('libr2s_host_retry.so'))
    except FileNotFoundError as err:
        pytest.skip(f'no retry library here; an isolated build skips model tests: {err}')


def handshake(pair: Pair) -> None:
    """The full handshake to CONNECTED, compared after every step."""
    pair.feed_frame(0, 0, bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))
    for index in range(4):
        pair.feed_frame(0, 1 + index, bytes((model.OP_TOPIC_REQ, index)))
        pair.feed_frame(0, 5 + index, bytes((model.OP_TOPIC_STATUS, TOPIC_IDS[index], 0)))
    pair.feed_frame(0, 9, bytes((model.OP_READY,)) + (1).to_bytes(4, 'little'))


def set_led_then_rehandshake(pair: Pair) -> None:
    """One SET, one quiet retry interval, and a re-handshake, compared every step."""
    handshake(pair)
    pair.feed_frame(3, 0, bytes((model.OP_PARAM_SET, 0, 0, 1)))
    pair.advance(500)
    pair.feed_frame(0, 10, bytes((model.OP_HELLO_REQ, model.PROTOCOL_VERSION)))
    handshake(pair)


@pytest.fixture(autouse=True)
def _needs_host_lib():
    """Skip when libr2s_host is absent: an isolated build stages no C core."""
    try:
        host_mod.find_library()
    except FileNotFoundError as err:
        pytest.skip(f'no libr2s_host here; an isolated build skips model tests: {err}')


# covers: SES-10
def test_zero_token_ready_agrees_on_the_clean_library():
    pair = Pair()
    handshake_to_ready(pair, bytes(4))
    pair.check('zero-token READY on the clean library')
    assert pair.host.snapshot()['connected'] == model.ANNOUNCING
    assert pair.model.snapshot()['connected'] == model.ANNOUNCING


# covers: SES-10
def test_zero_token_ready_diverges_on_the_injected_library():
    pair = injected_pair()
    handshake_to_ready(pair, bytes(4))
    with pytest.raises(AssertionError, match='state differs'):
        pair.check('zero-token READY on the injected library')
    assert pair.model.snapshot()['connected'] == model.ANNOUNCING
    assert pair.host.snapshot()['connected'] == model.CONNECTED


# covers: SES-10
def test_short_ready_is_refused_by_both_libraries():
    for make in (Pair, injected_pair):
        pair = make()
        handshake_to_ready(pair, b'\x01\x02\x03')
        pair.check('short READY')
        assert pair.host.snapshot()['connected'] == model.ANNOUNCING


# covers: REL-2, REL-5, REL-8
def test_retry_state_drops_on_rehandshake_on_the_clean_library():
    pair = Pair()
    set_led_then_rehandshake(pair)
    pair.feed_frame(3, 0, bytes((model.OP_PARAM_SET, 0, 0, 1)))
    pair.check('repeated SET past a re-handshake applies again')
    assert pair.host.snapshot()['params'] == pair.model.snapshot()['params']


# covers: REL-2, REL-5, REL-8
def test_retry_divergence_repeats_for_a_second_pair():
    # The injected keep stops at the test reset, so a second pair in this
    # process repeats the first run instead of mistaking its first SET for
    # a retry. Runners that execute the suite twice in one process need it.
    for _ in range(2):
        pair = retry_pair()
        set_led_then_rehandshake(pair)
        with pytest.raises(AssertionError, match='TX differs'):
            pair.feed_frame(3, 0, bytes((model.OP_PARAM_SET, 0, 0, 1)))


# covers: REL-2, REL-5, REL-8
def test_retry_state_kept_on_rehandshake_diverges_on_the_retry_library():
    pair = retry_pair()
    set_led_then_rehandshake(pair)
    with pytest.raises(AssertionError, match='TX differs'):
        pair.feed_frame(3, 0, bytes((model.OP_PARAM_SET, 0, 0, 1)))
    # The injected build acks the repeated SET as a duplicate and sends no
    # verdict, while the model answers with the applied STATUS.
    assert pair.last_host_tx == [model.encode_frame(6, 0, bytes((model.PARAM_CHANNEL, 0)))]
    assert pair.last_model_tx == pair.last_host_tx + [
        model.encode_frame(3, 0, bytes((model.OP_PARAM_STATUS, 0, 0, model.PARAM_APPLIED)))
    ]
