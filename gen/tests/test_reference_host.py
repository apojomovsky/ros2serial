# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""HostSession guards: the defensive checks report through MessageError.

The driver talks to the compiled C core through ctypes, so these tests steer
a scripted stand-in library at the failure returns the guards check: a
configure refusal, a missing TX frame, a missing parameter entry, and a
recorded fake port misuse.
"""

from types import SimpleNamespace

import pytest
from r2s_gen.msgs import MessageError
from r2s_gen.reference import host as host_mod


def _driver(**calls):
    """A HostSession driving a scripted library instead of the C core."""
    driver = object.__new__(host_mod.HostSession)
    driver.lib = SimpleNamespace(**calls)
    return driver


def test_a_configure_refusal_is_an_error():
    driver = _driver(
        fake_port_reset=lambda: None,
        fake_port_set_tick=lambda _tick: None,
        r2s_test_reset=lambda: None,
        r2s_handwritten_configure=lambda: 1,
    )

    with pytest.raises(MessageError) as caught:
        driver.reset()

    assert str(caught.value) == (
        'r2s_handwritten_configure: the handwritten firmware did not configure;'
        ' rebuild the host library'
    )


def test_a_missing_tx_frame_is_an_error():
    driver = _driver(
        fake_port_tx_frame_count=lambda: 1,
        fake_port_tx_frame=lambda _index, _size: None,
        fake_port_tx_clear=lambda: None,
    )

    with pytest.raises(MessageError) as caught:
        driver.take_tx()

    assert str(caught.value) == (
        'fake_port_tx_frame: the TX frame pointer is missing; rebuild the host library'
    )


def test_a_missing_parameter_entry_is_an_error():
    driver = _driver(
        r2s_params_count=lambda: 1,
        r2s_params_get=lambda _index: None,
    )

    with pytest.raises(MessageError) as caught:
        driver.param_values()

    assert str(caught.value) == (
        'r2s_params_get: the parameter entry pointer is missing; rebuild the host library'
    )


def test_a_recorded_fake_port_misuse_is_an_error():
    driver = _driver(r2s_host_error=lambda: b'fake misuse')

    with pytest.raises(MessageError) as caught:
        driver.check_error()

    assert str(caught.value) == ('r2s_host_error: fake misuse; fix the recorded fake port misuse')
