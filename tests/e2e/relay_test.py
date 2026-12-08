# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Unit tests for the plain pty relay, with no ROS in the loop.

Run directly: `python3 tests/e2e/relay_test.py`. The launch suite runs
it before any scenario, so a broken relay fails fast instead of mid-handshake.
"""

import io
import os
import pty
import select
import time
import tty
import unittest
from contextlib import redirect_stderr
from unittest import mock

from e2e_support import relay


def open_raw(port):
    """Open a pty slave with no line processing, so every byte passes through."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    return fd


def read_available(fd, size=65536):
    """Drain what arrives, stopping after a quiet gap; the host is shared.

    Fixed sleeps flake under other agents' builds, so this polls until the
    flow goes quiet instead, with a generous deadline for a loaded runner.
    """
    out = b''
    deadline = time.monotonic() + 30.0
    idle_since = None
    while time.monotonic() < deadline:
        readable, _, _ = select.select([fd], [], [], 0.05)
        if not readable:
            if out and idle_since is not None and time.monotonic() - idle_since > 0.5:
                return out
            continue
        chunk = os.read(fd, size)
        if chunk:
            out += chunk
            idle_since = time.monotonic()
    raise AssertionError(f'flow never went quiet, {len(out)} bytes so far')


def wait_for(predicate, what):
    """Poll predicate until it holds, with a generous deadline for a loaded runner."""
    deadline = time.monotonic() + 30.0
    while not predicate():
        assert time.monotonic() < deadline, f'{what} never happened'
        time.sleep(0.05)


class TestCounters(unittest.TestCase):
    def test_clean_flow_counts_bytes_both_ways(self):
        link = relay.PtyRelay()
        link.start()
        try:
            mcu = open_raw(link.mcu_port)
            host = open_raw(link.host_port)
            try:
                payload = bytes(range(1, 256)) * 4
                os.write(mcu, payload)
                self.assertEqual(read_available(host), payload)
                os.write(host, payload)
                self.assertEqual(read_available(mcu), payload)
            finally:
                os.close(mcu)
                os.close(host)
            counts = link.counts()
            for direction in ('mcu_to_host', 'host_to_mcu'):
                self.assertEqual(counts[direction].bytes_in, len(payload))
                self.assertEqual(counts[direction].bytes_out, len(payload))
                self.assertEqual(counts[direction].dropped, 0)
        finally:
            link.stop()


class TestDrops(unittest.TestCase):
    def test_transient_write_error_is_retried_not_discarded(self):
        link = relay.PtyRelay()
        link.start()
        try:
            mcu = open_raw(link.mcu_port)
            host = open_raw(link.host_port)
            try:
                payload = bytes(range(1, 128)) * 8
                slaves = (mcu, host)
                real_write = os.write
                attempts = []

                def flaky(fd, data):
                    if fd not in slaves and len(attempts) < 2:
                        attempts.append(fd)
                        raise OSError('transient pty backpressure')
                    return real_write(fd, data)

                with mock.patch.object(os, 'write', side_effect=flaky):
                    os.write(mcu, payload)
                    self.assertEqual(read_available(host), payload)
                self.assertEqual(len(attempts), 2)
                self.assertEqual(link.counts()['mcu_to_host'].dropped, 0)
            finally:
                os.close(mcu)
                os.close(host)
        finally:
            link.stop()

    def test_short_write_is_completed_not_counted(self):
        link = relay.PtyRelay()
        link.start()
        try:
            mcu = open_raw(link.mcu_port)
            host = open_raw(link.host_port)
            try:
                payload = bytes(range(1, 128)) * 4
                slaves = (mcu, host)
                real_write = os.write
                shortened = []

                def short(fd, data):
                    if fd not in slaves and not shortened:
                        shortened.append(fd)
                        return real_write(fd, data[:3])
                    return real_write(fd, data)

                with mock.patch.object(os, 'write', side_effect=short):
                    os.write(mcu, payload)
                    self.assertEqual(read_available(host), payload)
                self.assertEqual(len(shortened), 1)
                counts = link.counts()['mcu_to_host']
                self.assertEqual(counts.bytes_out, len(payload))
                self.assertEqual(counts.dropped, 0)
            finally:
                os.close(mcu)
                os.close(host)
        finally:
            link.stop()

    def test_zero_length_write_is_retried(self):
        link = relay.PtyRelay(write_timeout=0.2)
        link.start()
        try:
            mcu = open_raw(link.mcu_port)
            host = open_raw(link.host_port)
            try:
                payload = bytes(range(1, 128)) * 4
                slaves = (mcu, host)
                real_write = os.write
                zeroed = []

                def zero_once(fd, data):
                    if fd not in slaves and not zeroed:
                        zeroed.append(fd)
                        return 0
                    return real_write(fd, data)

                with mock.patch.object(os, 'write', side_effect=zero_once):
                    os.write(mcu, payload)
                    self.assertEqual(read_available(host), payload)
                self.assertEqual(len(zeroed), 1)
                counts = link.counts()['mcu_to_host']
                self.assertEqual(counts.bytes_out, len(payload))
                self.assertEqual(counts.dropped, 0)
            finally:
                os.close(mcu)
                os.close(host)
        finally:
            link.stop()

    def test_persistent_write_error_is_counted_and_logged(self):
        link = relay.PtyRelay(write_timeout=0.2)
        link.start()
        try:
            mcu = open_raw(link.mcu_port)
            host = open_raw(link.host_port)
            try:
                payload = b'hello relay'
                slaves = (mcu, host)
                real_write = os.write

                def failing(fd, data):
                    if fd not in slaves:
                        raise OSError('slave gone')
                    return real_write(fd, data)

                logged = io.StringIO()
                with mock.patch.object(os, 'write', side_effect=failing):
                    with redirect_stderr(logged):
                        os.write(mcu, payload)
                        wait_for(
                            lambda: (
                                link.counts()['mcu_to_host'].dropped == len(payload)
                                and str(len(payload)) in logged.getvalue()
                            ),
                            'dropped bytes were never counted and logged',
                        )
                self.assertIn(str(len(payload)), logged.getvalue())
            finally:
                os.close(mcu)
                os.close(host)
        finally:
            link.stop()


class TestStop(unittest.TestCase):
    def test_stop_raises_and_keeps_fds_when_thread_did_not_exit(self):
        link = relay.PtyRelay()
        link.start()
        real_is_set = link._stop.is_set
        link._stop.is_set = lambda: False
        try:
            with self.assertRaises(RuntimeError):
                link.stop()
            os.fstat(link._mcu_master)
            os.fstat(link._host_master)
        finally:
            link._stop.is_set = real_is_set
            link.stop()

    def test_clean_stop_reports_counters(self):
        link = relay.PtyRelay()
        link.start()
        mcu = open_raw(link.mcu_port)
        host = open_raw(link.host_port)
        try:
            os.write(mcu, b'ping')
            self.assertEqual(read_available(host), b'ping')
        finally:
            os.close(mcu)
            os.close(host)
        logged = io.StringIO()
        with redirect_stderr(logged):
            link.stop()
        report = logged.getvalue()
        self.assertIn('mcu_to_host', report)
        self.assertIn('host_to_mcu', report)


class TestPtyLink(unittest.TestCase):
    def test_clean_flow_counts_bytes_both_ways(self):
        first_master, first_slave = pty.openpty()
        second_master, second_slave = pty.openpty()
        first_port = os.ttyname(first_slave)
        second_port = os.ttyname(second_slave)
        os.close(first_slave)
        os.close(second_slave)
        link = relay.PtyLink(first_port, second_port)
        link.start()
        try:
            payload = bytes(range(1, 256)) * 4
            os.write(first_master, payload)
            self.assertEqual(read_available(second_master), payload)
            os.write(second_master, payload)
            self.assertEqual(read_available(first_master), payload)
            counts = link.counts()
            self.assertEqual(counts['first_to_second'].bytes_in, len(payload))
            self.assertEqual(counts['first_to_second'].bytes_out, len(payload))
            self.assertEqual(counts['first_to_second'].dropped, 0)
            self.assertEqual(counts['second_to_first'].bytes_in, len(payload))
            self.assertEqual(counts['second_to_first'].bytes_out, len(payload))
            self.assertEqual(counts['second_to_first'].dropped, 0)
        finally:
            os.close(first_master)
            os.close(second_master)
            link.stop()

    def test_stop_reports_counters(self):
        first_master, first_slave = pty.openpty()
        second_master, second_slave = pty.openpty()
        first_port = os.ttyname(first_slave)
        second_port = os.ttyname(second_slave)
        os.close(first_slave)
        os.close(second_slave)
        link = relay.PtyLink(first_port, second_port)
        link.start()
        try:
            os.write(first_master, b'ping')
            self.assertEqual(read_available(second_master), b'ping')
        finally:
            os.close(first_master)
            os.close(second_master)
        logged = io.StringIO()
        with redirect_stderr(logged):
            link.stop()
        report = logged.getvalue()
        self.assertIn('first_to_second', report)
        self.assertIn('second_to_first', report)


if __name__ == '__main__':
    unittest.main()
