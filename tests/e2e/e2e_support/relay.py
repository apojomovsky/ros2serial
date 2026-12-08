# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""One serial line between two pty slaves, joined by a relay thread.

Bytes written on one slave come out of the other, so the bridge and the
firmware each open a plain serial device. The test images carry no socat,
hence the thread. Each end opens its slave by name; this thread joins the
two masters.
"""

import os
import pty
import select
import sys
import threading
import time
import tty


class DirectionCounts:
    """Cumulative byte counters for one relay direction."""

    def __init__(self):
        self.bytes_in = 0
        self.bytes_out = 0
        self.dropped = 0

    def copy(self):
        """An independent snapshot, so readers never see a half update."""
        out = DirectionCounts()
        out.__dict__.update(self.__dict__)
        return out


class PtyRelay:
    """Two pty slaves tied master to master, forwarding both ways."""

    def __init__(self, write_timeout=1.0):
        self._mcu_master, mcu_slave = pty.openpty()
        self._host_master, host_slave = pty.openpty()
        self.mcu_port = os.ttyname(mcu_slave)
        self.host_port = os.ttyname(host_slave)
        os.close(mcu_slave)
        os.close(host_slave)
        # Non-blocking masters: select can report a master readable while its
        # slave is still closed, and a slave opened between select and read
        # would turn that blocking read into a wait for data that never comes.
        os.set_blocking(self._mcu_master, False)
        os.set_blocking(self._host_master, False)
        # A write that keeps failing stalls the thread's other direction,
        # so the retry stays bounded and the rest counts as dropped.
        self._write_timeout = write_timeout
        self._lock = threading.Lock()
        self._mcu_to_host = DirectionCounts()
        self._host_to_mcu = DirectionCounts()

    def counts(self):
        """A snapshot of both directions' counters, keyed by direction."""
        with self._lock:
            return {
                'mcu_to_host': self._mcu_to_host.copy(),
                'host_to_mcu': self._host_to_mcu.copy(),
            }

    def start(self):
        """Serve both directions until stop is called."""
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='pty-relay', daemon=True)
        self._thread.start()

    def _drop(self, state, direction, view, error):
        # The deadline passed with bytes still unsent: count the rest as
        # dropped and log the direction with the byte count.
        with self._lock:
            state.dropped += len(view)
        print(
            f'r2s-e2e: pty relay dropped {len(view)} bytes {direction}: {error}',
            file=sys.stderr,
        )

    def _forward(self, source, target, state, direction):
        # A master reads EIO until its slave is open and after it closes, so
        # a failure here only skips one turn: both processes open their slaves
        # just after this thread starts.
        try:
            chunk = os.read(source, 4096)
        except OSError:
            time.sleep(0.005)
            return
        if not chunk:
            return
        with self._lock:
            state.bytes_in += len(chunk)
        view = memoryview(chunk)
        deadline = time.monotonic() + self._write_timeout
        while view:
            try:
                written = os.write(target, view)
            except OSError as error:
                if time.monotonic() >= deadline:
                    self._drop(state, direction, view, error)
                    return
                time.sleep(0.005)
                continue
            if written == 0:
                # A zero return wrote nothing, so it retries like a
                # transient error instead of spinning past the deadline.
                if time.monotonic() >= deadline:
                    self._drop(state, direction, view, 'write timed out')
                    return
                time.sleep(0.005)
                continue
            with self._lock:
                state.bytes_out += written
            view = view[written:]

    def _run(self):
        while not self._stop.is_set():
            readable, _, _ = select.select([self._mcu_master, self._host_master], [], [], 0.05)
            for source in readable:
                if source == self._mcu_master:
                    self._forward(source, self._host_master, self._mcu_to_host, 'mcu_to_host')
                else:
                    self._forward(source, self._mcu_master, self._host_to_mcu, 'host_to_mcu')

    def stop(self):
        """Join the thread, report the counters and close both masters.

        Raises RuntimeError and closes nothing when the thread did not exit,
        so a live thread never loses its descriptors to number reuse.
        """
        self._stop.set()
        self._thread.join(timeout=5.0)
        if self._thread.is_alive():
            raise RuntimeError('pty relay thread did not exit')
        counts = self.counts()
        print(
            'r2s-e2e: pty relay counters'
            f' mcu_to_host in={counts["mcu_to_host"].bytes_in}'
            f' out={counts["mcu_to_host"].bytes_out}'
            f' dropped={counts["mcu_to_host"].dropped}'
            f' host_to_mcu in={counts["host_to_mcu"].bytes_in}'
            f' out={counts["host_to_mcu"].bytes_out}'
            f' dropped={counts["host_to_mcu"].dropped}',
            file=sys.stderr,
        )
        os.close(self._mcu_master)
        os.close(self._host_master)


class PtyLink:
    """A shuttle joining two existing pty slaves, for firmware with its own pty.

    The simavr harness announces a pty instead of taking one, so the fault
    proxy cannot sit on its port directly: this link opens the harness slave
    and the proxy's MCU slave by name and copies both ways until stopped.
    Byte counts stay cumulative across restarts of either end, so a respawn
    mid-scenario never resets them.
    """

    def __init__(self, first, second, write_timeout=1.0):
        self._first_port = first
        self._second_port = second
        self._write_timeout = write_timeout
        self._lock = threading.Lock()
        self._first_to_second = DirectionCounts()
        self._second_to_first = DirectionCounts()

    def counts(self):
        """A snapshot of both directions' counters, keyed by direction."""
        with self._lock:
            return {
                'first_to_second': self._first_to_second.copy(),
                'second_to_first': self._second_to_first.copy(),
            }

    def start(self):
        """Open both slaves raw and serve both directions until stop is called."""
        self._first = os.open(self._first_port, os.O_RDWR | os.O_NOCTTY)
        try:
            self._second = os.open(self._second_port, os.O_RDWR | os.O_NOCTTY)
        except OSError:
            os.close(self._first)
            raise
        tty.setraw(self._first)
        tty.setraw(self._second)
        os.set_blocking(self._first, False)
        os.set_blocking(self._second, False)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='pty-link', daemon=True)
        self._thread.start()

    def _forward(self, source, target, state, direction):
        # A master reads EIO until its slave is open and after it closes, so
        # a failure here only skips one turn: both ends open their slaves
        # just after this thread starts.
        try:
            chunk = os.read(source, 4096)
        except OSError:
            time.sleep(0.005)
            return
        if not chunk:
            return
        with self._lock:
            state.bytes_in += len(chunk)
        view = memoryview(chunk)
        deadline = time.monotonic() + self._write_timeout
        while view:
            try:
                written = os.write(target, view)
            except OSError as error:
                if time.monotonic() >= deadline:
                    self._drop(state, direction, view, error)
                    return
                time.sleep(0.005)
                continue
            if written == 0:
                # A zero return wrote nothing, so it retries like a
                # transient error instead of spinning past the deadline.
                if time.monotonic() >= deadline:
                    self._drop(state, direction, view, 'write timed out')
                    return
                time.sleep(0.005)
                continue
            with self._lock:
                state.bytes_out += written
            view = view[written:]

    def _drop(self, state, direction, view, error):
        # The deadline passed with bytes still unsent: count the rest as
        # dropped and log the direction with the byte count.
        with self._lock:
            state.dropped += len(view)
        print(
            f'r2s-e2e: pty link dropped {len(view)} bytes {direction}: {error}',
            file=sys.stderr,
        )

    def _run(self):
        while not self._stop.is_set():
            readable, _, _ = select.select([self._first, self._second], [], [], 0.05)
            for source in readable:
                if source == self._first:
                    self._forward(source, self._second, self._first_to_second, 'first_to_second')
                else:
                    self._forward(source, self._first, self._second_to_first, 'second_to_first')

    def stop(self):
        """Join the thread, report the counters and close both slaves.

        Raises RuntimeError and closes nothing when the thread did not exit,
        so a live thread never loses its descriptors to number reuse.
        """
        self._stop.set()
        self._thread.join(timeout=5.0)
        if self._thread.is_alive():
            raise RuntimeError('pty link thread did not exit')
        counts = self.counts()
        print(
            'r2s-e2e: pty link counters'
            f' first_to_second in={counts["first_to_second"].bytes_in}'
            f' out={counts["first_to_second"].bytes_out}'
            f' dropped={counts["first_to_second"].dropped}'
            f' second_to_first in={counts["second_to_first"].bytes_in}'
            f' out={counts["second_to_first"].bytes_out}'
            f' dropped={counts["second_to_first"].dropped}',
            file=sys.stderr,
        )
        os.close(self._first)
        os.close(self._second)
