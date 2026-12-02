#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""USB-serial latency hardware run for ticket 719, driven by usb_latency.sh.

Question: on a real board behind a USB-serial bridge chip, does the
bridge's low_latency request take effect, and does it move round-trip
latency? The driver answers in three parts, all printed as one table row:
whether ASYNC_LOW_LATENCY sticks on the port across the bridge's open
(TIOCGSERIAL read back before the bridge starts and after it stops), the
FTDI latency_timer sysfs value where the chip is FTDI, and the
publish-to-echo p50/p99 over the real port with the echo sketch from
benchmark/bridge/usb_echo running on the board.

The flag is read while the bridge does not hold the port, because the
bridge opens it exclusively: read the baseline first, run the bridge, read
again. TIOCGSERIAL is best effort: drivers that do not implement it fail
the ioctl, and the report says `unknown` instead of guessing.
"""

import argparse
import fcntl
import importlib.util
import json
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent

# Linux serial_struct ioctls and the low-latency flag bit.
TIOCGSERIAL = 0x541E
ASYNC_LOW_LATENCY = 0x2000
# The flag word is the fifth 32-bit field of struct serial_struct on every
# architecture (type, line, port, irq, flags, all 4 bytes), so offset 16 is
# stable even though the struct's tail differs by word size. The buffer is
# deliberately larger than the struct (72 bytes on x86_64): the kernel
# writes the whole struct, and a short buffer would overflow.
SERIAL_BUFFER_BYTES = 128
FLAGS_OFFSET = 16


def load_latency():
    """Reuse the publish-to-echo ruler from the latency script."""
    spec = importlib.util.spec_from_file_location('r2s_latency', HERE / 'outbound_latency.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_low_latency_flag(port):
    """ASYNC_LOW_LATENCY as the driver reports it, or None when unknown."""
    try:
        with open(port, 'rb') as handle:
            raw = fcntl.ioctl(handle, TIOCGSERIAL, bytes(SERIAL_BUFFER_BYTES))
    except OSError:
        return None
    (flags,) = struct.unpack_from('i', raw, FLAGS_OFFSET)
    return bool(flags & ASYNC_LOW_LATENCY)


def latency_timer(port):
    """FTDI latency_timer sysfs value in ms, or None off FTDI."""
    node = Path('/sys/bus/usb-serial/devices') / Path(port).name / 'latency_timer'
    try:
        return int(node.read_text(encoding='utf-8').strip())
    except (OSError, ValueError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge', required=True, help='the r2s_bridge executable')
    parser.add_argument('--port', required=True, help='the board serial port')
    parser.add_argument('--low-latency', dest='low_latency', action='store_true', default=True)
    parser.add_argument('--no-low-latency', dest='low_latency', action='store_false')
    parser.add_argument('--boot-wait-ms', type=int, default=2500)
    parser.add_argument('--samples', type=int, default=50, help='echoes to time')
    parser.add_argument('--period', type=float, default=0.5, help='seconds between samples')
    parser.add_argument('--json', action='store_true', help='print the row as JSON')
    args = parser.parse_args()
    latency = load_latency()

    flag_before = read_low_latency_flag(args.port)
    timer = latency_timer(args.port)
    import rclpy

    try:
        row = latency.measure(
            Path(args.bridge),
            None,
            args.samples,
            args.period,
            latency.load_idle_cpu(),
            port=args.port,
            low_latency=args.low_latency,
            boot_wait_ms=args.boot_wait_ms,
        )
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    # The bridge has exited by now, so the port is free to read back: the
    # flag is driver state and survives the close when the ioctl took effect.
    time.sleep(1)
    flag_after = read_low_latency_flag(args.port)
    row.update(
        {
            'port': args.port,
            'low_latency_param': args.low_latency,
            'flag_before': flag_before,
            'flag_after': flag_after,
            'ftdi_latency_timer_ms': timer,
        }
    )
    # With --json the output is machine-readable only, so a saved run
    # parses back without scraping the human row.
    if not args.json:
        print(
            f'usb latency: {args.port} low_latency={args.low_latency}: '
            f'flag {flag_before} -> {flag_after}, '
            f'ftdi timer {timer}, '
            f'p50 {row["p50_ms"]} ms p99 {row["p99_ms"]} ms',
            flush=True,
        )
    else:
        print(json.dumps(row, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
