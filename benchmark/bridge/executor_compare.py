#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Single-threaded spin against the callback-group events executor.

Question: does rclcpp's EventsCBGExecutor move the bridge's idle CPU, its
10 Hz CPU or its host-to-MCU latency? The standalone executor_bridge binary
loads the shipped r2s_bridge::Bridge component from the bridge build and
spins it with the executor R2S_BENCH_EXECUTOR names: `single` is
rclcpp::spin, the pre-#765 baseline, while `events` is
EventsCBGExecutor with one thread, the shipped behavior. One thread keeps every callback
serialized, so the link table and the session poll stay on the
single-threaded contract the bridge relies on after #726.

Method. The same pty pair and the same rulers as the other bridge
benchmarks: idle_cpu.measure for idle and 10 Hz CPU, outbound_latency for
publish-to-echo p50/p99. Each executor row also checks the link behaves:
the handshake connects, echoes round-trip inside the latency run, and the
idle rows show wakeups, so a bridge that died mid-window cannot read as
fast. The bridge and e2e suites keep the shipped executor; this notes only
what the benchmark link shows.
"""

import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent

EXECUTORS = ('single', 'events')

# A bridge that died after the handshake would read as idle: the window
# would hold no wakeups at all, so zero wakeups fails the row.
MIN_WAKEUPS_S = 0.5


def load_helpers():
    """Reuse the pty relay, probes and rulers from the sibling scripts."""
    loaded = {}
    for name, filename in (
        ('idle', 'idle_cpu.py'),
        ('latency', 'outbound_latency.py'),
    ):
        spec = importlib.util.spec_from_file_location(f'r2s_{name}', HERE / filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        loaded[name] = module
    return loaded


def cpu_rows(helpers, bridge_bin, firmware_bin, window_s):
    """Idle and 10 Hz CPU with one rclpy lifetime around both rows."""
    import rclpy

    idle = helpers['idle']
    try:
        node, link_states = idle.open_probe()
        try:
            idle_row = idle.measure(bridge_bin, firmware_bin, 0, window_s, (node, link_states))
            link_states.clear()
            busy_row = idle.measure(bridge_bin, firmware_bin, 10, window_s, (node, link_states))
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
    for row in (idle_row, busy_row):
        if row['wakeups_s'] < MIN_WAKEUPS_S:
            raise SystemExit(f'bridge showed no wakeups under {bridge_bin}: {row}')
    return idle_row, busy_row


def latency_row(helpers, bridge_bin, firmware_bin, samples, period_s):
    """One publish-to-echo p50/p99 row, with its own rclpy lifetime."""
    import rclpy

    try:
        return helpers['latency'].measure(
            bridge_bin, firmware_bin, samples, period_s, helpers['idle']
        )
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def run_child(args, phase, binary, executor):
    """One phase in a fresh process: an rclpy context inits only once."""
    child_env = dict(os.environ)
    if executor:
        child_env['R2S_BENCH_EXECUTOR'] = executor
    child = subprocess.run(
        [
            sys.executable,
            str(Path(__file__).resolve()),
            '--phase',
            phase,
            '--binary',
            binary,
            '--firmware',
            args.firmware,
            '--window',
            str(args.window),
            '--samples',
            str(args.samples),
            '--period',
            str(args.period),
            '--json',
        ],
        capture_output=True,
        text=True,
        check=False,
        env=child_env,
    )
    if child.returncode != 0:
        raise SystemExit(f'executor leg {phase} {binary} failed:\n{child.stdout}\n{child.stderr}')
    return json.loads(child.stdout)


def measure_executor(args, helpers, executor):
    """One row: idle CPU, 10 Hz CPU and latency under one executor."""
    started = time.monotonic()
    cpu = run_child(args, 'cpu', args.executor_bridge, executor)
    latency = run_child(args, 'latency', args.executor_bridge, executor)
    row = {
        'executor': executor,
        'idle': cpu['idle'],
        'busy_10hz': cpu['busy_10hz'],
        'latency': latency,
        'elapsed_s': round(time.monotonic() - started, 1),
    }
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--executor-bridge', help='the executor_bridge binary')
    parser.add_argument('--bridge', help='the shipped r2s_bridge executable')
    parser.add_argument('--binary', help='one binary to run (child --phase mode)')
    parser.add_argument('--firmware', required=True, help='the posix firmware executable')
    parser.add_argument('--window', type=float, default=20.0, help='measured CPU seconds')
    parser.add_argument('--samples', type=int, default=50, help='echoes to time')
    parser.add_argument('--period', type=float, default=0.5, help='seconds between samples')
    parser.add_argument('--executors', default=','.join(EXECUTORS), help='which executors to run')
    parser.add_argument(
        '--phase',
        choices=('cpu', 'latency'),
        help='run one phase in this process and print it as JSON',
    )
    parser.add_argument('--json', action='store_true', help='print the rows as JSON')
    args = parser.parse_args()
    helpers = load_helpers()

    if args.phase is not None:
        # Child mode: exactly one rclpy lifetime in this process.
        if args.binary is None:
            parser.error('--phase needs --binary')
        bridge_bin = Path(args.binary)
        firmware_bin = Path(args.firmware)
        if args.phase == 'cpu':
            idle_row, busy_row = cpu_rows(helpers, bridge_bin, firmware_bin, args.window)
            print(json.dumps({'idle': idle_row, 'busy_10hz': busy_row}))
        else:
            row = latency_row(helpers, bridge_bin, firmware_bin, args.samples, args.period)
            print(json.dumps(row))
        return 0

    if args.executor_bridge is None or args.bridge is None:
        parser.error('driver mode needs --executor-bridge and --bridge')
    rows = []
    for executor in args.executors.split(','):
        executor = executor.strip()
        row = measure_executor(args, helpers, executor)
        rows.append(row)
        # With --json the output is machine-readable only, so a saved run
        # parses back without scraping the human rows.
        if not args.json:
            print(
                f'executor: {executor}: idle {row["idle"]["core_pct"]:.2f}%, '
                f'10 Hz {row["busy_10hz"]["core_pct"]:.2f}%, '
                f'p50 {row["latency"]["p50_ms"]} ms p99 {row["latency"]["p99_ms"]} ms',
                flush=True,
            )
    # The shipped binary is the reference the standalone main must match: the
    # same rulers, once, so a skew in the harness cannot read as an executor
    # difference.
    reference = run_child(args, 'cpu', args.bridge, '')
    if not args.json:
        print(f'reference: shipped bridge: idle {reference["idle"]["core_pct"]:.2f}%', flush=True)
    else:
        print(json.dumps({'rows': rows, 'reference': reference['idle']}, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
