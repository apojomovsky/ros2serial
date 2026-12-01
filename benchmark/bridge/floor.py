#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Idle floor of the bridge: an empty rclcpp node against the bridge at rest.

Question: how much of one core does a bare rclcpp node burn, and how far
above it does r2s_bridge sit? The empty node spins with no publishers, no
subscriptions and no timers, so its figure is the executor and RMW baseline
the bridge's entities and work add to. Each RMW the image ships (Fast DDS,
Cyclone DDS, Zenoh) gets its own row, since the RMW owns the discovery
traffic an idle process still serves.

Method. One process at a time on a leased DDS domain, read from /proc the
same way benchmark/bridge/idle_cpu.py reads the bridge: utime plus stime
twice over the window, after a settle that keeps discovery outside it. The
Zenoh leg starts its own rmw_zenohd on the leased port, the way the e2e legs
do, with multicast scouting off. The bridge rows reuse idle_cpu.measure, so
the floor and the bridge are read with the same ruler.
"""

import argparse
import contextlib
import importlib.util
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent

RMWS = ('rmw_fastrtps_cpp', 'rmw_cyclonedds_cpp', 'rmw_zenoh_cpp')

# Discovery chatter lands in the settle, so the window reads the steady
# state: a bare node has nothing else to settle.
SETTLE_S = 5.0


def load_idle_cpu():
    """Reuse the /proc readers from the bridge idle script."""
    spec = importlib.util.spec_from_file_location('r2s_idle_cpu', HERE / 'idle_cpu.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def start_router(port):
    """One rmw_zenohd on the leased port, with multicast scouting off."""
    matches = sorted(Path('/opt/ros').glob('*/lib/rmw_zenoh_cpp/rmw_zenohd'))
    if not matches:
        raise SystemExit('rmw_zenohd not found under /opt/ros')
    router = matches[0]
    tmp = Path(os.environ.get('R2S_CACHE_DIR', '/tmp')) / f'r2s-bench-zenoh-{port}'
    tmp.mkdir(parents=True, exist_ok=True)
    router_config = tmp / 'router.json5'
    session_config = tmp / 'session.json5'
    router_config.write_text(
        '{\n  mode: "router",\n  scouting: { multicast: { enabled: false } },\n'
        f'  listen: {{\n    endpoints: ["tcp/127.0.0.1:{port}"],\n  }},\n}}\n',
        encoding='utf-8',
    )
    session_config.write_text(
        '{\n  scouting: { multicast: { enabled: false } },\n'
        f'  connect: {{\n    endpoints: ["tcp/127.0.0.1:{port}"],\n  }},\n}}\n',
        encoding='utf-8',
    )
    env = dict(os.environ)
    env['ZENOH_ROUTER_CONFIG_URI'] = str(router_config)
    proc = subprocess.Popen(
        [str(router)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env
    )
    time.sleep(2)
    if proc.poll() is not None:
        raise SystemExit(f'rmw_zenohd on port {port} died')
    os.environ['ZENOH_SESSION_CONFIG_URI'] = str(session_config)
    return proc


def measure_empty(helpers, empty_bin, window_s):
    """One row: start the empty node, settle, read its /proc CPU."""
    proc = subprocess.Popen(
        [str(empty_bin)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        env=dict(os.environ),
    )
    try:
        time.sleep(SETTLE_S)
        before = helpers.cpu_seconds(proc.pid)
        before_wakeups = helpers.wakeups(proc.pid)
        started = time.monotonic()
        time.sleep(window_s)
        elapsed = time.monotonic() - started
        after = helpers.cpu_seconds(proc.pid)
        after_wakeups = helpers.wakeups(proc.pid)
        return {
            'window_s': round(elapsed, 2),
            'cpu_s': round(after - before, 3),
            'core_pct': round(100.0 * (after - before) / elapsed, 2),
            'wakeups_s': round((after_wakeups - before_wakeups) / elapsed, 2),
        }
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
        else:
            raise SystemExit(f'empty node exited with code {proc.returncode}')


def run_one(helpers, args, rmw):
    """One row per RMW, in this process: rclpy binds the RMW at init, so a
    second RMW needs a fresh process (see main)."""
    import rclpy

    os.environ['RMW_IMPLEMENTATION'] = rmw
    router = None
    if rmw == 'rmw_zenoh_cpp':
        port = int(os.environ.get('R2S_ZENOH_ROUTER_PORT', '7447'))
        router = start_router(port)
    try:
        try:
            node, link_states = helpers.open_probe()
        except Exception:
            with contextlib.suppress(Exception):
                rclpy.shutdown()
            raise
        try:
            empty = measure_empty(helpers, Path(args.empty_node), args.window)
            idle = helpers.measure(
                Path(args.bridge), Path(args.firmware), 0, args.window, (node, link_states)
            )
            link_states.clear()
            busy = helpers.measure(
                Path(args.bridge), Path(args.firmware), 10, args.window, (node, link_states)
            )
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return {'rmw': rmw, 'empty': empty, 'bridge_idle': idle, 'bridge_10hz': busy}
    finally:
        if router is not None:
            router.send_signal(signal.SIGTERM)
            try:
                router.wait(timeout=5)
            except subprocess.TimeoutExpired:
                router.kill()
            os.environ.pop('ZENOH_SESSION_CONFIG_URI', None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--empty-node', required=True, help='the empty node executable')
    parser.add_argument('--bridge', required=True, help='the r2s_bridge executable')
    parser.add_argument('--firmware', required=True, help='the posix firmware executable')
    parser.add_argument('--window', type=float, default=30.0, help='measured seconds')
    parser.add_argument('--rmws', default=','.join(RMWS), help='comma-separated RMWs to run')
    parser.add_argument('--json', action='store_true', help='print the rows as JSON')
    args = parser.parse_args()
    helpers = load_idle_cpu()

    rmws = [rmw.strip() for rmw in args.rmws.split(',')]
    rows = []
    if len(rmws) == 1:
        rows.append(run_one(helpers, args, rmws[0]))
    else:
        # rclpy binds the RMW of its first init per process, so each extra
        # RMW runs in a fresh child that prints its row as JSON.
        for rmw in rmws:
            child = subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    '--empty-node',
                    args.empty_node,
                    '--bridge',
                    args.bridge,
                    '--firmware',
                    args.firmware,
                    '--window',
                    str(args.window),
                    '--rmws',
                    rmw,
                    '--json',
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            if child.returncode != 0:
                raise SystemExit(f'floor leg {rmw} failed:\n{child.stdout}\n{child.stderr}')
            rows.extend(json.loads(child.stdout))
    # With --json the output is machine-readable only, so a parent driving one
    # child per RMW can parse each row back.
    if not args.json:
        for row in rows:
            rmw, empty, idle, busy = (
                row['rmw'],
                row['empty'],
                row['bridge_idle'],
                row['bridge_10hz'],
            )
            print(
                f'floor: {rmw}: empty {empty["core_pct"]:.2f}%, '
                f'bridge idle {idle["core_pct"]:.2f}% '
                f'(+{idle["core_pct"] - empty["core_pct"]:.2f}), '
                f'10 Hz {busy["core_pct"]:.2f}%',
                flush=True,
            )
    else:
        print(json.dumps(rows, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
