#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Syscall profile of one idle minute of the bridge.

Question: where does the rest go, past the CPU figure? The image ships no
perf, gdb or valgrind, and perf_event is closed to us, so this traces the
whole bridge process with strace and slices the steady window out of the
trace by timestamp: strace logs every syscall with its own duration (-T)
and the wall time it returned (-tt -y), so the handshake burst in the
settle never enters the numbers. Threads are followed (-f), since the RMW
owns threads the bridge never sees.

Method. One pty pair with the posix firmware on one end and the bridge on
the other, both from the same tree. The firmware publishes nothing, the run
waits for /diagnostics to report a connected link, settles past the burst,
then keeps the trace between two timestamps as the figure. The report names
the top syscalls by total time and by count, the thread inventory with the
voluntary context switches behind the wakeups/s figure, and the strace
version that took the trace.
"""

import argparse
import importlib.util
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent

# The handshake's burst and the first corrections land in the settle, so the
# sliced window reads the steady state the ticket asks about.
SETTLE_S = 5.0
# How long the handshake may take before the run gives up: the boot wait plus
# a walk of the announced topics.
READY_TIMEOUT_S = 30.0

# One strace line with timings, for example:
# 123  12:00:01.123456 epoll_wait(4, [], 32, 982) = 0 <0.982341>
# MULTILINE so ^ and $ anchor every trace line, not the whole file.
LINE = re.compile(
    r'^\s*\d+\s+(\d+:\d+:[\d.]+)\s+(\w+)\(.*\)\s+=\s+.*?<([\d.]+)>\s*$', re.MULTILINE
)


def load_idle_cpu():
    """Reuse the pty relay and link-wait helpers from the idle CPU script."""
    spec = importlib.util.spec_from_file_location('r2s_idle_cpu', HERE / 'idle_cpu.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def thread_names(pid):
    """Map thread ids to their comm names, so the report names the owners."""
    names = {}
    try:
        tasks = list(Path(f'/proc/{pid}/task').iterdir())
    except OSError:
        return names
    for task in tasks:
        try:
            names[int(task.name)] = (task / 'comm').read_text(encoding='utf-8').strip()
        except OSError:
            continue
    return names


def child_pid(pid):
    """The first child of pid: strace runs the bridge as its own child, so
    the Popen pid names strace and the bridge is one level down."""
    try:
        for task in Path(f'/proc/{pid}/task').iterdir():
            try:
                children = (task / 'children').read_text(encoding='utf-8').split()
            except OSError:
                continue
            if children:
                return int(children[0])
    except OSError:
        pass
    raise SystemExit(f'no child of {pid}: the traced bridge is missing')


def main():  # noqa: PLR0915
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge', required=True, help='the r2s_bridge executable')
    parser.add_argument('--firmware', required=True, help='the posix firmware executable')
    parser.add_argument('--strace', required=True, help='the strace binary')
    parser.add_argument('--window', type=float, default=60.0, help='profiled seconds')
    parser.add_argument('--trace', default='', help='keep the raw trace at this path')
    parser.add_argument('--json', action='store_true', help='print the report as JSON')
    args = parser.parse_args()
    helpers = load_idle_cpu()

    relay = helpers.PtyRelay()
    relay.start()
    bridge = firmware = None
    node, link_states = helpers.open_probe()
    try:
        if args.trace:
            trace_path = Path(args.trace)
        else:
            # The system temp dir, never the checkout: a minute of tracing
            # is megabytes the tree must not keep.
            trace_path = Path(tempfile.gettempdir()) / f'bridge-trace-{os.getpid()}.log'
        strace_env = dict(os.environ)
        libdir = os.environ.get('R2S_BENCH_STRACE_LIBDIR', '')
        if libdir:
            strace_env['LD_LIBRARY_PATH'] = (
                libdir + ':' + strace_env['LD_LIBRARY_PATH']
                if strace_env.get('LD_LIBRARY_PATH')
                else libdir
            )
        bridge = subprocess.Popen(
            [
                str(args.strace),
                '-f',
                '-T',
                '-tt',
                '-o',
                str(trace_path),
                str(args.bridge),
                '--ros-args',
                '-p',
                f'port:={relay.host_port}',
                '-p',
                'boot_wait_ms:=500',
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            env=strace_env,
        )
        firmware = subprocess.Popen(
            [
                str(args.firmware),
                relay.mcu_port,
                '--no-pub',
                '--no-echo',
                '--no-time-now',
                '--no-joints',
                '--no-log-text',
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        took = helpers.wait_for_link(node, link_states, READY_TIMEOUT_S)
        time.sleep(SETTLE_S)
        begin = time.monotonic()
        # The Popen pid is strace itself: the bridge is its child.
        traced = child_pid(bridge.pid)
        names = thread_names(traced)
        before_wakeups = helpers.wakeups(traced)
        # The -tt stamps are local wall time, so the slice edge is the same
        # clock read where the settle ends.
        wall = time.time()
        local = time.localtime(wall)
        settle_end = local.tm_hour * 3600 + local.tm_min * 60 + local.tm_sec + (wall - int(wall))
        time.sleep(args.window)
        elapsed = time.monotonic() - begin
        after_wakeups = helpers.wakeups(traced)
        report = parse_trace_window(trace_path, settle_end, args.window)
        report['handshake_s'] = round(took, 2)
        report['window_s'] = round(elapsed, 2)
        report['wakeups_s'] = round((after_wakeups - before_wakeups) / elapsed, 2)
        report['threads'] = names
        version = subprocess.run(
            [str(args.strace), '--version'],
            capture_output=True,
            text=True,
            check=False,
        )
        report['strace'] = version.stdout.strip().splitlines()[0] if version.stdout else 'unknown'
        if not report['top_by_time']:
            raise SystemExit('no timed syscalls in the sliced window')
        # With --json the output is machine-readable only, so a saved run
        # parses back without scraping the human rows.
        if not args.json:
            print(
                f'profile: {report["window_syscall_s"]} s in syscalls over '
                f'{report["window_s"]} s, {report["wakeups_s"]}/s wakeups',
                flush=True,
            )
            print(
                f'profile: top by time: {report["top_by_time"][0]["syscall"]}',
                flush=True,
            )
            for entry in report['top_by_time']:
                print(
                    f'  {entry["syscall"]}: {entry["total_s"]} s over {entry["calls"]} calls',
                    flush=True,
                )
            print(f'threads: {len(names)}: {sorted(set(names.values()))}', flush=True)
        else:
            print(json.dumps(report, indent=2))
        return 0
    finally:
        for proc in (firmware, bridge):
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGTERM)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    proc.kill()
        relay.stop()
        node.destroy_node()
        try:
            import rclpy

            rclpy.shutdown()
        except ImportError:
            pass


def parse_trace_window(trace_path, start_abs, window_s):
    """Read the trace, keep one window past the settle end."""
    text = trace_path.read_text(encoding='utf-8', errors='replace')
    if not LINE.search(text):
        raise SystemExit('no timed syscalls in the trace')
    return _slice(text, start_abs, start_abs + window_s)


def _slice(text, start_abs, end_abs):
    """Sum per-syscall count and time between two absolute trace stamps.

    The -tt stamps carry seconds of day with no date, so a window past
    midnight wraps its end past a day: stamps after midnight read a day
    ahead before the edge check.
    """
    by_time = {}
    by_count = {}
    lines = 0
    for line in text.splitlines():
        match = LINE.match(line)
        if match is None:
            continue
        stamp, name, duration = match.groups()
        hours, minutes, rest = stamp.split(':')
        seconds = int(hours) * 3600 + int(minutes) * 60 + float(rest)
        if end_abs > 86400.0 and seconds < start_abs:
            seconds += 86400.0
        if seconds < start_abs or seconds > end_abs:
            continue
        lines += 1
        spent = float(duration)
        by_time[name] = by_time.get(name, 0.0) + spent
        by_count[name] = by_count.get(name, 0) + 1
    total = sum(by_time.values())
    ranked = sorted(by_time.items(), key=lambda item: -item[1])[:8]
    return {
        'trace_lines': lines,
        'window_syscall_s': round(total, 3),
        'top_by_time': [
            {
                'syscall': name,
                'total_s': round(spent, 3),
                'calls': by_count[name],
                'avg_us': round(spent * 1e6 / by_count[name], 1),
            }
            for name, spent in ranked
        ],
        'top_by_count': [
            {'syscall': name, 'calls': count}
            for name, count in sorted(by_count.items(), key=lambda item: -item[1])[:8]
        ],
    }


if __name__ == '__main__':
    sys.exit(main())
