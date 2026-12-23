# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Soak on posix: seeded faults through the long window.

The firmware publishes battery at 50 Hz for R2S_SOAK_SECONDS while the
proxy corrupts both directions at 1% for the middle three fifths of the
window, at least an hour on the schedule. The MCU's dropped-frames
counter matches the proxy's touched host-to-MCU frames and the
device-to-host seq gaps match its touched user frames; once the faults
stop the clean flow loses nothing, proving delivery recovers. A
parameter round-trip every PARAM_EVERY_S proves the reliable channel
never wedges under faults. The seed prints at startup and
R2S_SOAK_FAULT_SEED replays it locally. Run through
tests/e2e/run-soak.sh, which builds every binary and sets the window
and the seed; a direct launch_test run without the driver uses seed 846.
"""

import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing.markers
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from e2e_support import bridge as bridge_support
from e2e_support import checks
from e2e_support import firmware
from e2e_support import soak as soak_gate
from e2e_support import teardown
from e2e_support.fault_proxy import FaultProxy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Float32

RATE_HZ = 50
DURATION_S = float(os.environ.get('R2S_SOAK_SECONDS', '7200'))
SEED = int(os.environ.get('R2S_SOAK_FAULT_SEED', '846'))
CORRUPT_RATE = 0.01
# The middle of the window runs under faults: three fifths is 72 minutes
# of a two hour schedule, so the nightly run always faults for at least
# an hour, while a shortened local run keeps a clean lead and recovery.
CLEAN_LEAD_S = 0.2 * DURATION_S
FAULT_S = 0.6 * DURATION_S
# Allocator arenas settle early; the first tenth of the window, capped at ten
# minutes, never counts toward growth, so short local runs keep a warm-up too.
WARMUP_S = min(600.0, DURATION_S / 10.0)
RSS_EVERY_S = 10.0
# A leak of one frame per message would grow megabytes per hour; five
# megabytes after warm-up catches it with headroom for allocator noise.
# R2S_SOAK_MEM_TOL_KB narrows it for shortened local runs, never widens it
# on the schedule.
MEM_TOL_KB = float(os.environ.get('R2S_SOAK_MEM_TOL_KB', '5120.0'))
# A five minute silence on a 50 Hz stream is a stall, whatever the host load.
GAP_BUDGET_S = 300.0
# The clean lead and recovery keep the 10% loss precedent of the DDS hop;
# the fault window only needs half the nominal flow to prove delivery
# continued, the way the short fault scenario judges it.
LEAD_FLOOR = int(0.9 * RATE_HZ * CLEAN_LEAD_S)
FAULT_FLOOR = int(0.5 * RATE_HZ * FAULT_S)
# DDS-side best-effort losses on top of the wire gaps, scenario 2 style.
ROS_SLACK = 5
CLEAN_SLACK = 2
# A diagnostics message received this long after the faults stop carries only
# post-fault heartbeats, given the 500 ms heartbeat and 1 Hz diagnostics.
SETTLE_S = 3.0
# In-flight frames land within a fraction of this after the faults stop.
DRAIN_S = 1.0
# A reliable round-trip every ten minutes on the schedule, more often on a
# shortened local run so it still probes at least once.
PARAM_EVERY_S = min(600.0, max(20.0, DURATION_S / 6.0))
PARAM_BUDGET_S = 60.0
HANDSHAKE_TOPICS = ['battery', 'cmd_vel', 'echo_vel', 'log_text', 'time_now']
TOPIC_BUDGET = 3.0

_SCRATCH = None
_FIRMWARE = None
_PROXY = None
_SPAWNED = None
_PARAMS = None


def _prepare():
    global _SCRATCH, _FIRMWARE, _PROXY, _PARAMS
    _SCRATCH = tempfile.TemporaryDirectory(prefix='r2s-soak-')
    scratch = Path(_SCRATCH.name)
    _FIRMWARE = (
        firmware.from_run_script() if 'R2S_E2E_FW' in os.environ else firmware.build(scratch)
    )
    _PROXY = FaultProxy(seed=SEED)
    _PROXY.start()
    _PARAMS = bridge_support.example_params_file()
    print(f'r2s-e2e: fault soak seed={SEED} (replay: R2S_SOAK_FAULT_SEED={SEED})', flush=True)


@launch_testing.markers.keep_alive
def generate_test_description():
    _prepare()
    return bridge_support.launch_bridge_only(_PROXY.host_port, _PARAMS)


def tearDownModule():
    if _SPAWNED is not None:
        _SPAWNED.stop()
    if _PROXY is not None:
        counts = _PROXY.counts()
        print(
            f'r2s-e2e: fault soak seed={SEED}'
            f' mcu_to_host frames={counts["mcu_to_host"].frames}'
            f' touched={counts["mcu_to_host"].frames_touched}'
            f' user_touched={counts["mcu_to_host"].user_frames_touched}'
            f' corrupted={counts["mcu_to_host"].corrupted}'
            f' host_to_mcu frames={counts["host_to_mcu"].frames}'
            f' touched={counts["host_to_mcu"].frames_touched}'
            f' corrupted={counts["host_to_mcu"].corrupted}',
            file=sys.stderr,
        )
        _PROXY.stop()
    if _SCRATCH is not None:
        _SCRATCH.cleanup()


def _fresh_values(node, received, seen):
    deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
    while len(received) <= seen:
        rclpy.spin_once(node, timeout_sec=0.5)
        assert time.monotonic() < deadline, 'no fresh /diagnostics from the bridge'
    return {value.key: value.value for value in received[-1].status[0].values}


def _wait_declared(node, client, names):
    """Spin until the bridge declares the MCU parameters, on the budget."""
    since = time.monotonic()
    while True:
        try:
            future = client.list_parameters()
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            result = future.result()
            if result is not None and all(name in result.result.names for name in names):
                return
        except Exception:
            pass
        assert time.monotonic() - since < PARAM_BUDGET_S, 'bridge never declared MCU parameters'


def _probe_reliable(node, client, led_on):
    """One parameter round-trip; a wedged reliable channel fails it.

    Sets led and reads it back within the probe budget. The reliable
    channel retries past the injected corruption, so only a wedged
    channel runs out the budget.
    """
    future = client.set_parameters([Parameter('led', Parameter.Type.BOOL, led_on)])
    rclpy.spin_until_future_complete(node, future, timeout_sec=PARAM_BUDGET_S)
    result = future.result()
    assert result is not None, 'reliable channel wedged: parameter set never answered'
    assert all(item.successful for item in result.results), 'reliable channel refused the set'
    future = client.get_parameters(['led'])
    rclpy.spin_until_future_complete(node, future, timeout_sec=PARAM_BUDGET_S)
    values = future.result()
    assert values is not None, 'reliable channel wedged: parameter get never answered'
    assert values.values[0].bool_value == led_on, 'parameter readback mismatch'


class TestSoak(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        teardown.shutdown()

    def test_seeded_faults_cost_exactly_the_touched_frames_then_recover(self):  # noqa: C901, PLR0915
        global _SPAWNED
        node = rclpy.create_node('e2e_soak_probe')
        try:
            bridge_support.wait_for_bridge(node)
            received = []
            node.create_subscription(DiagnosticArray, '/diagnostics', received.append, 10)
            deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
            while not received:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(time.monotonic(), deadline, 'no /diagnostics flow from the bridge')
            _SPAWNED = firmware.spawn(_FIRMWARE, _PROXY.mcu_port, ('--rate', str(RATE_HZ)))
            seen = len(received)
            while True:
                _fresh_values(node, received, seen)
                seen = len(received)
                missing = checks.handshake_missing(received[-1], HANDSHAKE_TOPICS)
                took = time.monotonic() - _SPAWNED.ready_at
                if not missing:
                    break
                self.assertLess(
                    took, TOPIC_BUDGET, f'handshake still missing {missing} after {took:.1f} s'
                )
            best_effort = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            flow = []
            node.create_subscription(
                Float32,
                'battery',
                lambda msg: flow.append((time.monotonic(), msg.data)),
                best_effort,
            )
            deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
            while not flow:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(time.monotonic(), deadline, 'no Float32 flow on battery')
            client = AsyncParameterClient(node, '/r2s_bridge')
            self.assertTrue(
                client.wait_for_services(timeout_sec=PARAM_BUDGET_S), 'no parameter service'
            )
            _wait_declared(node, client, ['led', 'rate'])
            bridge_samples = []
            firmware_samples = []

            def sample_rss(elapsed):
                pids = soak_gate.find_bridge_pids()
                self.assertEqual(len(pids), 1, f'want one bridge below this test, found {pids}')
                bridge_samples.append((elapsed, soak_gate.rss_kb(pids[0])))
                firmware_samples.append((elapsed, soak_gate.rss_kb(_SPAWNED.proc.pid)))

            start = time.monotonic()
            run_base = _fresh_values(node, received, len(received))
            census = [len(received), 0]
            lead_end = start + CLEAN_LEAD_S
            next_rss = start
            while time.monotonic() < lead_end:
                rclpy.spin_once(node, timeout_sec=0.5)
                for message in received[census[0] :]:
                    self.assertEqual(
                        message.status[0].message, 'connected', 'link left connected state'
                    )
                    census[1] += 1
                census[0] = len(received)
                now = time.monotonic()
                if now >= next_rss:
                    next_rss = now + RSS_EVERY_S
                    sample_rss(now - start)
            lead_values = _fresh_values(node, received, census[0])
            census[0] = len(received)
            soak_gate.check_wire_counters(run_base, lead_values, 'clean lead')
            lead_flow = [value for _, value in flow]
            checks.check_float_sequence(lead_flow, LEAD_FLOOR, CLEAN_SLACK, 'battery clean lead')
            fault_base = _fresh_values(node, received, census[0])
            census[0] = len(received)
            fault_start = len(flow)
            base_counts = _PROXY.counts()
            _PROXY.set_faults(corrupt_rate=CORRUPT_RATE, seed=SEED)
            fault_end_at = time.monotonic() + FAULT_S
            last_probe = None
            probes = 0
            led_on = False
            next_rss = time.monotonic()
            while time.monotonic() < fault_end_at:
                rclpy.spin_once(node, timeout_sec=0.5)
                for message in received[census[0] :]:
                    self.assertEqual(
                        message.status[0].message, 'connected', 'link left connected state'
                    )
                    census[1] += 1
                census[0] = len(received)
                now = time.monotonic()
                if now >= next_rss:
                    next_rss = now + RSS_EVERY_S
                    sample_rss(now - start)
                if soak_gate.probe_due(last_probe, now - start, PARAM_EVERY_S):
                    led_on = not led_on
                    _probe_reliable(node, client, led_on)
                    probes += 1
                    last_probe = time.monotonic() - start
            _PROXY.set_faults()
            flushed = _PROXY.counts()['mcu_to_host'].frames
            deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
            while _PROXY.counts()['mcu_to_host'].frames <= flushed:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(time.monotonic(), deadline, 'proxy never flushed past the faults')
            drain_end = time.monotonic() + DRAIN_S
            while time.monotonic() < drain_end:
                rclpy.spin_once(node, timeout_sec=0.5)
            fault_end = len(flow)
            fault_end_values = _fresh_values(node, received, census[0])
            census[0] = len(received)
            self.assertGreater(probes, 0, 'no reliable-channel probe ran during the faults')
            self.assertIsNone(_SPAWNED.proc.poll(), 'firmware died under faults')
            fault_counts = _PROXY.counts()
            soak_gate.check_fault_counters(
                fault_base,
                fault_end_values,
                fault_counts['host_to_mcu'].frames_touched
                - base_counts['host_to_mcu'].frames_touched,
                fault_counts['mcu_to_host'].user_frames_touched
                - base_counts['mcu_to_host'].user_frames_touched,
            )
            gaps_key = checks.topic_key(fault_end_values, 'battery', 'seq gaps')
            battery_gaps = int(fault_end_values[gaps_key]) - int(fault_base[gaps_key])
            fault_values = [value for _, value in flow[fault_start:fault_end]]
            checks.check_float_sequence(
                fault_values, FAULT_FLOOR, battery_gaps + ROS_SLACK, 'battery under faults'
            )
            span = int(fault_values[-1]) - int(fault_values[0]) + 1
            self.assertGreaterEqual(
                span - len(fault_values),
                battery_gaps,
                'stream lost fewer frames than the counters report',
            )
            settled_at = time.monotonic() + SETTLE_S
            while time.monotonic() < settled_at:
                rclpy.spin_once(node, timeout_sec=0.5)
            settled = _fresh_values(node, received, census[0])
            census[0] = len(received)
            run_end = start + DURATION_S
            next_rss = time.monotonic()
            while time.monotonic() < run_end:
                rclpy.spin_once(node, timeout_sec=0.5)
                for message in received[census[0] :]:
                    self.assertEqual(
                        message.status[0].message, 'connected', 'link left connected state'
                    )
                    census[1] += 1
                census[0] = len(received)
                now = time.monotonic()
                if now >= next_rss:
                    next_rss = now + RSS_EVERY_S
                    sample_rss(now - start)
            final = _fresh_values(node, received, census[0])
            self.assertGreater(census[1], 0, 'no /diagnostics during the window')
            self.assertIsNone(_SPAWNED.proc.poll(), 'firmware died mid-soak')
            soak_gate.check_wire_counters(settled, final)
            clean_values = [value for _, value in flow[fault_end:]]
            self.assertGreater(
                len(clean_values),
                RATE_HZ * (run_end - settled_at) * 0.5,
                'clean flow stalled after the faults stopped',
            )
            checks.check_float_sequence(
                clean_values, len(clean_values), CLEAN_SLACK, 'battery after faults'
            )
            stamps = [stamp for stamp, _ in flow]
            self.assertLessEqual(
                max([b - a for a, b in zip(stamps, stamps[1:], strict=False)] + [0.0]),
                GAP_BUDGET_S,
                'battery flow stalled mid-soak',
            )
            soak_gate.check_memory_growth(bridge_samples, WARMUP_S, MEM_TOL_KB, 'bridge RSS')
            soak_gate.check_memory_growth(firmware_samples, WARMUP_S, MEM_TOL_KB, 'firmware RSS')
        finally:
            node.destroy_node()
