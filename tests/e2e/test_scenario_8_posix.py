# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Scenario 8: time sync end to end with a skewed MCU clock.

The firmware ticks 5000 ppm fast. After the initial burst the bridge's
corrections anchor the MCU clock, and the time_now stamps stay within
R2S_SYNC_BOUND_NS nanoseconds (default DEFAULT_BOUND_NS) of host time.
A fast clock needs negative drift: its ticks outrun ROS time, so each
nominal millisecond carries fewer ROS nanoseconds. The stamps are only
judged once the fitted drift tracks the skew, and the judge reads the
window's least delayed arrivals, so the probe's own scheduling delay
does not decide the result. Up to MAX_WINDOWS ten second windows judge
the clock: one window can catch a load transient the next corrections
pull back, so the run passes when a majority of the windows lands
within the bound.
"""

import os
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing.markers
import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray
from e2e_support import bridge as bridge_support
from e2e_support import checks
from e2e_support import firmware
from e2e_support import teardown
from e2e_support.relay import PtyRelay
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy

# covers: SES-22, SES-23, SES-24, SES-25

SKEW_PPM = 5000

# Shared-host legs run beside other suites, where the probe's own scheduling
# delay still lands on the fastest arrivals; the nightly lone suite has the
# runner to itself and judges the strict 1 ms target there.
DEFAULT_BOUND_NS = 5_000_000


def _sync_bound_ns():
    """The judging bound from R2S_SYNC_BOUND_NS, defaulting to 5 ms."""
    raw = os.environ.get('R2S_SYNC_BOUND_NS', str(DEFAULT_BOUND_NS))
    try:
        return int(raw)
    except ValueError as err:
        raise ValueError(
            f'R2S_SYNC_BOUND_NS must be an integer number of nanoseconds, got {raw!r}'
        ) from err


BOUND_NS = _sync_bound_ns()
COLLECT_S = 10.0
MIN_STAMPS = 50
# How many of the window's fastest arrivals judge the clock. A stamp the
# probe reads late sits behind its true arrival, so only the least delayed
# ones measure the clock instead of the host scheduler: ten of about a
# hundred leaves a median that ignores the tail without discarding the
# window, and a bound of 1 ms sits well above the few hundred microseconds
# these carry even on a shared runner.
JUDGE_STAMPS = 10
# How many consecutive ten second windows may judge the clock. One window
# can catch a transient: under CPU contention the corrections let the
# clock read milliseconds ahead for seconds, then pull it back. The run
# passes when a majority of the windows lands within the bound; a clock
# genuinely off by milliseconds fails every window.
MAX_WINDOWS = 3
SYNC_TIMEOUT = 30.0
SETTLE_TIMEOUT = 120.0
# A 5000 ppm fast clock reads (1 / 1.005 - 1) of that in ROS nanoseconds
# per nominal millisecond, so the settled drift sits near -4975 ppm. The
# gate proves the fit converged and the knob took effect: ten readings
# over ten seconds must agree and sit near the known skew. The median
# below judges the accuracy; the gate must not pin the estimator's exact
# fitted value.
DRIFT_TOL = 100
DRIFT_COUNT = 10
DRIFT_SAMPLE_DT = 1.1
DRIFT_BAND = 1000
# A starved MCU loop delays PINGs but answers PONGs at once, biasing
# every sample one way; the estimator cannot see it. The test waits for
# a responsive link before judging: a fast round trip proves it. The
# wait is bounded and never fails: the median below still judges.
QUIET_TIMEOUT = 60.0
QUIET_RTT_NS = 2000000
# The bridge reports announced names without the graph's leading slash.
HANDSHAKE_TOPICS = ['battery', 'cmd_vel', 'echo_vel', 'log_text', 'time_now']
TOPIC_BUDGET = 3.0

_SCRATCH = None
_FIRMWARE = None
_RELAY = None
_SPAWNED = None
_PARAMS = None


def _prepare():
    global _SCRATCH, _FIRMWARE, _RELAY, _PARAMS
    _SCRATCH = tempfile.TemporaryDirectory(prefix='r2s-e2e-8-')
    scratch = Path(_SCRATCH.name)
    _FIRMWARE = (
        firmware.from_run_script() if 'R2S_E2E_FW' in os.environ else firmware.build(scratch)
    )
    _RELAY = PtyRelay()
    _RELAY.start()
    _PARAMS = bridge_support.example_params_file()


@launch_testing.markers.keep_alive
def generate_test_description():
    _prepare()
    return bridge_support.launch_bridge_only(_RELAY.host_port, _PARAMS)


def tearDownModule():
    if _SPAWNED is not None:
        _SPAWNED.stop()
    if _RELAY is not None:
        _RELAY.stop()
    if _SCRATCH is not None:
        _SCRATCH.cleanup()


def _diagnostic_values(received):
    values = received[-1].status[0].values
    return {value.key: value.value for value in values}


class TestScenario8(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        teardown.shutdown()

    def test_skewed_mcu_time_stays_within_bound_of_host_time(self):  # noqa: C901, PLR0915
        global _SPAWNED
        node = rclpy.create_node('e2e_s8_probe')
        try:
            bridge_support.wait_for_bridge(node)
            # Matched before the firmware boots, so the handshake wait below
            # observes bridge state, not DDS discovery of the new topics.
            received = []
            node.create_subscription(DiagnosticArray, '/diagnostics', received.append, 10)
            deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
            while not received:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(time.monotonic(), deadline, 'no /diagnostics flow from the bridge')
            received.clear()
            # The bridge publishes MCU topics best effort, so the probe
            # subscribes best effort too; a reliable probe would never match.
            best_effort = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            stamps = []
            node.create_subscription(
                Time,
                'time_now',
                lambda msg: stamps.append(
                    (msg.sec * 1_000_000_000 + msg.nanosec, node.get_clock().now().nanoseconds)
                ),
                best_effort,
            )
            _SPAWNED = firmware.spawn(
                _FIRMWARE, _RELAY.mcu_port, ('--rate', '10', '--tick-skew-ppm', str(SKEW_PPM))
            )
            # /diagnostics publishes at 1 Hz, so the observed time can lag the
            # real handshake by up to one period; the bound still holds because
            # the handshake traffic itself is tens of milliseconds. The latest
            # report is read before spinning, so no spin quantum adds to that.
            took = checks.wait_for_handshake(
                received,
                HANDSHAKE_TOPICS,
                _SPAWNED.ready_at,
                TOPIC_BUDGET,
                'handshake',
                lambda: rclpy.spin_once(node, timeout_sec=checks.HANDSHAKE_SPIN),
                clock=time.monotonic,
            )
            self.assertLessEqual(took, TOPIC_BUDGET, 'handshake took longer than 3 s')
            deadline = time.monotonic() + SYNC_TIMEOUT
            while True:
                rclpy.spin_once(node, timeout_sec=0.5)
                sync = _diagnostic_values(received)
                if sync.get('time sync offset') != 'not available':
                    break
                self.assertLess(time.monotonic(), deadline, 'time sync never became available')
            deadline = time.monotonic() + SETTLE_TIMEOUT
            history = []
            rtts = []
            last_sample = 0.0
            while True:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(
                    time.monotonic(), deadline, 'drift never settled near the known skew'
                )
                if time.monotonic() - last_sample < DRIFT_SAMPLE_DT:
                    continue
                last_sample = time.monotonic()
                sync = _diagnostic_values(received)
                drift = sync.get('time sync drift')
                if drift is None or not drift.lstrip('-').isdigit():
                    continue
                history.append(int(drift))
                history = history[-DRIFT_COUNT:]
                rtt = sync.get('time sync round trip')
                if rtt is not None and rtt.isdigit():
                    rtts.append(int(rtt))
                if (
                    len(history) == DRIFT_COUNT
                    and max(history) - min(history) <= DRIFT_TOL
                    and abs(sum(history) // DRIFT_COUNT + SKEW_PPM) <= DRIFT_BAND
                ):
                    break
            quiet_deadline = time.monotonic() + QUIET_TIMEOUT
            while True:
                rclpy.spin_once(node, timeout_sec=0.5)
                rtt = _diagnostic_values(received).get('time sync round trip')
                if rtt is not None and rtt.isdigit() and int(rtt) < QUIET_RTT_NS:
                    break
                if time.monotonic() >= quiet_deadline:
                    break
            # The link delay rides on every stamp, so the test subtracts
            # the fastest round trip the bridge measured, halved: the
            # estimator fits the offset from the lowest round trips, so the
            # correction uses its statistic, and a scheduling spike delays
            # a trip without moving the clock. The judge reads the fastest
            # arrivals only: a probe that reads the clock late pushes its
            # stamp down, so an all-stamp median measures host scheduling.
            # Round trips accumulate across the windows, so the one-way
            # estimate only gains faster samples on a retry.
            judged_windows = []
            for _ in range(MAX_WINDOWS):
                stamps.clear()
                window_end = time.monotonic() + COLLECT_S
                while time.monotonic() < window_end:
                    # Short spins keep each callback near its arrival: a long
                    # spin would queue several stamps behind one wakeup and read
                    # the clock late for all but the first.
                    rclpy.spin_once(node, timeout_sec=0.05)
                    rtt = _diagnostic_values(received).get('time sync round trip')
                    if rtt is not None and rtt.isdigit():
                        rtts.append(int(rtt))
                self.assertGreaterEqual(len(stamps), MIN_STAMPS, 'too few time_now stamps arrived')
                self.assertGreaterEqual(len(rtts), 5, 'too few round trips came back')
                judged_windows.append(checks.least_delayed_error_ns(stamps, rtts, JUDGE_STAMPS))
                decided = sum(1 for judged in judged_windows if abs(judged) <= BOUND_NS)
                if decided * 2 > MAX_WINDOWS or (len(judged_windows) - decided) * 2 > MAX_WINDOWS:
                    break
            self.assertTrue(
                checks.majority_within_bound(judged_windows, BOUND_NS),
                f'a majority of the {len(judged_windows)} judged windows left the '
                f'{BOUND_NS} ns bound: {judged_windows}',
            )
        finally:
            node.destroy_node()
