# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Unit tests for the shared scenario checks, with no ROS in the loop.

Run directly: `python3 tests/e2e/checks_test.py`. The launch suite runs it
before any scenario, so a broken helper fails fast instead of mid-handshake.
"""

import contextlib
import io
import struct
import time
import unittest

from e2e_support import checks
from e2e_support import teardown


class Twist:
    """Field-for-field stand-in for geometry_msgs Twist in these tests."""

    def __init__(self, linear, angular):
        self.linear = type('V', (), dict(zip('xyz', linear, strict=True)))()
        self.angular = type('V', (), dict(zip('xyz', angular, strict=True)))()


def narrow_floats(values):
    """What an 8-bit MCU keeps of each double: the float32 round trip."""
    return [struct.unpack('<f', struct.pack('<f', value))[0] for value in values]


class TestFloatSequence(unittest.TestCase):
    def test_whole_stream_passes(self):
        checks.check_float_sequence([0.0, 1.0, 2.0, 3.0], 4, 0, 'battery')

    def test_short_stream_fails(self):
        with self.assertRaises(AssertionError):
            checks.check_float_sequence([0.0, 1.0], 4, 1, 'battery')

    def test_loss_within_budget_passes(self):
        checks.check_float_sequence([0.0, 1.0, 3.0, 4.0], 4, 1, 'battery')

    def test_loss_over_budget_fails(self):
        with self.assertRaises(AssertionError):
            checks.check_float_sequence([0.0, 5.0, 6.0, 7.0], 4, 1, 'battery')

    def test_reorder_fails(self):
        with self.assertRaises(AssertionError):
            checks.check_float_sequence([0.0, 2.0, 1.0, 3.0], 4, 1, 'battery')

    def test_fraction_fails(self):
        with self.assertRaises(AssertionError):
            checks.check_float_sequence([0.0, 1.5, 2.0, 3.0], 4, 1, 'battery')


class TestTwistEcho(unittest.TestCase):
    def test_matching_echo_passes(self):
        sent = [Twist((1.5, -2.25, 3.125), (-0.5, 100.25, -0.001))]
        checks.check_twist_echo(sent, [Twist((1.5, -2.25, 3.125), (-0.5, 100.25, -0.001))], 'echo')

    def test_wrong_field_fails(self):
        sent = [Twist((1.5, -2.25, 3.125), (-0.5, 100.25, -0.001))]
        with self.assertRaises(AssertionError):
            checks.check_twist_echo(
                sent, [Twist((1.5, -2.25, 3.0), (-0.5, 100.25, -0.001))], 'echo'
            )

    def test_missing_echo_fails(self):
        with self.assertRaises(AssertionError):
            checks.check_twist_echo([Twist((1.0, 0.0, 0.0), (0.0, 0.0, 0.0))], [], 'echo')


class TestTwistEchoNarrow(unittest.TestCase):
    def test_narrow_round_trip_passes_with_tolerance(self):
        sent = [Twist((1.5, -2.25, 3.125), (-0.5, 100.25, -0.001))]
        echoed = [Twist(narrow_floats((1.5, -2.25, 3.125)), narrow_floats((-0.5, 100.25, -0.001)))]
        checks.check_twist_echo(sent, echoed, 'echo', rel_tol=1e-6, abs_tol=1e-9)

    def test_narrow_tolerance_still_rejects_corruption(self):
        sent = [Twist((1.5, -2.25, 3.125), (-0.5, 100.25, -0.001))]
        corrupted = [Twist((1.5, -2.25, 3.0), (-0.5, 100.25, -0.001))]
        with self.assertRaises(AssertionError):
            checks.check_twist_echo(sent, corrupted, 'echo', rel_tol=1e-6, abs_tol=1e-9)


class TestLeastDelayedError(unittest.TestCase):
    """The stamp judge ranks by lag, the only key a clock error leaves alone."""

    HOST = 100_000_000
    ONE_WAY = 1_000_000
    TRUE = HOST - ONE_WAY

    def stamps_of(self, *errors):
        """One stamp per error, all with the host read on time."""
        return [(self.TRUE + error, self.HOST) for error in errors]

    def test_a_stamp_on_time_reads_zero(self):
        self.assertEqual(
            checks.least_delayed_error_ns(self.stamps_of(0), [2 * self.ONE_WAY], 1), 0
        )

    def test_the_fastest_arrival_judges_the_clock(self):
        # The window's only stamp that reads ahead also arrives fastest;
        # ranking by error magnitude would pick a starved one and miss it.
        stamps = [(self.TRUE + 3_000_000, self.HOST)] + self.stamps_of(*([-1_000_000] * 9))
        self.assertEqual(checks.least_delayed_error_ns(stamps, [2 * self.ONE_WAY], 1), 3_000_000)

    def test_an_error_common_to_every_stamp_is_caught(self):
        self.assertEqual(
            checks.least_delayed_error_ns(self.stamps_of(*([7_000_000] * 3)), [2_000_000], 3),
            7_000_000,
        )

    def test_the_median_of_the_kept_stamps_is_judged(self):
        self.assertEqual(
            checks.least_delayed_error_ns(
                self.stamps_of(4_000_000, 6_000_000, 8_000_000), [2 * self.ONE_WAY], 3
            ),
            6_000_000,
        )

    def test_a_short_window_keeps_every_stamp(self):
        # Fewer stamps than keep: all of them judge, so the median of three
        # is 2 ms even though the fastest arrival alone reads 6 ms.
        stamps = self.stamps_of(0, 2_000_000, 6_000_000)
        self.assertEqual(checks.least_delayed_error_ns(stamps, [2_000_000], 10), 2_000_000)

    def test_no_stamps_is_refused(self):
        with self.assertRaises(AssertionError):
            checks.least_delayed_error_ns([], [2_000_000], 10)

    def test_no_round_trips_is_refused(self):
        with self.assertRaises(AssertionError):
            checks.least_delayed_error_ns(self.stamps_of(0), [], 10)


class TestLeastDelayedRecordedNoise(unittest.TestCase):
    """The judge against fastest-10 profiles recorded under load.

    The error lists below are transcribed from the fastest-ten lines
    of instrumented scenario 8 runs beside four spinning CPUs for
    #774: the passing profile judged 520641 ns with min_rtt 374425 ns,
    and the failing profile judged 1160131 ns with min_rtt 263864 ns.
    The same profile shifted by a genuine 2 ms skew must fail, so the
    retried window cannot hide a clock that is really off.
    """

    HOST = 100_000_000
    BOUND = 1_000_000
    # Decoys a lag ranking must cut: skewed stamps read late by the same
    # amount, so each judges error zero at the full one-way lag. That lag
    # ranks behind every recorded arrival, while a ranking by error
    # magnitude would select these zero-error decoys first.
    DECOY_SKEWS_NS = [1_000_000, 1_500_000, 2_000_000, 2_500_000, 3_000_000]

    def window_with_starved(self, rtt_ns, errors):
        """The recorded errors plus starved decoys the ranking must cut."""
        one_way_ns = rtt_ns // 2
        true = self.HOST - one_way_ns
        stamps = [(true + error, self.HOST) for error in errors]
        stamps += [(true + skew, self.HOST + skew) for skew in self.DECOY_SKEWS_NS]
        return stamps

    def magnitude_median(self, stamps, rtt_ns, keep):
        """What a ranking by error magnitude would judge on these stamps."""
        one_way_ns = rtt_ns // 2
        by_magnitude = sorted(
            (checks.stamp_error_ns(stamp_ns, host_ns, one_way_ns) for stamp_ns, host_ns in stamps),
            key=abs,
        )
        kept = sorted(by_magnitude[:keep])
        return kept[len(kept) // 2]

    def test_a_recorded_passing_window_stays_within_the_strict_bound(self):
        errors = [
            304970,
            324793,
            375646,
            495357,
            496106,
            520641,
            587340,
            751216,
            827646,
            846155,
        ]
        stamps = self.window_with_starved(374425, errors)
        judged = checks.least_delayed_error_ns(stamps, [374425], 10)
        self.assertEqual(judged, 520641)
        self.assertLessEqual(abs(judged), self.BOUND)
        # The decoys are live: a magnitude ranking selects the five
        # zero-error decoys first and judges 304970 instead of 520641.
        self.assertEqual(self.magnitude_median(stamps, 374425, 10), 304970)
        self.assertNotEqual(self.magnitude_median(stamps, 374425, 10), judged)

    def test_the_recorded_window_shifted_by_a_genuine_2ms_skew_fails(self):
        errors = [
            error + 2_000_000
            for error in (
                304970,
                324793,
                375646,
                495357,
                496106,
                520641,
                587340,
                751216,
                827646,
                846155,
            )
        ]
        stamps = self.window_with_starved(374425, errors)
        judged = checks.least_delayed_error_ns(stamps, [374425], 10)
        self.assertEqual(judged, 2_520_641)
        self.assertGreater(abs(judged), self.BOUND)

    def test_a_recorded_failing_window_still_fails_the_strict_bound(self):
        errors = [
            1010043,
            1048042,
            1063880,
            1108513,
            1157879,
            1160131,
            1196779,
            1265486,
            1337180,
            1378591,
        ]
        stamps = self.window_with_starved(263864, errors)
        judged = checks.least_delayed_error_ns(stamps, [263864], 10)
        self.assertEqual(judged, 1160131)
        self.assertGreater(abs(judged), self.BOUND)


class TestMajorityWithinBound(unittest.TestCase):
    """Scenario 8 passes when most judged windows land within the bound."""

    BOUND = 1_000_000

    def test_two_passing_windows_pass(self):
        self.assertTrue(checks.majority_within_bound([100, -200, 5_000_000], self.BOUND))

    def test_two_failing_windows_fail(self):
        self.assertFalse(checks.majority_within_bound([100, 2_000_000, 5_000_000], self.BOUND))

    def test_every_window_out_fails(self):
        self.assertFalse(
            checks.majority_within_bound([2_000_000, 3_000_000, 4_000_000], self.BOUND)
        )

    def test_every_window_within_passes(self):
        self.assertTrue(checks.majority_within_bound([100, 200, 300], self.BOUND))

    def test_two_early_passes_read_as_decided(self):
        self.assertTrue(checks.majority_within_bound([100, 200], self.BOUND))

    def test_two_early_failures_read_as_decided(self):
        self.assertFalse(checks.majority_within_bound([2_000_000, 3_000_000], self.BOUND))

    def test_a_window_on_the_bound_counts_as_within(self):
        self.assertTrue(
            checks.majority_within_bound([self.BOUND, self.BOUND, 2_000_000], self.BOUND)
        )


class TestCollectUntil(unittest.TestCase):
    def test_pumps_until_count_reached(self):
        seen = []
        checks.collect_until(seen, 3, time.monotonic() + 5.0, 'probe', lambda: seen.append(1.0))
        self.assertEqual(seen, [1.0, 1.0, 1.0])

    def test_times_out_when_nothing_arrives(self):
        with self.assertRaises(AssertionError):
            checks.collect_until([], 1, time.monotonic() - 1.0, 'probe', lambda: None)


class FakeValue:
    """A key/value pair shaped like a diagnostics entry."""

    def __init__(self, key, value):
        self.key = key
        self.value = value


class FakeDiagnostics:
    """A /diagnostics message shaped like the bridge's own."""

    def __init__(self, link_state, entries):
        status = type('S', (), {})()
        status.message = link_state
        status.values = [FakeValue(key, value) for key, value in entries]
        self.status = [status]


class TestHandshakeReady(unittest.TestCase):
    WANTED = ['battery', 'cmd_vel']

    def test_connected_with_all_ok_is_ready(self):
        message = FakeDiagnostics(
            'connected', [('topic 16 battery status', 'ok'), ('topic 17 cmd_vel status', 'ok')]
        )
        self.assertEqual(checks.handshake_missing(message, self.WANTED), [])

    def test_handshaking_link_is_missing(self):
        message = FakeDiagnostics('handshaking', [])
        self.assertEqual(checks.handshake_missing(message, self.WANTED), ['link handshaking'])

    def test_rejected_topic_is_missing(self):
        message = FakeDiagnostics(
            'connected',
            [('topic 16 battery status', 'ok'), ('topic 17 cmd_vel status', 'hash mismatch')],
        )
        self.assertEqual(checks.handshake_missing(message, self.WANTED), ['topic cmd_vel'])

    def test_unlisted_topic_is_missing(self):
        message = FakeDiagnostics('connected', [('topic 16 battery status', 'ok')])
        self.assertEqual(checks.handshake_missing(message, self.WANTED), ['topic cmd_vel'])

    def test_same_name_topics_share_no_key(self):
        message = FakeDiagnostics(
            'connected', [('topic 16 dup status', 'ok'), ('topic 17 dup status', 'ok')]
        )
        self.assertEqual(checks.handshake_missing(message, ['dup']), [])

    def test_refused_same_name_duplicate_is_missing(self):
        message = FakeDiagnostics(
            'connected', [('topic 16 dup status', 'ok'), ('topic 17 dup status', 'name conflict')]
        )
        self.assertEqual(checks.handshake_missing(message, ['dup']), ['topic dup'])


class TestWaitForHandshake(unittest.TestCase):
    WANTED = ['battery', 'cmd_vel']

    def _ready(self):
        return FakeDiagnostics(
            'connected', [('topic 16 battery status', 'ok'), ('topic 17 cmd_vel status', 'ok')]
        )

    def test_ready_report_returns_without_spinning(self):
        spins = []
        took = checks.wait_for_handshake(
            [self._ready()],
            self.WANTED,
            time.monotonic(),
            3.0,
            'handshake',
            lambda: spins.append(1),
        )
        self.assertEqual(spins, [])
        self.assertLess(took, 1.0)

    def test_pumps_spin_until_report_completes(self):
        received = [FakeDiagnostics('handshaking', [])]
        ready = self._ready()
        spins = []

        def spin():
            spins.append(1)
            received.append(ready)

        took = checks.wait_for_handshake(
            received, self.WANTED, time.monotonic(), 3.0, 'handshake', spin
        )
        self.assertEqual(len(spins), 1)
        self.assertGreaterEqual(took, 0.0)

    def test_silent_link_times_out_naming_the_link(self):
        with self.assertRaises(AssertionError) as failure:
            checks.wait_for_handshake(
                [], self.WANTED, time.monotonic() - 10.0, 3.0, 'handshake', lambda: None
            )
        self.assertIn('link silent', str(failure.exception))

    def test_incomplete_handshake_times_out_naming_it(self):
        with self.assertRaises(AssertionError) as failure:
            checks.wait_for_handshake(
                [FakeDiagnostics('handshaking', [])],
                self.WANTED,
                time.monotonic() - 10.0,
                3.0,
                'handshake',
                lambda: None,
            )
        self.assertIn('handshaking', str(failure.exception))

    def test_spin_quantum_stays_short(self):
        self.assertLessEqual(checks.HANDSHAKE_SPIN, 0.05)

    def test_carried_transition_time_is_judged(self):
        since = 1000.0
        at_ns = int((since + 0.25) * 1_000_000_000)
        received = [
            FakeDiagnostics(
                'connected',
                [
                    ('topic 16 battery status', 'ok'),
                    ('topic 17 cmd_vel status', 'ok'),
                    ('connected at', str(at_ns)),
                ],
            )
        ]
        took = checks.wait_for_handshake(
            received, self.WANTED, since, 3.0, 'handshake', lambda: None
        )
        self.assertAlmostEqual(took, 0.25)

    def test_not_available_transition_time_falls_back_to_arrival(self):
        received = [
            FakeDiagnostics(
                'connected',
                [
                    ('topic 16 battery status', 'ok'),
                    ('topic 17 cmd_vel status', 'ok'),
                    ('connected at', 'not available'),
                ],
            )
        ]
        spins = []
        took = checks.wait_for_handshake(
            received,
            self.WANTED,
            time.monotonic(),
            3.0,
            'handshake',
            lambda: spins.append(1),
        )
        self.assertEqual(spins, [])
        self.assertLess(took, 1.0)

    def test_took_comes_from_the_passed_clock(self):
        now = [1000000.0]
        received = [FakeDiagnostics('handshaking', [])]
        ready = self._ready()

        def spin():
            now[0] += 0.25
            received.append(ready)

        took = checks.wait_for_handshake(
            received, self.WANTED, now[0], 3.0, 'handshake', spin, clock=lambda: now[0]
        )
        self.assertAlmostEqual(took, 0.25)


class TestDiscoveryTimeout(unittest.TestCase):
    def test_stays_generous_against_the_handshake_bound(self):
        self.assertGreaterEqual(checks.DISCOVERY_TIMEOUT, 10.0)


class TestTeardownShutdown(unittest.TestCase):
    CLOSE_TIMEOUT = 'Failed to close the session(Error code: -128)'

    def test_clean_shutdown_calls_through(self):
        called = []
        teardown.shutdown(lambda: called.append(True))
        self.assertEqual(called, [True])

    def test_session_close_timeout_logs_instead_of_raising(self):
        def closing():
            raise RuntimeError(self.CLOSE_TIMEOUT)

        logged = io.StringIO()
        with contextlib.redirect_stderr(logged):
            teardown.shutdown(closing)
        self.assertIn(self.CLOSE_TIMEOUT, logged.getvalue())

    def test_other_shutdown_failure_still_raises(self):
        def failing():
            raise RuntimeError('failed to shutdown: some other cause')

        with self.assertRaises(RuntimeError):
            teardown.shutdown(failing)


if __name__ == '__main__':
    unittest.main()
