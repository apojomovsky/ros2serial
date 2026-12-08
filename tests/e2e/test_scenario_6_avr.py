# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Scenario 6 on avr: unplug (drop the harness pty) and replug on simavr.

The bridge opens a stable symlink to the harness pty. Unplug stops the
harness and removes the link, so the bridge reads a hangup, enters
DISCONNECTED, and its reopen attempts fail. Replug boots a fresh harness
and repoints the link. The replug first waits out the reopen retry and the
boot wait on the generous timeout, then runs the 3 s budget from the
handshake start, so a slow reopen under load cannot spend the reconnect
budget. The initial handshake first waits out the boot wait on the generous
timeout, then runs the unchanged 3 s budget from the later of the ready
line and the boot wait end.
"""

import os
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing.markers
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from e2e_support import avr as avr_support
from e2e_support import bridge as bridge_support
from e2e_support import checks
from e2e_support import teardown
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Float32

# covers: SES-12, SES-13, SES-21

ANNOUNCED = ['/battery', '/cmd_vel', '/echo_vel', '/log_text']
# The bridge reports announced names without the graph's leading slash.
HANDSHAKE_TOPICS = [name.removeprefix('/') for name in ANNOUNCED]
TOPIC_BUDGET = 3.0
FLOW_COUNT = 15
FLOW_TIMEOUT = 10.0
FLOW_SLACK = 2
# The unplug is already proven once the bridge reports disconnected; the
# hold keeps it down through a few failed reopen attempts, so the retry loop
# proves it never gives up or exits.
UNPLUG_HOLD_S = 3.0
DISCONNECTED_TIMEOUT = 10.0

_SCRATCH = None
_LINK = None
_SPAWNED = []
_PARAMS = None


def _prepare():
    global _SCRATCH, _LINK, _PARAMS
    _SCRATCH = tempfile.TemporaryDirectory(prefix='r2s-e2e-6-avr-')
    _LINK = Path(_SCRATCH.name) / 'bridge_port'
    _PARAMS = bridge_support.example_params_file()


def _spawn_board():
    # Every spawn boots a fresh harness; stopping the live one drops the
    # bridge to DISCONNECTED, and repointing the link reconnects the same
    # way an unplug and replug cycle the hardware port.
    board = os.environ.get('R2S_E2E_BOARD', 'uno')
    spawned = avr_support.spawn(board)
    if _LINK.is_symlink() or _LINK.exists():
        _LINK.unlink()
    os.symlink(spawned.pty, _LINK)
    _SPAWNED.append(spawned)
    spawned.ready_at = time.monotonic()
    return spawned


@launch_testing.markers.keep_alive
def generate_test_description():
    _prepare()
    _spawn_board()
    return bridge_support.launch_bridge_only(str(_LINK), _PARAMS)


def tearDownModule():
    for spawned in _SPAWNED:
        spawned.stop()
    if _SCRATCH is not None:
        _SCRATCH.cleanup()


def _wait_link_ready(node, received, since):
    """Spin until the link leaves boot wait, within the generous timeout.

    The bridge opens the port and waits out boot_wait_ms for an
    unsolicited HELLO before the handshake starts, and under load the
    open itself can lag the firmware ready line. The 3 s handshake budget
    runs from the later of the ready line and this return.
    """
    while True:
        if received and received[-1].status[0].message not in ('disconnected', 'boot_wait'):
            return max(since, time.monotonic())
        took = time.monotonic() - since
        assert took < bridge_support.HANDSHAKE_TIMEOUT, (
            f'link never left boot wait after {took:.1f} s'
        )
        rclpy.spin_once(node, timeout_sec=0.5)


class TestScenario6Avr(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        teardown.shutdown()

    def test_unplug_and_replug_reconnects_without_restarting_the_bridge(self):
        node = rclpy.create_node('e2e_s6_avr_probe')
        try:
            bridge_support.wait_for_bridge(node)
            # Matched before checking the handshake, so the wait below
            # observes bridge state, not DDS discovery of the new topics.
            received = []
            node.create_subscription(DiagnosticArray, '/diagnostics', received.append, 10)
            deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
            while not received:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(time.monotonic(), deadline, 'no /diagnostics flow from the bridge')
            received.clear()
            spawned = _SPAWNED[-1]
            # The boot wait is the bridge's own delay before the handshake
            # starts, so it waits on the generous timeout and the 3 s
            # budget runs from the later of the ready line and its end.
            link_ready_at = _wait_link_ready(node, received, spawned.ready_at)
            took = checks.wait_for_handshake(
                received,
                HANDSHAKE_TOPICS,
                link_ready_at,
                TOPIC_BUDGET,
                'handshake',
                lambda: rclpy.spin_once(node, timeout_sec=checks.HANDSHAKE_SPIN),
                clock=time.monotonic,
            )
            self.assertLessEqual(took, TOPIC_BUDGET, 'handshake took longer than 3 s')
            # Discovery starts when the bridge creates its endpoints at the
            # handshake, so the generous timeout runs from there, not from
            # the harness spawn: a slow handshake must not spend it.
            handshake_done_at = time.monotonic()
            bridge_support.wait_for_topics(
                node,
                ANNOUNCED,
                handshake_done_at,
                checks.DISCOVERY_TIMEOUT,
                'announced topics',
                lambda: rclpy.spin_once(node, timeout_sec=bridge_support.DISCOVERY_SPIN),
            )
            # The bridge forwards MCU traffic best effort, so the probe
            # matches that; a reliable probe would never match.
            best_effort = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            battery = []
            node.create_subscription(
                Float32, 'battery', lambda msg: battery.append(msg.data), best_effort
            )
            deadline = time.monotonic() + bridge_support.HANDSHAKE_TIMEOUT
            while not battery:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(time.monotonic(), deadline, 'no Float32 flow on battery')
            # Unplug: stop the harness and remove the link, so the bridge
            # reads a hangup and its reopen attempts fail instead of
            # landing on a dead slave.
            unplugged = _SPAWNED.pop()
            unplugged.stop()
            os.unlink(_LINK)
            deadline = time.monotonic() + DISCONNECTED_TIMEOUT
            while True:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(
                    time.monotonic(), deadline, 'bridge never reported disconnected after unplug'
                )
                if received and received[-1].status[0].message == 'disconnected':
                    break
            hold_end = time.monotonic() + UNPLUG_HOLD_S
            while time.monotonic() < hold_end:
                rclpy.spin_once(node, timeout_sec=0.5)
            # Replug: a fresh harness under the same link.
            spawned = _spawn_board()
            # The reopen retry and the boot wait ride the generous timeout
            # like the initial handshake's, so only the handshake itself
            # spends the 3 s budget.
            link_ready_at = _wait_link_ready(node, received, spawned.ready_at)
            took = checks.wait_for_handshake(
                received,
                HANDSHAKE_TOPICS,
                link_ready_at,
                TOPIC_BUDGET,
                'reconnect',
                lambda: rclpy.spin_once(node, timeout_sec=checks.HANDSHAKE_SPIN),
                clock=time.monotonic,
            )
            self.assertLessEqual(took, TOPIC_BUDGET, 'reconnect took longer than 3 s')
            self.assertEqual(
                received[-1].status[0].message, 'connected', 'link left connected state'
            )
            final = {value.key: value.value for value in received[-1].status[0].values}
            self.assertEqual(final.get('resets'), '0', 'a clean replug is not an MCU reset')
            handshake_done_at = time.monotonic()
            bridge_support.wait_for_topics(
                node,
                ANNOUNCED,
                handshake_done_at,
                checks.DISCOVERY_TIMEOUT,
                'announced topics',
                lambda: rclpy.spin_once(node, timeout_sec=bridge_support.DISCOVERY_SPIN),
            )
            # The fresh harness counts from 0 again, so the flow after the
            # mark is a new increasing run that proves traffic resumed.
            mark = len(battery)
            deadline = time.monotonic() + FLOW_TIMEOUT
            while len(battery) - mark < FLOW_COUNT:
                rclpy.spin_once(node, timeout_sec=0.5)
                self.assertLess(
                    time.monotonic(), deadline, 'battery flow never resumed after replug'
                )
            checks.check_float_sequence(
                battery[mark:], len(battery) - mark, FLOW_SLACK, 'battery after replug'
            )
        finally:
            node.destroy_node()
