# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Scenario 21: two links in one process stay separate.

Two posix firmwares drive two Bridge components in one
component_container_isolated, each in its own namespace. Each bridge frames
only its own link: the battery flow in each namespace carries its own
firmware's rate, each bridge reports its own firmware's node name, and
neither bridge counts a cross-link CRC error.
"""

import os
import tempfile
import time
import unittest
from pathlib import Path

import launch
import launch_testing.markers
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from e2e_support import bridge as bridge_support
from e2e_support import checks
from e2e_support import firmware
from e2e_support import teardown
from e2e_support.relay import PtyRelay
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Float32

NODE_A = 'r2s_posix_a'
NODE_B = 'r2s_posix_b'
RATE_A_HZ = 10
RATE_B_HZ = 25
WINDOW_S = 10.0
# Each flow arrives nearly whole at its own rate: the counts stay near
# rate times window, so a swapped link reads as two wrong counts.
FLOOR_A = 90
BUDGET_A = 10
FLOOR_B = 225
BUDGET_B = 25

_SCRATCH = None
_FIRMWARE = None
_RELAY_A = None
_RELAY_B = None
_SPAWNED_A = None
_SPAWNED_B = None
_PARAMS = None


def _prepare():
    global _SCRATCH, _FIRMWARE, _RELAY_A, _RELAY_B, _PARAMS
    _SCRATCH = tempfile.TemporaryDirectory(prefix='r2s-e2e-21-')
    scratch = Path(_SCRATCH.name)
    _FIRMWARE = (
        firmware.from_run_script() if 'R2S_E2E_FW' in os.environ else firmware.build(scratch)
    )
    _RELAY_A = PtyRelay()
    _RELAY_A.start()
    _RELAY_B = PtyRelay()
    _RELAY_B.start()
    _PARAMS = bridge_support.example_params_file()


@launch_testing.markers.keep_alive
def generate_test_description():
    _prepare()
    container = Node(
        package='rclcpp_components',
        executable='component_container_isolated',
        name='e2e_two_link_container',
        output='screen',
    )
    load = LoadComposableNodes(
        target_container='e2e_two_link_container',
        composable_node_descriptions=[
            ComposableNode(
                package='r2s_bridge',
                plugin='r2s_bridge::Bridge',
                name='bridge_a',
                namespace='link_a',
                parameters=[str(_PARAMS), {'port': _RELAY_A.host_port}],
            ),
            ComposableNode(
                package='r2s_bridge',
                plugin='r2s_bridge::Bridge',
                name='bridge_b',
                namespace='link_b',
                parameters=[str(_PARAMS), {'port': _RELAY_B.host_port}],
            ),
        ],
    )
    return launch.LaunchDescription([container, load, launch_testing.actions.ReadyToTest()])


def tearDownModule():
    if _SPAWNED_A is not None:
        _SPAWNED_A.stop()
    if _SPAWNED_B is not None:
        _SPAWNED_B.stop()
    if _RELAY_A is not None:
        _RELAY_A.stop()
    if _RELAY_B is not None:
        _RELAY_B.stop()
    if _SCRATCH is not None:
        _SCRATCH.cleanup()


def _values_by_hardware_id(received):
    """The latest /diagnostics status per bridge, keyed by its serial port."""
    latest = {}
    for message in received:
        for status in message.status:
            latest[status.hardware_id] = status
    return latest


def _wait_both_connected(node, received, ports, since):
    """Spin until both bridges report a connected link, within the timeout.

    Graph discovery shows a battery topic before its handshake finishes,
    so the data window below starts from the link states instead: both
    bridges connected means both handshakes delivered their routes.
    """
    wanted = set(ports)
    while True:
        by_port = _values_by_hardware_id(received)
        states = {port: by_port[port].message if port in by_port else 'missing' for port in wanted}
        if all(state == 'connected' for state in states.values()):
            return
        took = time.monotonic() - since
        assert took < bridge_support.HANDSHAKE_TIMEOUT, (
            f'both links never connected after {took:.1f} s: {states}'
        )
        rclpy.spin_once(node, timeout_sec=0.5)


class TestScenario21(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        teardown.shutdown()

    def test_two_links_in_one_process_stay_separate(self):
        global _SPAWNED_A, _SPAWNED_B
        node = rclpy.create_node('e2e_s21_probe')
        try:
            bridge_support.wait_for_bridge(node, service='/link_a/bridge_a/get_parameters')
            bridge_support.wait_for_bridge(node, service='/link_b/bridge_b/get_parameters')
            best_effort = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            flow_a = []
            flow_b = []
            node.create_subscription(
                Float32, '/link_a/battery', lambda msg: flow_a.append(msg.data), best_effort
            )
            node.create_subscription(
                Float32, '/link_b/battery', lambda msg: flow_b.append(msg.data), best_effort
            )
            diagnostics = []
            node.create_subscription(DiagnosticArray, '/diagnostics', diagnostics.append, 10)
            _SPAWNED_A = firmware.spawn(
                _FIRMWARE,
                _RELAY_A.mcu_port,
                ('--node', NODE_A, '--rate', str(RATE_A_HZ), '--no-log-text'),
            )
            spawned_at = time.monotonic()
            _SPAWNED_B = firmware.spawn(
                _FIRMWARE,
                _RELAY_B.mcu_port,
                ('--node', NODE_B, '--rate', str(RATE_B_HZ), '--no-log-text'),
            )
            # Both handshakes finished means both routes deliver: the window
            # below then measures two live flows, not a handshake tail.
            _wait_both_connected(
                node, diagnostics, [_RELAY_A.host_port, _RELAY_B.host_port], spawned_at
            )
            flow_a.clear()
            flow_b.clear()
            diagnostics.clear()
            started = time.monotonic()
            bridge_support.wait_for_topics(
                node,
                ['/link_a/battery', '/link_b/battery'],
                started,
                bridge_support.HANDSHAKE_TIMEOUT,
                'both links announced topics',
                lambda: rclpy.spin_once(node, timeout_sec=bridge_support.DISCOVERY_SPIN),
            )
            window_end = time.monotonic() + WINDOW_S
            while time.monotonic() < window_end:
                rclpy.spin_once(node, timeout_sec=0.5)
            checks.check_float_sequence(list(flow_a), FLOOR_A, BUDGET_A, 'link_a battery at 10 Hz')
            checks.check_float_sequence(list(flow_b), FLOOR_B, BUDGET_B, 'link_b battery at 25 Hz')
            by_port = _values_by_hardware_id(diagnostics)
            self.assertEqual(
                set(by_port),
                {_RELAY_A.host_port, _RELAY_B.host_port},
                'both bridges reported /diagnostics',
            )
            for port, mcu_node in (
                (_RELAY_A.host_port, NODE_A),
                (_RELAY_B.host_port, NODE_B),
            ):
                status = by_port[port]
                self.assertEqual(status.message, 'connected', f'{port} never connected')
                values = {entry.key: entry.value for entry in status.values}
                self.assertEqual(
                    values.get('mcu node name'),
                    mcu_node,
                    f'{port} framed the other link',
                )
                self.assertEqual(values.get('mcu crc errors'), '0', f'{port} counted a CRC error')
                self.assertGreater(
                    int(values.get('mcu rx frames', '0')), 0, f'{port} framed nothing'
                )
        finally:
            node.destroy_node()
