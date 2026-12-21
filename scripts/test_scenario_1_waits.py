# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Scenario 1 stages its waits: handshake on bridge state, then discovery.

Regression test for #411: the discovery budget must run from the completed
handshake, not from the firmware spawn, so a slow handshake cannot spend it.
This drives the posix scenario module with recording fakes and a stepped
clock, pins the wait order, and pins the timestamp the discovery wait starts
from; it needs no ROS.
"""

import types
from pathlib import Path

import ros_stubs

ROOT = Path(__file__).resolve().parent.parent
E2E = ROOT / 'tests' / 'e2e'
POSIX_CASE = E2E / 'test_scenario_1_posix.py'


def _handshake_script(world):
    """Spins that connect the link slowly: silence, then handshake, then ok."""
    return [
        lambda: world.deliver('/diagnostics', ros_stubs.FakeDiagnostics('handshaking')),
        lambda: world.deliver('/diagnostics', ros_stubs.FakeDiagnostics('handshaking')),
        lambda: world.deliver('/diagnostics', ros_stubs.connected(world.module.HANDSHAKE_TOPICS)),
    ]


def test_posix_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs('s1_waits_real_checks')
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s1_posix_waits_probe', POSIX_CASE)
        world.module = module
        module._FIRMWARE = 'fake-firmware'
        module._RELAY = types.SimpleNamespace(mcu_port='/dev/fake')
        assert module.TOPIC_BUDGET == 3.0
        assert set(module.ANNOUNCED) == {
            '/battery',
            '/cmd_vel',
            '/echo_vel',
            '/log_text',
            '/time_now',
        }
        assert module.HANDSHAKE_TOPICS == [name.removeprefix('/') for name in module.ANNOUNCED]
        world.next_script.extend(_handshake_script(world))
        world.drive(module, 'TestScenario1', 'test_handshake_announces_topics_within_3s_of_hello')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = next(event for event in world.events if event[0] == 'wait_for_topics')
    assert discovery[1] == tuple(module.ANNOUNCED)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    spawn = next(event for event in world.events if event[0] == 'spawn')
    ready_at = spawn[1]
    since = discovery[2]
    assert since == ready_at + 2 * ros_stubs.STEP
    diag = world.events.index(('sub', '/diagnostics'))
    assert diag < world.events.index(spawn) < world.events.index(discovery)
