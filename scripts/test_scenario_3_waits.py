# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Scenario 3 waits for handshake and discovery before priming the echo.

Regression test for #365: the priming loop used to conflate the serial
handshake, DDS discovery and the first echo into one budget, so a stall
in any layer failed as "no echo flow". Both scenario 3 backends now wait
for the handshake, then for discovery of the echo topics, and only then
prime. These tests drive both scenario modules with recording fakes and
pin that order; they need no ROS.
"""

import sys
import types
from pathlib import Path

import ros_stubs

ROOT = Path(__file__).resolve().parent.parent
E2E = ROOT / 'tests' / 'e2e'
POSIX_CASE = E2E / 'test_scenario_3_posix.py'
AVR_CASE = E2E / 'test_scenario_3_avr.py'


def _prime_script(world, module):
    """Spins that bring the echo path up slowly, then deliver every echo."""

    def deliver(topic, make):
        world.deliver(topic, make())

    return [
        lambda: None,
        lambda: deliver('/diagnostics', lambda: ros_stubs.FakeDiagnostics('handshaking')),
        lambda: deliver('/diagnostics', lambda: ros_stubs.FakeDiagnostics('handshaking')),
        lambda: deliver('/diagnostics', lambda: ros_stubs.connected(module.HANDSHAKE_TOPICS)),
        lambda: None,
        lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.PRIME)),
        lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[0])),
        lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[1])),
        lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[2])),
        lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[3])),
        lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[4])),
    ]


def test_posix_primes_only_after_handshake_and_discovery():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs('s3_waits_real_checks', real_time_spawn=True)
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3_posix_waits_probe', POSIX_CASE, stepped=False)
        module._FIRMWARE = 'fake-firmware'
        module._RELAY = types.SimpleNamespace(mcu_port='/dev/fake')
        assert module.TOPIC_BUDGET == 3.0
        assert 'cmd_vel' in module.HANDSHAKE_TOPICS
        assert 'echo_vel' in module.HANDSHAKE_TOPICS
        assert set(module.ECHO_TOPICS) == {'/cmd_vel', '/echo_vel'}
        world.next_script.extend(_prime_script(world, module))
        world.drive(module, 'TestScenario3', 'test_published_twists_come_back_on_the_echo_topic')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = next(event for event in world.events if event[0] == 'wait_for_topics')
    assert discovery[1] == tuple(module.ECHO_TOPICS)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    assert ('sub', '/diagnostics') in world.events
    diag = world.events.index(('sub', '/diagnostics'))
    spawn = world.events.index(('spawn',))
    found = world.events.index(discovery)
    echo_sub = world.events.index(('sub', 'echo_vel'))
    first_pub = next(i for i, event in enumerate(world.events) if event[0] == 'publish')
    assert diag < spawn < found < echo_sub < first_pub


def test_avr_primes_only_after_handshake_and_discovery():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs('s3_waits_real_checks', real_time_spawn=True)
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3_avr_waits_probe', AVR_CASE, stepped=False)
        assert module.TOPIC_BUDGET == 3.0
        assert getattr(module, 'HANDSHAKE_TOPICS', None) is not None, (
            'scenario 3 AVR has no handshake wait'
        )
        assert 'cmd_vel' in module.HANDSHAKE_TOPICS
        assert 'echo_vel' in module.HANDSHAKE_TOPICS
        assert set(module.ECHO_TOPICS) == {'/cmd_vel', '/echo_vel'}
        module._SPAWNED = sys.modules['e2e_support.avr'].spawn('uno')

        def deliver(topic, make):
            world.deliver(topic, make())

        world.next_script.extend(
            [
                lambda: None,
                lambda: deliver('/diagnostics', lambda: ros_stubs.FakeDiagnostics('handshaking')),
                lambda: deliver('/diagnostics', lambda: ros_stubs.FakeDiagnostics('handshaking')),
                lambda: deliver(
                    '/diagnostics', lambda: ros_stubs.connected(module.HANDSHAKE_TOPICS)
                ),
                lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.PRIME)),
                lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[0])),
                lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[1])),
                lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[2])),
                lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[3])),
                lambda: deliver('echo_vel', lambda: ros_stubs.copy_twist(module.SENT[4])),
            ]
        )
        world.drive(module, 'TestScenario3', 'test_published_twists_come_back_on_the_echo_topic')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = next(event for event in world.events if event[0] == 'wait_for_topics')
    assert discovery[1] == tuple(module.ECHO_TOPICS)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    assert ('sub', '/diagnostics') in world.events, 'scenario 3 AVR never reads the handshake'
    diag = world.events.index(('sub', '/diagnostics'))
    found = world.events.index(discovery)
    echo_sub = world.events.index(('sub', 'echo_vel'))
    first_pub = next(i for i, event in enumerate(world.events) if event[0] == 'publish')
    assert diag < found < echo_sub < first_pub
