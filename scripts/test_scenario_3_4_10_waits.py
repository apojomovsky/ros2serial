# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Discovery waits run from the completed handshake in scenarios 3, 4 and 10.

Regression tests for #412: the discovery budget must run from the completed
handshake, not from the firmware spawn, so a slow handshake cannot spend it.
Each test drives its scenario module with recording fakes and a stepped
clock, pins the wait order, and pins the timestamp the discovery wait starts
from; they need no ROS. The avr tests pin the same staging from bridge-up,
since the boot HELLO predates the bridge there.
"""

import sys
import types
from pathlib import Path

import ros_stubs

ROOT = Path(__file__).resolve().parent.parent
E2E = ROOT / 'tests' / 'e2e'
POSIX_3 = E2E / 'test_scenario_3_posix.py'
POSIX_4 = E2E / 'test_scenario_4_posix.py'
POSIX_10 = E2E / 'test_scenario_10_posix.py'
POSIX_10F = E2E / 'test_scenario_10_framing_posix.py'
AVR_1 = E2E / 'test_scenario_1_avr.py'
AVR_3 = E2E / 'test_scenario_3_avr.py'
AVR_4 = E2E / 'test_scenario_4_avr.py'


class _FakeProxy:
    """Fixed touches once faults are on; the frame count always advances."""

    def __init__(self, host_touched=0, user_touched=0):
        self._calls = 0
        self._faulted = False
        self._host_touched = host_touched
        self._user_touched = user_touched
        self.mcu_port = '/dev/fake'

    def start(self):
        return None

    def stop(self):
        return None

    def set_faults(self, **kwargs):
        if kwargs:
            self._faulted = True

    def counts(self):
        self._calls += 1
        touched = self._faulted
        return {
            'host_to_mcu': types.SimpleNamespace(
                frames=self._calls, frames_touched=self._host_touched if touched else 0
            ),
            'mcu_to_host': types.SimpleNamespace(
                frames=self._calls,
                frames_touched=0,
                user_frames_touched=self._user_touched if touched else 0,
            ),
        }


def _handshake_script(world, names):
    """Silence, then handshake: the discovery wait must start past the spawn."""

    def deliver(topic, make):
        world.deliver(topic, make())

    def handshaking():
        return ros_stubs.FakeDiagnostics('handshaking')

    script = [lambda: deliver('/diagnostics', handshaking)]
    script.append(lambda: deliver('/diagnostics', handshaking))
    script.append(lambda: deliver('/diagnostics', lambda: ros_stubs.connected(names)))
    return script


def _discovery(world):
    return next(event for event in world.events if event[0] == 'wait_for_topics')


def test_posix_3_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_posix_3_probe', POSIX_3)
        module._FIRMWARE = 'fake-firmware'
        module._RELAY = types.SimpleNamespace(mcu_port='/dev/fake', stop=lambda: None)
        assert module.TOPIC_BUDGET == 3.0
        assert set(module.ECHO_TOPICS) == {'/cmd_vel', '/echo_vel'}
        world.next_script.extend(_handshake_script(world, module.HANDSHAKE_TOPICS))
        echoes = [ros_stubs.copy_twist(module.PRIME)] + [
            ros_stubs.copy_twist(sent) for sent in module.SENT
        ]
        for echo in echoes:
            world.next_script.append(lambda echo=echo: world.deliver('echo_vel', echo))
        world.drive(module, 'TestScenario3', 'test_published_twists_come_back_on_the_echo_topic')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = _discovery(world)
    assert discovery[1] == tuple(module.ECHO_TOPICS)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    spawn = next(event for event in world.events if event[0] == 'spawn')
    assert discovery[2] == spawn[1] + 2 * ros_stubs.STEP
    diag = world.events.index(('sub', '/diagnostics'))
    assert diag < world.events.index(('spawn', spawn[1])) < world.events.index(discovery)
    echo_sub = world.events.index(('sub', 'echo_vel'))
    first_pub = next(i for i, event in enumerate(world.events) if event[0] == 'publish')
    assert world.events.index(discovery) < echo_sub < first_pub


def test_posix_4_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_posix_4_probe', POSIX_4)
        module._FIRMWARE = 'fake-firmware'
        module._RELAY = types.SimpleNamespace(mcu_port='/dev/fake', stop=lambda: None)
        assert module.TOPIC_BUDGET == 3.0
        world.next_script.extend(_handshake_script(world, module.HANDSHAKE_TOPICS))
        world.drive(module, 'TestScenario4', 'test_remapping_and_namespace_apply_to_mcu_topics')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = _discovery(world)
    assert discovery[1] == tuple(module.WANTED)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    spawn = next(event for event in world.events if event[0] == 'spawn')
    assert discovery[2] == spawn[1] + 2 * ros_stubs.STEP
    diag = world.events.index(('sub', '/diagnostics'))
    assert diag < world.events.index(('spawn', spawn[1])) < world.events.index(discovery)


def _diag_values(dropped, gaps):
    return {
        'resets': '0',
        'mcu dropped frames': str(dropped),
        'topic 16 battery seq gaps': str(gaps),
        'topic 16 battery direction': 'device to host',
    }


def _drive_10(world, module, method, framing):
    """The full scenario 10 flow with a consistent proxy and battery stream."""
    module._FIRMWARE = 'fake-firmware'
    module._PROXY = _FakeProxy(host_touched=4 if framing else 0, user_touched=3 if framing else 0)
    base = ros_stubs.FakeDiagnostics('connected', list(_diag_values(0, 0).items()))
    final = ros_stubs.FakeDiagnostics(
        'connected', list(_diag_values(1 if framing else 0, 3 if framing else 0).items())
    )
    handshaking = ros_stubs.FakeDiagnostics('handshaking')
    handshake_done = ros_stubs.connected(module.HANDSHAKE_TOPICS)
    state = {'next': 0, 'skips': {50, 150, 250} if framing else set()}

    def spin_flow(diag, values=8):
        for _ in range(values):
            while state['next'] in state['skips']:
                state['next'] += 1
            value = state['next']
            state['next'] += 1
            world.deliver('battery', types.SimpleNamespace(data=value))
        world.deliver('/diagnostics', diag)

    world.next_script.append(lambda: world.deliver('/diagnostics', handshaking))
    world.next_script.append(lambda: world.deliver('/diagnostics', handshaking))
    world.next_script.append(lambda: world.deliver('/diagnostics', handshaking))
    world.next_script.append(lambda: world.deliver('/diagnostics', handshake_done))
    world.next_script.append(lambda: spin_flow(base))
    world.next_script.append(lambda: spin_flow(base))
    for _ in range(60):
        world.next_script.append(lambda: spin_flow(final))
    for _ in range(4):
        world.next_script.append(lambda: spin_flow(final))
    for _ in range(24):
        world.next_script.append(lambda: spin_flow(final))
    for _ in range(3):
        world.next_script.append(lambda: spin_flow(final))
    world.drive(module, 'TestScenario10Framing' if framing else 'TestScenario10', method)


def _check_10_anchor(world, module, real_checks, spins):
    discovery = _discovery(world)
    assert discovery[1] == tuple(module.BATTERY_TOPICS)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    spawn = next(event for event in world.events if event[0] == 'spawn')
    assert discovery[2] == spawn[1] + spins * ros_stubs.STEP
    diag = world.events.index(('sub', '/diagnostics'))
    assert diag < world.events.index(('spawn', spawn[1])) < world.events.index(discovery)


def test_posix_10_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_posix_10_probe', POSIX_10)
        assert module.TOPIC_BUDGET == 3.0
        _drive_10(
            world, module, 'test_corruption_costs_exactly_the_touched_frames_then_recovers', False
        )
    finally:
        ros_stubs.restore_stubs(saved)
    _check_10_anchor(world, module, real_checks, 3)


def test_posix_10_framing_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_posix_10f_probe', POSIX_10F)
        assert module.TOPIC_BUDGET == 3.0
        _drive_10(world, module, 'test_framing_faults_cost_a_bound_then_recover', True)
    finally:
        ros_stubs.restore_stubs(saved)
    _check_10_anchor(world, module, real_checks, 3)


def test_avr_1_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_avr_1_probe', AVR_1)
        module._SPAWNED = sys.modules['e2e_support.avr'].spawn('uno')
        assert module.TOPIC_BUDGET == 3.0
        assert set(module.ANNOUNCED) == {'/battery', '/cmd_vel', '/echo_vel', '/log_text'}
        names = [name.removeprefix('/') for name in module.ANNOUNCED]
        world.next_script.extend(_handshake_script(world, names))
        world.drive(module, 'TestScenario1', 'test_handshake_announces_topics_within_3s_of_hello')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = _discovery(world)
    assert discovery[1] == tuple(module.ANNOUNCED)
    bridge_up = module._SPAWNED.ready_at
    assert discovery[2] == bridge_up + 2 * ros_stubs.STEP
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    assert world.events.index(('wait_for_bridge',)) < world.events.index(('sub', '/diagnostics'))
    assert world.events.index(('sub', '/diagnostics')) < world.events.index(discovery)


def test_avr_3_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_avr_3_probe', AVR_3)
        module._SPAWNED = sys.modules['e2e_support.avr'].spawn('uno')
        assert getattr(module, 'TOPIC_BUDGET', None) == 3.0, (
            'scenario 3 AVR moved its handshake budget'
        )
        assert getattr(module, 'HANDSHAKE_TOPICS', None) is not None, (
            'scenario 3 AVR has no handshake wait'
        )
        assert set(module.ECHO_TOPICS) == {'/cmd_vel', '/echo_vel'}
        world.next_script.extend(_handshake_script(world, module.HANDSHAKE_TOPICS))
        echoes = [ros_stubs.copy_twist(module.PRIME)] + [
            ros_stubs.copy_twist(sent) for sent in module.SENT
        ]
        for echo in echoes:
            world.next_script.append(lambda echo=echo: world.deliver('echo_vel', echo))
        world.drive(module, 'TestScenario3', 'test_published_twists_come_back_on_the_echo_topic')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = _discovery(world)
    assert discovery[1] == tuple(module.ECHO_TOPICS)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    bridge_up = module._SPAWNED.ready_at
    assert discovery[2] == bridge_up + 2 * ros_stubs.STEP
    assert ('sub', '/diagnostics') in world.events, 'scenario 3 AVR never reads the handshake'
    diag = world.events.index(('sub', '/diagnostics'))
    assert diag < world.events.index(discovery)
    echo_sub = world.events.index(('sub', 'echo_vel'))
    first_pub = next(i for i, event in enumerate(world.events) if event[0] == 'publish')
    assert world.events.index(discovery) < echo_sub < first_pub


def test_avr_4_discovers_on_its_own_budget_after_the_handshake():
    saved = ros_stubs.save_stubs()
    real_checks = ros_stubs.install_stubs(
        's3410_waits_real_checks', soak_name='s3410_waits_real_soak'
    )
    try:
        world = ros_stubs.StubWorld()
        module = world.load('s3410_avr_4_probe', AVR_4)
        module._SPAWNED = sys.modules['e2e_support.avr'].spawn('uno')
        assert getattr(module, 'TOPIC_BUDGET', None) == 3.0, (
            'scenario 4 AVR moved its handshake budget'
        )
        assert getattr(module, 'HANDSHAKE_TOPICS', None) is not None, (
            'scenario 4 AVR has no handshake wait'
        )
        world.next_script.extend(_handshake_script(world, module.HANDSHAKE_TOPICS))
        world.drive(module, 'TestScenario4', 'test_remapping_and_namespace_apply_to_mcu_topics')
    finally:
        ros_stubs.restore_stubs(saved)
    discovery = _discovery(world)
    assert discovery[1] == tuple(module.WANTED)
    assert discovery[3] == real_checks.DISCOVERY_TIMEOUT
    bridge_up = module._SPAWNED.ready_at
    assert discovery[2] == bridge_up + 2 * ros_stubs.STEP
    assert ('sub', '/diagnostics') in world.events, 'scenario 4 AVR never reads the handshake'
    assert world.events.index(('wait_for_bridge',)) < world.events.index(('sub', '/diagnostics'))
    assert world.events.index(('sub', '/diagnostics')) < world.events.index(discovery)
