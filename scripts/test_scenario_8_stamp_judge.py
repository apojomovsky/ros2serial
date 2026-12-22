# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Scenario 8 judges its stamps through the least-delayed helper.

Regression test for #660: the helper's unit tests cannot see the call
site, so reverting the scenario to an all-stamp median stayed green.
This drives the posix scenario module with recording fakes and a stepped
clock, pins the judge call it makes, and needs no ROS.
"""

import types
from pathlib import Path

import ros_stubs

ROOT = Path(__file__).resolve().parent.parent
E2E = ROOT / 'tests' / 'e2e'
POSIX_8 = E2E / 'test_scenario_8_posix.py'


def _record_judge(real_checks):
    """Record each judge call before delegating to the real helper."""
    judge = real_checks.least_delayed_error_ns

    def least_delayed_error_ns(stamps, rtts, keep):
        ros_stubs.events().append(('judge', list(stamps), list(rtts), keep))
        return judge(stamps, rtts, keep)

    real_checks.least_delayed_error_ns = least_delayed_error_ns


def test_scenario_8_judges_through_the_least_delayed_helper(monkeypatch):
    monkeypatch.delenv('R2S_SYNC_BOUND_NS', raising=False)
    saved = ros_stubs.save_stubs()
    try:
        ros_stubs.install_stubs('s8_judge_real_checks', wrap_checks=_record_judge)
        world = ros_stubs.StubWorld(['battery', 'cmd_vel', 'echo_vel', 'log_text', 'time_now'])
        module = world.load('s8_stamp_judge_probe', POSIX_8)
        assert module.HANDSHAKE_TOPICS == world.topics
        module._FIRMWARE = 'fake-firmware'
        module._RELAY = types.SimpleNamespace(mcu_port='/dev/fake', stop=lambda: None)
        assert module.JUDGE_STAMPS == 10
        world.drive(
            module, 'TestScenario8', 'test_skewed_mcu_time_stays_within_bound_of_host_time'
        )
    finally:
        ros_stubs.restore_stubs(saved)
    judges = [event for event in world.events if event[0] == 'judge']
    assert len(judges) == 2, f'expected two judged windows, got {judges!r}'
    for _, stamps, rtts, keep in judges:
        assert keep == module.JUDGE_STAMPS == 10
        assert len(stamps) >= module.MIN_STAMPS
        assert len(rtts) >= 5
        assert all(isinstance(stamp, tuple) and len(stamp) == 2 for stamp in stamps)
        assert all(stamp_ns == host_ns for stamp_ns, host_ns in stamps)
        assert all(rtt == 1_000_000 for rtt in rtts)


def _drive_with_shifts(monkeypatch, shifts):
    """Drive the scenario with scripted per-window stamp shifts.

    Returns the world, the loaded module and the failure message, or
    None for the message when the run passed. Each entry of shifts
    moves every stamp of one judging window ahead by that many
    nanoseconds; entries past the last one repeat it. The bound is the
    nightly strict 1 ms, so a 2 ms shift fails a window.
    """
    monkeypatch.setenv('R2S_SYNC_BOUND_NS', '1000000')
    saved = ros_stubs.save_stubs()
    try:
        ros_stubs.install_stubs('s8_judge_real_checks', wrap_checks=_record_judge)
        world = ros_stubs.StubWorld(
            ['battery', 'cmd_vel', 'echo_vel', 'log_text', 'time_now'], shifts=shifts
        )
        module = world.load('s8_stamp_judge_retry_probe', POSIX_8)
        assert module.HANDSHAKE_TOPICS == world.topics
        module._FIRMWARE = 'fake-firmware'
        module._RELAY = types.SimpleNamespace(mcu_port='/dev/fake', stop=lambda: None)
        assert module.JUDGE_STAMPS == 10
        assert module.MAX_WINDOWS == 3
        try:
            world.drive(
                module, 'TestScenario8', 'test_skewed_mcu_time_stays_within_bound_of_host_time'
            )
        except AssertionError as err:
            return world, module, str(err)
        return world, module, None
    finally:
        ros_stubs.restore_stubs(saved)


def _judges(world):
    return [event for event in world.events if event[0] == 'judge']


def test_scenario_8_passes_when_a_retry_window_recovers(monkeypatch):
    """A bad first window does not fail the run when the next windows land clean."""
    world, module, error = _drive_with_shifts(monkeypatch, [2_000_000, 0])
    assert error is None, f'a clean retry should pass, got: {error}'
    judges = _judges(world)
    assert len(judges) == 3, f'expected a failed window plus two clean ones, got {judges!r}'
    assert [keep for _, _, _, keep in judges] == [module.JUDGE_STAMPS] * 3
    # Round trips accumulate across the windows while each window's
    # stamps start over, so the one-way estimate on a retry only gains
    # faster samples instead of relearning the link from one window.
    (_, _, first_rtts, _), _, (_, retry_stamps, retry_rtts, _) = judges
    assert len(retry_stamps) >= module.MIN_STAMPS
    assert len(retry_rtts) > len(first_rtts)
    assert retry_rtts[: len(first_rtts)] == first_rtts


def test_scenario_8_fails_when_every_window_carries_a_2ms_skew(monkeypatch):
    """A genuine 2 ms skew fails the run once two windows agree."""
    world, module, error = _drive_with_shifts(monkeypatch, [2_000_000] * 3)
    judges = _judges(world)
    assert len(judges) == 2, f'expected two judged windows, got {judges!r}'
    assert error is not None, 'a 2 ms skew in every window should fail'
    assert 'majority' in error, error
    assert str(module.BOUND_NS) in error, error
