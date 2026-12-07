# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The assertions the scenarios share across backends.

Each check takes plain data and a deadline, never ROS handles it creates
itself: the simavr backend reuses these with its own launcher. Thresholds
come from docs/01-testing.md section 10, not from measurements.
"""

import math
import time

# covers: SES-9, SES-18, SES-31, FRM-4, FRM-5

# Graph discovery of new topics rides DDS, which a loaded runner stretches
# past the handshake: scenarios wait it out here, not against their bounds.
DISCOVERY_TIMEOUT = 20.0

# The probe's pause between /diagnostics reads: the reading lands within
# one short spin of the report's arrival instead of a 0.5 s poll quantum.
# The bridge publishes within one poll of entering CONNECTED and carries
# that entry time, so the judged time below carries no arrival bias at all.
HANDSHAKE_SPIN = 0.05

# The diagnostics key carrying the steady-clock nanoseconds at which the
# link entered CONNECTED. The bridge and the probe share one host and one
# CLOCK_MONOTONIC (Linux, 2026-12-06), so the wait below judges the carried
# time against its own monotonic start directly.
CONNECTED_AT_KEY = 'connected at'


def check_float_sequence(values, expected_count, loss_budget, what):
    """A 50 Hz counter stream arrives nearly whole, ordered and integral.

    The firmware publishes 0, 1, 2, ...; a corrupted value would show as a
    non-integer or a step back, and lost frames as a step forward. The
    budget counts lost frames only, so corruption always fails.
    """
    assert len(values) >= expected_count, (
        f'{what}: only {len(values)} of {expected_count} messages arrived'
    )
    for value in values:
        assert float(value).is_integer(), f'{what}: corrupt value {value!r}'
    for earlier, later in zip(values, values[1:], strict=False):
        assert later > earlier, f'{what}: values out of order: {later!r} after {earlier!r}'
    span = int(values[-1]) - int(values[0]) + 1
    assert span - len(values) <= loss_budget, f'{what}: lost {span - len(values)} of {span}'


def check_twist_echo(sent, received, what, *, rel_tol=1e-9, abs_tol=0.0):
    """Every echoed Twist matches what the host published, field for field.

    The posix build carries 64-bit doubles end to end, so the round trip is
    exact. Narrow backends pass a tolerance instead; the comparison stays in
    one place for both.
    """
    assert len(received) == len(sent), f'{what}: {len(received)} echoes for {len(sent)} publishes'
    for want, got in zip(sent, received, strict=True):
        for axis in ('x', 'y', 'z'):
            assert math.isclose(
                getattr(got.linear, axis),
                getattr(want.linear, axis),
                rel_tol=rel_tol,
                abs_tol=abs_tol,
            ), f'{what}: linear.{axis} differs'
        for axis in ('x', 'y', 'z'):
            assert math.isclose(
                getattr(got.angular, axis),
                getattr(want.angular, axis),
                rel_tol=rel_tol,
                abs_tol=abs_tol,
            ), f'{what}: angular.{axis} differs'


def stamp_error_ns(stamp_ns, host_ns, one_way_ns):
    """How far one MCU stamp sits from host time, in nanoseconds.

    The link delay rides on every stamp, so the estimate subtracts half the
    fastest round trip the bridge measured ([SES-24] fits the offset from
    the lowest ones). Positive means the stamp reads ahead of host time.
    """
    return stamp_ns - (host_ns - one_way_ns)


def least_delayed_error_ns(stamps, rtts, keep):
    """The median error of the keep least-delayed stamps.

    Rank by lag, never by error: delay only ever subtracts from the error,
    so ranking by magnitude would re-select the samples where a late read
    happened to cancel a clock error and could never see one. Every stamp
    shifts with the clock, so the lag order stays put and the median of the
    fastest arrivals judges the clock with the probe's own delay removed.
    A window with fewer than keep stamps keeps all of them.
    """
    assert stamps, 'no stamps to judge'
    assert rtts, 'no round trips to place the stamps against'
    one_way_ns = min(rtts) // 2
    lags = [host_ns - stamp_ns for stamp_ns, host_ns in stamps]
    fastest = sorted(range(len(lags)), key=lags.__getitem__)[:keep]
    errors = sorted(stamp_error_ns(stamps[i][0], stamps[i][1], one_way_ns) for i in fastest)
    return errors[len(errors) // 2]


def majority_within_bound(judged_ns, bound_ns):
    """A strict majority of judged windows sits within the bound.

    One window can catch a load transient the next corrections pull back,
    while a clock genuinely off by milliseconds fails every window. Counts
    against the windows judged so far, so stopping on two matching
    verdicts still reads as decided.
    """
    passes = sum(1 for judged in judged_ns if abs(judged) <= bound_ns)
    return passes * 2 > len(judged_ns)


def collect_until(values, count, deadline, what, spin):
    """Wait until values holds count entries, pumping the node to do it.

    spin is a zero-argument callable that runs the node's callbacks once;
    without it the subscription filling values would never fire.
    """
    while len(values) < count:
        assert time.monotonic() < deadline, f'{what}: only {len(values)} of {count} arrived'
        spin()


def wait_for_handshake(received, wanted, since, budget, what, spin, clock=time.monotonic):
    """Block until the latest /diagnostics report shows the handshake done.

    The latest report is read before spinning, so the time kept is the
    arrival of the completing report, never a spin quantum later. A report
    carrying CONNECTED_AT_KEY judges that entry time instead of the
    arrival: the bridge publishes within one poll of entering CONNECTED,
    so the judged time carries no reporting delay. A report without the
    key, or with no value yet, falls back to the arrival time. spin is
    a zero-argument callable that runs the node's callbacks once, pausing
    HANDSHAKE_SPIN between reads. clock reads the clock since came from,
    so callers pass their own time.monotonic and driven tests with a
    stepped clock measure fake seconds. Returns the seconds from since.
    """
    while True:
        missing = handshake_missing(received[-1], wanted) if received else ['link silent']
        observed = clock() - since
        if not missing:
            values = {value.key: value.value for value in received[-1].status[0].values}
            carried = values.get(CONNECTED_AT_KEY)
            if carried in (None, 'not available'):
                return observed
            return int(carried) / 1e9 - since
        assert observed < budget, f'{what} still missing {missing} after {observed:.1f} s'
        spin()


def topic_key(values, name, field):
    """The full diagnostics key for one announced topic's field.

    Per-topic keys read `topic <id> <name> <field>`; the id keeps two
    topics sharing one name apart. Callers name the topic and field and
    this resolves the id, failing loudly on zero or several matches.
    """
    matches = [
        key
        for key in values
        if key.startswith('topic ') and key.endswith(' ' + name + ' ' + field)
    ]
    assert len(matches) == 1, (
        f'expected one key for topic {name!r} field {field!r}, found {matches}'
    )
    return matches[0]


def handshake_missing(message, wanted):
    """What the bridge has not finished handshaking, from one /diagnostics message.

    wanted holds announced names without the graph's leading slash. Empty
    means the link is connected and every wanted topic reads ok. A name
    announced twice needs every entry ok: a refused duplicate still means
    the handshake did not finish that name.
    """
    status = message.status[0]
    if status.message != 'connected':
        return ['link ' + status.message]
    values = {value.key: value.value for value in status.values}
    missing = []
    for name in wanted:
        verdicts = [
            value
            for key, value in values.items()
            if key.startswith('topic ') and key.endswith(' ' + name + ' status')
        ]
        if not verdicts or any(verdict != 'ok' for verdict in verdicts):
            missing.append('topic ' + name)
    return missing
