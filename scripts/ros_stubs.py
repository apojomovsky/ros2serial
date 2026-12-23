# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""One fake ROS world for the scenario wait tests.

The scenario wait tests drive the posix and avr scenario modules without
ROS: recording fakes stand in for rclpy, the message packages and the
e2e_support backends, and a stepped clock keeps every timestamp exact.
The four test files used to hand-write this world each, drifting apart;
this module holds the shared fakes, the installer and the driven world,
so each test file keeps only its scenario scripts and its tests.
"""

import importlib.util
import sys
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
E2E = ROOT / 'tests' / 'e2e'

STEP = 0.25

STUB_NAMES = (
    'launch_testing',
    'launch_testing.markers',
    'rclpy',
    'rclpy.qos',
    'geometry_msgs',
    'geometry_msgs.msg',
    'std_msgs',
    'std_msgs.msg',
    'builtin_interfaces',
    'builtin_interfaces.msg',
    'diagnostic_msgs',
    'diagnostic_msgs.msg',
    'e2e_support',
    'e2e_support.avr',
    'e2e_support.bridge',
    'e2e_support.checks',
    'e2e_support.firmware',
    'e2e_support.fault_proxy',
    'e2e_support.relay',
    'e2e_support.soak',
    'e2e_support.teardown',
)

_current = None


def _world():
    assert _current is not None, 'stub ROS called outside a driven scenario'
    return _current


def events():
    """The event log of the driven world; stubs append, tests assert."""
    return _world().events


def pending_script():
    """The queued spins the next node steps consume."""
    return _world().next_script


def clock():
    """The stepped clock of the driven world."""
    return _world().clock


class FakeClock:
    """A stepped clock: every spin advances it, so timestamps stay exact."""

    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class FakeValue:
    def __init__(self, key, value):
        self.key = key
        self.value = value


class FakeStatus:
    def __init__(self, message, values):
        self.message = message
        self.values = [FakeValue(key, value) for key, value in values]


class FakeDiagnostics:
    def __init__(self, message, values=()):
        self.status = [FakeStatus(message, values)]


class FakeQoS:
    def __init__(self, depth=None, reliability=None):
        self.depth = depth
        self.reliability = reliability


class FakeVector:
    def __init__(self):
        self.x = self.y = self.z = 0.0


class FakeTwist:
    def __init__(self):
        self.linear = FakeVector()
        self.angular = FakeVector()


class FakePublisher:
    def __init__(self, events, topic):
        self._events = events
        self._topic = topic

    def publish(self, msg):
        self._events.append(('publish', self._topic))


class StubNode:
    """A probe node with a scripted spin on the shared stepped clock.

    Each spin steps the clock, runs one queued action, then reports a
    settled link when the world watches topics: the queued script drives
    the handshake scenarios, while the automatic chatter drives the stamp
    judge, whose shifts ride the world's per-window list.
    """

    def __init__(self, events, script, clock, topics=None, shifts=(0,)):
        self._events = events
        self._subs = {}
        self._script = script
        self._clock = clock
        self._topics = topics
        self._shifts = shifts

    def create_subscription(self, msg_type, topic, callback, qos):
        self._events.append(('sub', topic))
        self._subs.setdefault(topic, []).append(callback)
        return ('sub', topic)

    def create_publisher(self, msg_type, topic, qos):
        self._events.append(('pub', topic))
        return FakePublisher(self._events, topic)

    def get_topic_names_and_types(self):
        return [(name, 'type') for name in ('/e2e_ns/cell_voltage', '/e2e_ns/steer', '/time_now')]

    def get_clock(self):
        clock = self._clock
        return types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(nanoseconds=int(clock.now * 1_000_000_000))
        )

    def destroy_node(self):
        self._events.append(('destroy_node',))

    def spin_once(self):
        self._clock.advance(STEP)
        if self._script:
            self._script.pop(0)()
        if self._topics is not None:
            self._report_settled_link()

    def deliver(self, topic, msg):
        for callback in self._subs.get(topic, []):
            callback(msg)

    def _judged_shifts(self):
        judged = sum(1 for event in self._events if event[0] == 'judge')
        return self._shifts[min(judged, len(self._shifts) - 1)]

    def _report_settled_link(self):
        values = [(f'topic {16 + i} {name} status', 'ok') for i, name in enumerate(self._topics)]
        values += [
            ('time sync offset', '0'),
            ('time sync drift', '-4975'),
            ('time sync round trip', '1000000'),
        ]
        self.deliver('/diagnostics', FakeDiagnostics('connected', values))
        host_ns = int(self._clock.now * 1_000_000_000)
        stamp = types.SimpleNamespace(
            sec=(host_ns + self._judged_shifts()) // 1_000_000_000,
            nanosec=(host_ns + self._judged_shifts()) % 1_000_000_000,
        )
        for _ in range(3):
            self.deliver('time_now', stamp)


def connected(names):
    """A connected diagnostics report listing each watched topic as ok."""
    return FakeDiagnostics(
        'connected', [(f'topic {16 + i} {name} status', 'ok') for i, name in enumerate(names)]
    )


def copy_twist(source):
    """An owned copy of a twist probe message, so later sends keep theirs."""
    msg = FakeTwist()
    msg.linear.x, msg.linear.y, msg.linear.z = source.linear.x, source.linear.y, source.linear.z
    msg.angular.x, msg.angular.y, msg.angular.z = (
        source.angular.x,
        source.angular.y,
        source.angular.z,
    )
    return msg


def save_stubs():
    """Snapshot the stubbed module names so a test restores them after."""
    return {name: sys.modules.get(name) for name in STUB_NAMES}


def restore_stubs(saved):
    """Put back the modules save_stubs snapshotted, whatever drove since."""
    for name, stub in saved.items():
        if stub is None:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = stub


def _load_helper(alias, filename):
    spec = importlib.util.spec_from_file_location(alias, E2E / 'e2e_support' / filename)
    helper = importlib.util.module_from_spec(spec)
    sys.modules[alias] = helper
    spec.loader.exec_module(helper)
    return helper


def install_stubs(checks_name, *, soak_name=None, wrap_checks=None, real_time_spawn=False):  # noqa: PLR0915
    """Recording fakes for the ROS imports the scenario modules need.

    Everything is installed here, at test time, so no test module depends
    on which other stub-based module pytest imported first. Nothing here
    touches the real e2e_support package: the helpers load straight from
    their files, keeping the stub package pathless, so a missing fake
    fails loudly instead of importing the real backend.

    Args:
        checks_name: the sys.modules alias holding the real checks helper;
            unique per test file so parallel shards never share it.
        soak_name: when given, the alias holding the real soak helper for
            the scenarios that judge the soak gate.
        wrap_checks: when given, called with the real checks module before
            it is installed, so a test can record the helper calls it pins.
        real_time_spawn: when set, the firmware spawn stamps with the real
            clock, for scenarios that anchor their waits to real time.

    Returns:
        The real checks helper module.
    """
    real_checks = _load_helper(checks_name, 'checks.py')
    if soak_name is not None:
        real_soak = _load_helper(soak_name, 'soak.py')
    else:
        real_soak = types.ModuleType('e2e_support.soak')
    if wrap_checks is not None:
        wrap_checks(real_checks)
    # The helper keeps its file and its real time module: the scenarios
    # pass their own time.monotonic as the clock, so the driven run needs
    # no patching of the helper's globals on any host uptime.

    launch_testing = types.ModuleType('launch_testing')
    markers = types.ModuleType('launch_testing.markers')
    markers.keep_alive = lambda func: func
    launch_testing.markers = markers

    rclpy = types.ModuleType('rclpy')
    qos = types.ModuleType('rclpy.qos')
    qos.QoSProfile = FakeQoS
    qos.ReliabilityPolicy = type('ReliabilityPolicy', (), {'BEST_EFFORT': 1})
    rclpy.qos = qos

    def create_node(name):
        world = _world()
        node = StubNode(world.events, world.next_script, world.clock, world.topics, world.shifts)
        world.nodes.append(node)
        return node

    rclpy.create_node = create_node
    rclpy.init = lambda: events().append(('init',))
    rclpy.spin_once = lambda node, timeout_sec=0.0: node.spin_once()

    geometry_msgs = types.ModuleType('geometry_msgs')
    geometry_msgs_msg = types.ModuleType('geometry_msgs.msg')
    geometry_msgs_msg.Twist = FakeTwist
    geometry_msgs.msg = geometry_msgs_msg

    std_msgs = types.ModuleType('std_msgs')
    std_msgs_msg = types.ModuleType('std_msgs.msg')
    std_msgs_msg.Float32 = type('Float32', (), {})
    std_msgs.msg = std_msgs_msg

    builtin_interfaces = types.ModuleType('builtin_interfaces')
    builtin_interfaces_msg = types.ModuleType('builtin_interfaces.msg')
    builtin_interfaces_msg.Time = type('Time', (), {})
    builtin_interfaces.msg = builtin_interfaces_msg

    diagnostic_msgs = types.ModuleType('diagnostic_msgs')
    diagnostic_msgs_msg = types.ModuleType('diagnostic_msgs.msg')
    diagnostic_msgs_msg.DiagnosticArray = type('DiagnosticArray', (), {})
    diagnostic_msgs.msg = diagnostic_msgs_msg

    bridge = types.ModuleType('e2e_support.bridge')
    bridge.HANDSHAKE_TIMEOUT = 20.0
    bridge.DISCOVERY_SPIN = 0.1
    bridge.wait_for_bridge = lambda node, service='', timeout=0.0: events().append(
        ('wait_for_bridge',)
    )

    def wait_for_topics(node, wanted, since, budget, what, spin):
        assert callable(spin), 'the scenario must pass a spin callback'
        events().append(('wait_for_topics', tuple(wanted), since, budget))
        return 0.0

    bridge.wait_for_topics = wait_for_topics
    bridge.launch_bridge_only = lambda *args, **kwargs: None
    bridge.example_params_file = lambda: None

    firmware = types.ModuleType('e2e_support.firmware')
    firmware.from_run_script = lambda: None
    firmware.build = lambda scratch: None

    if real_time_spawn:

        def spawn(fw, port, args=()):
            events().append(('spawn',))
            proc = types.SimpleNamespace(poll=lambda: None)
            return types.SimpleNamespace(
                pty=port, ready_at=time.monotonic(), proc=proc, stop=lambda: None
            )

    else:

        def spawn(fw, port, args=()):
            events().append(('spawn', clock().now))
            proc = types.SimpleNamespace(poll=lambda: None)
            return types.SimpleNamespace(
                pty=port, ready_at=clock().now, proc=proc, stop=lambda: None
            )

    firmware.spawn = spawn

    avr = types.ModuleType('e2e_support.avr')
    avr.spawn = lambda board='uno': types.SimpleNamespace(
        pty='/dev/fake', ready_at=None, stop=lambda: 0
    )

    fault_proxy = types.ModuleType('e2e_support.fault_proxy')
    fault_proxy.FaultProxy = type('FaultProxy', (), {})

    relay = types.ModuleType('e2e_support.relay')
    relay.PtyRelay = type('PtyRelay', (), {})

    teardown = types.ModuleType('e2e_support.teardown')
    teardown.shutdown = lambda: events().append(('shutdown',))

    support = types.ModuleType('e2e_support')
    for name, child in (
        ('avr', avr),
        ('bridge', bridge),
        ('checks', real_checks),
        ('fault_proxy', fault_proxy),
        ('firmware', firmware),
        ('relay', relay),
        ('soak', real_soak),
        ('teardown', teardown),
    ):
        sys.modules[f'e2e_support.{name}'] = child
        setattr(support, name, child)
    sys.modules['e2e_support'] = support
    sys.modules['launch_testing'] = launch_testing
    sys.modules['launch_testing.markers'] = markers
    sys.modules['rclpy'] = rclpy
    sys.modules['rclpy.qos'] = qos
    sys.modules['geometry_msgs'] = geometry_msgs
    sys.modules['geometry_msgs.msg'] = geometry_msgs_msg
    sys.modules['std_msgs'] = std_msgs
    sys.modules['std_msgs.msg'] = std_msgs_msg
    sys.modules['builtin_interfaces'] = builtin_interfaces
    sys.modules['builtin_interfaces.msg'] = builtin_interfaces_msg
    sys.modules['diagnostic_msgs'] = diagnostic_msgs
    sys.modules['diagnostic_msgs.msg'] = diagnostic_msgs_msg
    return real_checks


class StubWorld:
    """One driven scenario run with its recorded event log."""

    def __init__(self, topics=None, shifts=(0,)):
        global _current
        self.events = []
        self.nodes = []
        self.next_script = []
        self.clock = FakeClock()
        self.topics = topics
        self.shifts = list(shifts)
        _current = self

    def load(self, name, path, *, stepped=True):
        """The scenario module on its clock; pacing is not logic.

        Args:
            name: the sys.modules alias for the loaded scenario probe.
            path: the scenario file to load.
            stepped: when set, the module runs on the shared stepped
                clock; otherwise on the real clock with sleeps patched
                out, for scenarios that anchor waits to real time.
        """
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
        if stepped:
            clock = self.clock
            module.time = types.SimpleNamespace(
                monotonic=clock.monotonic, sleep=lambda seconds: None
            )
        else:
            module.time = types.SimpleNamespace(
                monotonic=time.monotonic, sleep=lambda seconds: None
            )
        return module

    def drive(self, module, cls_name, method_name):
        """Run one scenario test method with this world current."""
        global _current
        _current = self
        case = getattr(module, cls_name)(method_name)
        getattr(module, cls_name).setUpClass()
        try:
            getattr(case, method_name)()
        finally:
            getattr(module, cls_name).tearDownClass()

    def deliver(self, topic, msg):
        """Deliver one message to the most recently created node."""
        self.nodes[-1].deliver(topic, msg)
