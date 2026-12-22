# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The bundle subcommand: the Arduino library file set, golden bytes and the X-macro expansion.

Covers the bundle path end to end: the exact file set, the banner in every
file, determinism across runs and distros, the distro error, the command
itself, and the golden bytes. The host proof compiles the X-macro expansion
with the real core codec, then checks the table, the publish wrappers and
dispatch against the Python reference; an unknown type in the list must fail
naming it.
"""

import os
import re
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from r2s_gen import bounds
from r2s_gen import bundle
from r2s_gen import cli
from r2s_gen import cpp
from r2s_gen import descriptors
from r2s_gen import emit
from r2s_gen import msgs
from r2s_gen import typehash
from r2s_gen import typelib
from r2s_gen.docs import BOUNDS_URL
from r2s_gen.reference import messages
from r2s_gen.version import __version__
from support import require_checkout
from support import require_core_tree
from support import write_message

GOLDEN = Path(__file__).parent / 'golden' / 'bundle'


def core_include() -> Path:
    """The core headers here, from the checkout or the installed share."""
    return require_core_tree('include')


def core_src() -> Path:
    """The core sources here, from the checkout or the installed share."""
    return require_core_tree('src')


SKETCH_TOPICS = """\
#define R2S_NODE_NAME "test_bundle"
#define R2S_TOPICS(X) \\
    X(Publisher, std_msgs::msg::Float32, battery_pub, "battery") \\
    X(Publisher, std_msgs::msg::String, greeting_pub, "greeting") \\
    X(Subscription, geometry_msgs::msg::Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel) \\
    X(Subscription, sensor_msgs::msg::JointState, joints_sub, "joints", on_joints)
"""
C_SKETCH_TOPICS = """\
#define R2S_NODE_NAME "test_bundle"
#define R2S_TOPICS(X) \\
    X(Publisher, std_msgs__msg__Float32, battery_pub, "battery") \\
    X(Publisher, std_msgs__msg__String, greeting_pub, "greeting") \\
    X(Subscription, geometry_msgs__msg__Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel) \\
    X(Subscription, sensor_msgs__msg__JointState, joints_sub, "joints", on_joints)
"""


def files(distro='jazzy'):
    return bundle.bundle(distro)


def test_files_for_names_the_exact_bundle_set():
    assert bundle.files_for() == (
        'library.properties',
        'src/ros2serial.h',
        'src/ros2serial.hpp',
        'src/r2s_bundled.h',
        'src/r2s_config.h',
        'src/r2s_bundled.c',
        'src/builtin_interfaces/msg/time.hpp',
        'src/geometry_msgs/msg/point.hpp',
        'src/geometry_msgs/msg/pose.hpp',
        'src/geometry_msgs/msg/pose_stamped.hpp',
        'src/geometry_msgs/msg/quaternion.hpp',
        'src/geometry_msgs/msg/transform.hpp',
        'src/geometry_msgs/msg/transform_stamped.hpp',
        'src/geometry_msgs/msg/twist.hpp',
        'src/geometry_msgs/msg/vector3.hpp',
        'src/sensor_msgs/msg/battery_state.hpp',
        'src/sensor_msgs/msg/imu.hpp',
        'src/sensor_msgs/msg/joint_state.hpp',
        'src/sensor_msgs/msg/range.hpp',
        'src/sensor_msgs/msg/temperature.hpp',
        'src/std_msgs/msg/bool.hpp',
        'src/std_msgs/msg/color_rgba.hpp',
        'src/std_msgs/msg/empty.hpp',
        'src/std_msgs/msg/float32.hpp',
        'src/std_msgs/msg/float64.hpp',
        'src/std_msgs/msg/header.hpp',
        'src/std_msgs/msg/int16.hpp',
        'src/std_msgs/msg/int32.hpp',
        'src/std_msgs/msg/int64.hpp',
        'src/std_msgs/msg/int8.hpp',
        'src/std_msgs/msg/string.hpp',
        'src/std_msgs/msg/u_int16.hpp',
        'src/std_msgs/msg/u_int32.hpp',
        'src/std_msgs/msg/u_int64.hpp',
        'src/std_msgs/msg/u_int8.hpp',
        'src/std_srvs/srv/empty_request.hpp',
        'src/std_srvs/srv/empty_response.hpp',
        'src/std_srvs/srv/set_bool_request.hpp',
        'src/std_srvs/srv/set_bool_response.hpp',
        'src/std_srvs/srv/trigger_request.hpp',
        'src/std_srvs/srv/trigger_response.hpp',
        'src/tf2_msgs/msg/tf_message.hpp',
        'src/builtin_interfaces/msg/duration.hpp',
        'src/tf2_msgs/msg/tf2_error.hpp',
        'src/std_srvs/srv/empty.hpp',
        'src/std_srvs/srv/set_bool.hpp',
        'src/std_srvs/srv/trigger.hpp',
        'src/tf2_msgs/action/lookup_transform.hpp',
        'r2s_sources.txt',
    )


def test_bundle_returns_exactly_the_named_files():
    assert sorted(files()) == sorted(bundle.files_for())


def test_every_file_carries_the_version_and_distro_but_no_digest():
    for name, text in files().items():
        assert __version__ in text, name
        assert 'distro jazzy' in text, name
        assert not re.search(r'bundle [0-9a-f]{16}', text), name


def test_the_digest_lives_only_in_the_bundled_header():
    digest = bundle._bundled_digest('jazzy', bundle.bundled_library('jazzy').sources)
    for name, text in files().items():
        if name == 'src/r2s_bundled.h':
            assert f'#define R2S_BUNDLE_HASH "{digest}"' in text, name
        else:
            assert 'R2S_BUNDLE_HASH' not in text, name


def test_bundle_is_byte_identical_run_to_run():
    assert files() == files()


def test_each_distro_bundles_its_own_snapshot():
    assert files('jazzy') != files('lyrical')
    assert files('jazzy') != files('rolling')


def test_every_bundled_type_resolves_from_the_snapshot():
    repository = msgs.MessageRepository(distro='jazzy')
    for type_name in bundle.BUNDLED_TYPES:
        assert repository.load(type_name).type_name == type_name


# Every variable-length field the bundled types reach, with the entry that
# bounds it: the bundle ships no fallback, so this list is the whole supply.
BUNDLED_UNBOUNDED_FIELDS = {
    'geometry_msgs/msg/TransformStamped.child_frame_id': 16,
    'sensor_msgs/msg/BatteryState.cell_voltage': 4,
    'sensor_msgs/msg/BatteryState.cell_temperature': 4,
    'sensor_msgs/msg/BatteryState.location': 16,
    'sensor_msgs/msg/BatteryState.serial_number': 16,
    'sensor_msgs/msg/JointState.name': [6, 16],
    'sensor_msgs/msg/JointState.position': 6,
    'sensor_msgs/msg/JointState.velocity': 6,
    'sensor_msgs/msg/JointState.effort': 6,
    'std_msgs/msg/Header.frame_id': 16,
    'std_msgs/msg/String.data': 16,
    'std_srvs/srv/SetBool_Response.message': 16,
    'std_srvs/srv/Trigger_Response.message': 16,
    'tf2_msgs/action/LookupTransform_Goal.fixed_frame': 16,
    'tf2_msgs/action/LookupTransform_Goal.source_frame': 16,
    'tf2_msgs/action/LookupTransform_Goal.target_frame': 16,
    'tf2_msgs/msg/TF2Error.error_string': 16,
    'tf2_msgs/msg/TFMessage.transforms': 1,
}


def test_the_bundle_bounds_name_every_field_it_needs_and_nothing_more():
    assert bundle.BUNDLE_BOUNDS == BUNDLED_UNBOUNDED_FIELDS


def test_the_bundle_resolves_without_a_fallback_string_bound():
    repository = msgs.MessageRepository(distro='jazzy')
    roots = [*bundle.BUNDLED_TYPES, *bundle.ACTION_NESTED_HEADERS]

    resolved = bounds.resolve(repository, roots, bounds=dict(bundle.BUNDLE_BOUNDS))

    assert resolved['std_msgs/msg/String'].field('data').string_bound == 16


@pytest.mark.parametrize(
    ('type_name', 'field'),
    [
        ('std_msgs/msg/String', 'data'),
        ('std_srvs/srv/Trigger_Response', 'message'),
        ('tf2_msgs/action/LookupTransform_Goal', 'target_frame'),
        ('tf2_msgs/msg/TF2Error', 'error_string'),
    ],
)
def test_a_bundled_field_without_its_entry_is_refused_naming_it(type_name, field):
    without = {
        key: value for key, value in bundle.BUNDLE_BOUNDS.items() if key != f'{type_name}.{field}'
    }
    repository = msgs.MessageRepository(distro='jazzy')
    roots = [*bundle.BUNDLED_TYPES, *bundle.ACTION_NESTED_HEADERS]

    with pytest.raises(bundle.MessageError) as caught:
        bounds.resolve(repository, roots, bounds=without)

    assert str(caught.value) == (
        f"{type_name}.{field}: unbounded string; set bounds['{type_name}.{field}'];"
        f' see {BOUNDS_URL}'
    )


def test_an_unknown_distro_names_the_supported_ones():
    with pytest.raises(bundle.MessageError) as caught:
        files('humble')

    assert (
        str(caught.value)
        == "--distro: unknown distro 'humble'; use one of: jazzy, lyrical, rolling"
    )


def test_the_golden_library_properties_are_emitted():
    assert files()['library.properties'] == (GOLDEN / 'library.properties').read_text(
        encoding='utf-8'
    )


def test_the_golden_sketch_header_is_emitted():
    assert files()['src/ros2serial.h'] == (GOLDEN / 'ros2serial.h').read_text(encoding='utf-8')


def test_the_golden_static_header_is_emitted():
    assert files()['src/ros2serial.hpp'] == (GOLDEN / 'ros2serial.hpp').read_text(encoding='utf-8')


def test_the_golden_bundled_header_is_emitted():
    assert files()['src/r2s_bundled.h'] == (GOLDEN / 'r2s_bundled.h').read_text(encoding='utf-8')


def test_the_bundled_header_matches_golden_under_optimization():
    """The header splicing holds without asserts: normal and -O emits are golden."""
    golden = (GOLDEN / 'r2s_bundled.h').read_text(encoding='utf-8')
    package = Path(bundle.__file__).resolve().parent.parent
    command = [
        'from r2s_gen import bundle',
        'import sys',
        'sys.stdout.write(bundle.bundle()["src/r2s_bundled.h"])',
    ]
    for flag in ([], ['-O']):
        emitted = subprocess.run(
            [sys.executable, *flag, '-c', '; '.join(command)],
            capture_output=True,
            text=True,
            env={**os.environ, 'PYTHONPATH': str(package)},
        )

        assert emitted.returncode == 0, emitted.stderr
        assert emitted.stdout == golden


def test_the_golden_bundled_source_is_emitted():
    assert files()['src/r2s_bundled.c'] == (GOLDEN / 'r2s_bundled.c').read_text(encoding='utf-8')


def test_the_golden_config_header_is_emitted():
    assert files()['src/r2s_config.h'] == (GOLDEN / 'r2s_config.h').read_text(encoding='utf-8')


def test_the_config_header_carries_the_limits_the_bundled_header_declares():
    """One value, two spellings: the core compiles with what the header says."""
    config = files()['src/r2s_config.h']
    bundled = files()['src/r2s_bundled.h']

    for name in ('R2S_MAX_FRAME', 'R2S_MAX_NEST'):
        assert re.search(rf'^#define {name} [0-9]+u$', config, re.MULTILINE), name
        assert name in bundled, name


def test_the_config_header_defines_each_limit_under_its_own_guard():
    """A command line flag still wins, so each limit keeps its #ifndef."""
    config = files()['src/r2s_config.h']

    for name in ('R2S_MAX_FRAME', 'R2S_MAX_NEST', 'R2S_WITH_CODEC'):
        assert f'#ifndef {name}\n#define {name} ' in config, name
        assert f'#endif /* {name} */' in config, name


def test_the_config_header_turns_on_the_dispatch_the_library_ships():
    """A library with descriptor tables must dispatch; dropping the flag
    silently ignores every subscribed frame."""
    config = files()['src/r2s_config.h']

    assert (
        '#ifndef R2S_WITH_CODEC\n#define R2S_WITH_CODEC 1\n#endif /* R2S_WITH_CODEC */' in config
    )


def test_the_config_header_offers_each_channel_as_a_commented_line():
    """The IDE passes no build property, so each channel waits as a comment."""
    config = files()['src/r2s_config.h']

    for name in ('R2S_WITH_SERVICES', 'R2S_WITH_PARAMS', 'R2S_WITH_ACTIONS', 'R2S_WITH_TIME'):
        assert f'/* #define {name} */' in config, name
        assert re.search(rf'^#define {name}(\s|$)', config, re.MULTILINE) is None, name


def test_the_config_header_pairs_each_sized_channel_with_its_frame():
    """The template pairs each sized channel with its frame."""
    config = files()['src/r2s_config.h']
    lines = config.splitlines()

    for name, frame in (('R2S_WITH_SERVICES', '64'), ('R2S_WITH_ACTIONS', '128')):
        at = next(index for index, line in enumerate(lines) if name in line)
        window = '\n'.join(lines[max(0, at - 3) : at + 1])
        assert frame in window, name


def test_the_sketch_header_reads_the_config_before_the_bundle():
    """A lowered frame in r2s_config.h must reach the sketch, not just the core."""
    header = files()['src/ros2serial.h']

    assert header.index('#include "r2s/r2s_arch.h"') < header.index('#include "r2s_bundled.h"')


def test_the_sketch_header_serves_the_runtime_api_without_a_topic_list():
    header = files()['src/ros2serial.h']

    assert '#if defined(__cplusplus) && !defined(R2S_TOPICS)' in header
    assert '#include "r2s/runtime.hpp"' in header


def test_the_sketch_header_refuses_a_c_sketch_without_a_topic_list():
    header = files()['src/ros2serial.h']

    assert '#if !defined(R2S_TOPICS) && !defined(__cplusplus)' in header
    assert '#error' in header


def test_the_sketch_header_keeps_the_x_macro_expansion_for_a_topic_list():
    header = files()['src/ros2serial.h']

    assert '#ifdef R2S_TOPICS' in header
    assert 'enum r2s_topic_slot { R2S_TOPICS(R2S_X_SLOT) R2S_SLOT_COUNT };' in header
    assert (
        'void r2s_codec_dispatch(uint8_t topic_id, uint8_t seq, const uint8_t *payload, '
        'uint16_t len)' in header
    )


def sketch_include_block(header):
    """The `#ifdef __cplusplus` block of the sketch header, as the rows see it."""
    start = header.index('#ifdef __cplusplus\n')
    return header[start : header.index('#endif\n', start)]


def test_the_sketch_header_includes_every_header_the_library_ships():
    """The block and the file set are one fact: a header that ships is included."""
    library = bundle.bundled_library('jazzy')
    block = sketch_include_block(files()['src/ros2serial.h'])

    for path in library.headers():
        assert f'#include <{path.removeprefix("src/")}>' in block, path


@pytest.mark.parametrize(
    'type_name',
    [
        'sensor_msgs/msg/Range',
        'std_msgs/msg/Bool',
        'std_srvs/srv/Trigger_Request',
        'std_srvs/srv/Trigger_Response',
        'tf2_msgs/msg/TFMessage',
    ],
)
def test_a_row_naming_a_bundled_type_outside_the_literal_block_compiles(tmp_path, type_name):
    """A hand-written block left these carried types unnamed, so their rows could not compile."""
    root = sketch_dir(tmp_path, files())
    body = case_with_rows(f'X(Publisher, {cpp.cpp_type(type_name)}, row_pub, "row")')

    compiled = compile_case_cxx(root, body)

    assert compiled.returncode == 0, compiled.stderr


def test_the_bundle_ships_the_cpp_message_headers():
    files = bundle.bundle('jazzy')

    for type_name in bundle.BUNDLED_TYPES:
        path = f'src/{cpp.message_path(type_name)}'
        assert path in files
        assert 'namespace r2s' in files[path]


def test_the_bundle_ships_the_trigger_service_header():
    files = bundle.bundle('jazzy')
    repository = msgs.MessageRepository(distro='jazzy')

    assert 'src/std_srvs/srv/trigger.hpp' in files
    header = files['src/std_srvs/srv/trigger.hpp']
    assert 'struct Trigger' in header
    assert 'using Request = Trigger_Request' in header
    assert 'using Response = Trigger_Response' in header
    assert 'std_srvs/srv/Trigger' in header
    service_hash = typehash.service_hash(repository, 'std_srvs/srv/Trigger')
    raw = bytes.fromhex(service_hash[len('RIHS01_') :])[:8]
    hashed = ', '.join(f'0x{byte:02x}u' for byte in raw)
    assert hashed in header
    assert 'srv_traits<std_srvs::srv::Trigger_Request>' in header


def test_the_bundle_command_writes_the_library_files(tmp_path, capsys):
    out = tmp_path / 'out'

    assert cli.main(['bundle', '--distro', 'jazzy', '--out', str(out)]) == 0
    assert sorted(
        path.relative_to(out).as_posix() for path in out.rglob('*') if path.is_file()
    ) == sorted(bundle.files_for())
    assert 'src/ros2serial.h' in capsys.readouterr().out


def test_the_bundle_command_defaults_to_jazzy(tmp_path):
    out = tmp_path / 'out'

    assert cli.main(['bundle', '--out', str(out)]) == 0
    assert (out / 'src' / 'r2s_bundled.c').is_file()


def test_the_bundle_command_rejects_an_unknown_distro(tmp_path, capsys):
    assert cli.main(['bundle', '--distro', 'humble', '--out', str(tmp_path / 'out')]) == 1
    assert "--distro: unknown distro 'humble'" in capsys.readouterr().err


def sketch_dir(tmp_path, out_files):
    root = tmp_path / 'sketch'
    for name, text in out_files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding='utf-8')
    return root


def compile_unit(root, source, extra=()):
    obj = root / (Path(source).stem + '.o')
    compiled = subprocess.run(
        [
            'cc',
            '-std=c99',
            '-pedantic',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            *extra,
            '-c',
            str(source),
            '-o',
            str(obj),
        ],
        capture_output=True,
        text=True,
    )
    assert compiled.returncode == 0, compiled.stderr
    return obj


def compile_cxx_unit(root, source):
    """Compile one sketch translation unit: rows name C++ types, so the proof builds as C++."""
    obj = root / (Path(source).stem + '.o')
    compiled = subprocess.run(
        [
            'g++',
            '-std=c++11',
            '-pedantic',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            '-c',
            str(source),
            '-o',
            str(obj),
        ],
        capture_output=True,
        text=True,
    )
    assert compiled.returncode == 0, compiled.stderr
    return obj


def compile_sketch(root, sources, core_sources, extra=()):
    """
    Link the sketch: its translation units read the limits from the header.

    The core ones take them as defines, as the Arduino build does.
    """
    objects = [
        compile_cxx_unit(root, source) if source.endswith('.cpp') else compile_unit(root, source)
        for source in sources
    ]
    objects += [compile_unit(root, source, extra) for source in core_sources]
    linked = subprocess.run(
        ['g++', *[str(obj) for obj in objects], '-o', str(root / 'sketch')],
        capture_output=True,
        text=True,
    )
    assert linked.returncode == 0, linked.stderr


def c_bytes(payload):
    return ', '.join(f'0x{byte:02x}' for byte in payload)


def proof_vectors():
    """Build the reference payloads and hashes every host proof checks against."""
    repository = msgs.MessageRepository(distro='jazzy')
    battery = messages.encode(repository, 'std_msgs/msg/Float32', {'data': 1.5}, narrow=False)
    greeting = messages.encode(repository, 'std_msgs/msg/String', {'data': 'hi'}, narrow=False)
    twist = {
        'linear': {'x': 1.0, 'y': 2.0, 'z': 3.0},
        'angular': {'x': 4.0, 'y': 5.0, 'z': 6.0},
    }
    twist_payload = messages.encode(repository, 'geometry_msgs/msg/Twist', twist, narrow=False)
    joints = {
        'header': {'stamp': {'sec': 1, 'nanosec': 2}, 'frame_id': 'base'},
        'name': ['a', 'bb'],
        'position': [1.0, 2.0],
        'velocity': [3.0],
        'effort': [],
    }
    joints_payload = messages.encode(
        repository, 'sensor_msgs/msg/JointState', joints, narrow=False
    )
    twist_narrow = messages.encode(repository, 'geometry_msgs/msg/Twist', twist, narrow=True)
    hashes = {}
    for type_name in (
        'std_msgs/msg/Float32',
        'std_msgs/msg/String',
        'geometry_msgs/msg/Twist',
        'sensor_msgs/msg/JointState',
    ):
        digest = typehash.type_hash(repository, type_name)
        hashes[type_name] = ', '.join(
            f'0x{byte:02x}' for byte in bytes.fromhex(digest[len('RIHS01_') :])[:8]
        )
    return battery, greeting, twist_payload, joints_payload, twist_narrow, hashes


def host_sketch(frame, nest):
    battery, greeting, twist_payload, joints_payload, twist_narrow, hashes = proof_vectors()
    return (
        """\
/* The host proof of the X-macro expansion: the table, the wrappers and
 * dispatch against the Python reference, with stubbed session and tx. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

"""
        + SKETCH_TOPICS
        + f'#define EXPECTED_FRAME {frame}u\n#define EXPECTED_NEST {nest}u\n'
        + '#include "ros2serial.h"\n'
        + 'static geometry_msgs::msg::Twist got_twist;\n'
        + """\
static sensor_msgs::msg::JointState got_joints;
static uint8_t got_twist_calls;
static uint8_t got_joints_calls;

extern uint8_t stub_tx_payload[2048];
extern uint16_t stub_tx_len;
extern uint8_t stub_refused;
extern uint8_t stub_error_code;
extern uint8_t stub_error_topic;
extern uint8_t stub_error_field;
extern uint16_t stub_error_count;

void on_cmd_vel(const geometry_msgs::msg::Twist &msg)
{
    got_twist = msg;
    got_twist_calls++;
}

void on_joints(const sensor_msgs::msg::JointState &msg)
{
    got_joints = msg;
    got_joints_calls++;
}

#define CHECK(cond) \\
    do { \\
        if (!(cond)) { \\
            printf("fail line %d: %s\\n", __LINE__, #cond); \\
            return 1; \\
        } \\
    } while (0)

int main(void)
{
    static const uint8_t battery_payload[] = {"""
        + c_bytes(battery)
        + """};
    static const uint8_t greeting_payload[] = {"""
        + c_bytes(greeting)
        + """};
    static const uint8_t twist_payload[] = {"""
        + c_bytes(twist_payload)
        + """};
    static const uint8_t joints_payload[] = {"""
        + c_bytes(joints_payload)
        + """};
    static const uint8_t twist_narrow[] = {"""
        + c_bytes(twist_narrow)
        + """};
    static const uint8_t float_hash[] = {"""
        + hashes['std_msgs/msg/Float32']
        + """};
    std_msgs::msg::Float32 battery;
    std_msgs::msg::String greeting;
    sensor_msgs::msg::JointState joints;
    r2s_codec_out_t out = {NULL, 0u, 0u, 0u};
    uint8_t field = 0xFFu;
    uint8_t narrow = 0u;

    CHECK(R2S_TOPIC_COUNT == 4u);
    CHECK(R2S_MAX_FRAME == EXPECTED_FRAME);
    CHECK(R2S_MAX_NEST == EXPECTED_NEST);
    CHECK(r2s_topics[0].topic_id == 16u);
    CHECK(r2s_topics[3].topic_id == 19u);
    CHECK(r2s_topics[0].flags == (uint8_t)(0x00u | R2S_NARROW_FLAG));
    CHECK(r2s_topics[2].flags == (uint8_t)(0x01u | R2S_NARROW_FLAG));
    CHECK(strcmp(r2s_topics[1].type_name, "std_msgs/msg/String") == 0);
    CHECK(strcmp(r2s_topics[3].topic_name, "joints") == 0);
    CHECK(memcmp(r2s_topics[0].type_hash, float_hash, 8) == 0);

    memset(&battery, 0, sizeof battery);
    battery.data = 1.5f;
    CHECK(r2s_publish_battery_pub(&battery) == R2S_OK);
    CHECK(stub_tx_len == sizeof battery_payload);
    CHECK(memcmp(stub_tx_payload, battery_payload, sizeof battery_payload) == 0);

    memset(&greeting, 0, sizeof greeting);
    strcpy(greeting.data, "hi");
    CHECK(r2s_publish_greeting_pub(&greeting) == R2S_OK);
    CHECK(stub_tx_len == sizeof greeting_payload);
    CHECK(memcmp(stub_tx_payload, greeting_payload, sizeof greeting_payload) == 0);

    r2s_codec_dispatch(18u, 7u, twist_payload, (uint16_t)sizeof twist_payload);
    CHECK(got_twist_calls == 1u);
    CHECK(got_twist.linear.x == 1.0);
    CHECK(got_twist.angular.z == 6.0);
    CHECK(stub_refused == 0u);

    r2s_codec_dispatch(19u, 3u, joints_payload, (uint16_t)sizeof joints_payload);
    CHECK(got_joints_calls == 1u);
    CHECK(got_joints.name.size == 2u);
    CHECK(strcmp(got_joints.name.data[0], "a") == 0);
    CHECK(got_joints.position.data[1] == 2.0);
    CHECK(stub_refused == 0u);

    CHECK(stub_error_count == 0u);
    r2s_codec_dispatch(200u, 0u, twist_payload, (uint16_t)sizeof twist_payload);
    CHECK(stub_refused == 1u);
    CHECK(stub_error_code == 2u);
    CHECK(stub_error_topic == 200u);
    CHECK(stub_error_field == 0xFFu);
    CHECK(stub_error_count == 1u);
    r2s_codec_dispatch(18u, 8u, twist_payload, 1u);
    CHECK(stub_refused == 2u);
    CHECK(stub_error_count == 1u);

    memset(&joints, 0, sizeof joints);
    joints.header.stamp.sec = 1;
    joints.header.stamp.nanosec = 2;
    strcpy(joints.header.frame_id, "base");
    strcpy(joints.name.data[0], "a");
    strcpy(joints.name.data[1], "bb");
    joints.name.size = 2u;
    joints.position.data[0] = 1.0;
    joints.position.data[1] = 2.0;
    joints.position.size = 2u;
    joints.velocity.data[0] = 3.0;
    joints.velocity.size = 1u;
    out.len = 0u;
    field = 0xFFu;
    CHECK(
        r2s_codec_encode(
            &R2S_BUNDLED_TABLE_sensor_msgs_msg_JointState,
            R2S_BUNDLED_INDEX_sensor_msgs_msg_JointState,
            &joints,
            narrow,
            &out,
            &field) == R2S_OK);
    CHECK(out.len == sizeof joints_payload);
    CHECK(out.len + 4u <= R2S_MAX_FRAME);

    narrow = 1u;
    out.len = 0u;
    field = 0xFFu;
    {
        geometry_msgs::msg::Twist narrow_twist;
        uint8_t narrow_buf[64];
        out.buf = narrow_buf;
        out.cap = (uint16_t)sizeof narrow_buf;
        memset(&narrow_twist, 0, sizeof narrow_twist);
        narrow_twist.linear.x = 1.0;
        narrow_twist.linear.y = 2.0;
        narrow_twist.linear.z = 3.0;
        narrow_twist.angular.x = 4.0;
        narrow_twist.angular.y = 5.0;
        narrow_twist.angular.z = 6.0;
        CHECK(
            r2s_codec_encode(
                &R2S_BUNDLED_TABLE_geometry_msgs_msg_Twist,
                R2S_BUNDLED_INDEX_geometry_msgs_msg_Twist,
                &narrow_twist,
                narrow,
                &out,
                &field) == R2S_OK);
        CHECK(out.len == sizeof twist_narrow);
        CHECK(memcmp(narrow_buf, twist_narrow, sizeof twist_narrow) == 0);
    }

    printf("bundle-host-ok\\n");
    return 0;
}
"""
    )


STUBS = """\
/* Stubbed session and tx: the host proof drives the expansion, not the link. */
#include <stdint.h>

#include "r2s/r2s.h"

uint8_t stub_tx_payload[2048];
uint16_t stub_tx_len;
uint8_t stub_refused;
uint8_t stub_error_code;
uint8_t stub_error_topic;
uint8_t stub_error_field;
uint16_t stub_error_count;

uint8_t r2s_connected(void)
{
    return 1u;
}

uint8_t r2s_session_find_topic(uint8_t topic_id)
{
    if (topic_id < 16u || topic_id > 19u) {
        return 0xFFu;
    }
    return (uint8_t)(topic_id - 16u);
}

void r2s_error_note(uint8_t code, uint8_t topic_id, uint8_t field, uint16_t count)
{
    stub_error_code = code;
    stub_error_topic = topic_id;
    stub_error_field = field;
    stub_error_count = count;
}

uint8_t r2s_session_topic_flags(uint8_t index)
{
    (void)index;
    return 0u;
}

uint8_t r2s_session_topic_status(uint8_t index)
{
    (void)index;
    return 0u;
}

uint8_t r2s_session_tx_seq(uint8_t index)
{
    (void)index;
    return 0u;
}

void r2s_session_advance_tx_seq(uint8_t index)
{
    (void)index;
}

uint16_t r2s_session_note_rx_seq(uint8_t index, uint8_t seq)
{
    (void)index;
    (void)seq;
    return 0u;
}

r2s_status_t r2s_tx_begin(uint8_t topic_id, uint8_t seq, uint16_t payload_len)
{
    (void)topic_id;
    (void)seq;
    (void)payload_len;
    stub_tx_len = 0u;
    return R2S_OK;
}

r2s_status_t r2s_tx_byte(uint8_t byte)
{
    stub_tx_payload[stub_tx_len] = byte;
    stub_tx_len++;
    return R2S_OK;
}

r2s_status_t r2s_tx_end(void)
{
    return R2S_OK;
}

void r2s_framer_count_refused(void)
{
    stub_refused++;
}
"""


def test_the_expansion_matches_the_reference_on_the_host(tmp_path):
    out_files = files()
    root = sketch_dir(tmp_path, out_files)
    frame = frame_limit(out_files)
    nest = nest_limit(out_files)
    (root / 'sketch.cpp').write_text(host_sketch(frame, nest), encoding='utf-8')
    (root / 'stubs.c').write_text(STUBS, encoding='utf-8')

    compile_sketch(
        root,
        [
            str(root / 'sketch.cpp'),
            str(root / 'stubs.c'),
            str(root / 'src' / 'r2s_bundled.c'),
        ],
        [
            str(core_src() / 'codec.c'),
            str(core_src() / 'float.c'),
            str(core_src() / 'varint.c'),
            str(core_src() / 'dispatch.c'),
        ],
        extra=(
            '-DR2S_WITH_CODEC',
            f'-DR2S_MAX_FRAME={frame}',
            f'-DR2S_MAX_NEST={nest}',
        ),
    )
    run = subprocess.run([str(root / 'sketch')], capture_output=True, text=True)

    assert run.returncode == 0, run.stdout + run.stderr
    assert 'bundle-host-ok' in run.stdout


def host_sketch_c(frame, nest):
    battery, greeting, twist_payload, joints_payload, twist_narrow, hashes = proof_vectors()
    return (
        """\
/* The host proof of the C X-macro expansion: the table, the wrappers and
 * dispatch against the Python reference, with stubbed session and tx. */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

"""
        + C_SKETCH_TOPICS
        + f'#define EXPECTED_FRAME {frame}u\n#define EXPECTED_NEST {nest}u\n'
        + '#include "ros2serial.h"\n'
        + 'static geometry_msgs__msg__Twist got_twist;\n'
        + """\
static sensor_msgs__msg__JointState got_joints;
static uint8_t got_twist_calls;
static uint8_t got_joints_calls;

extern uint8_t stub_tx_payload[2048];
extern uint16_t stub_tx_len;
extern uint8_t stub_refused;
extern uint8_t stub_error_code;
extern uint8_t stub_error_topic;
extern uint8_t stub_error_field;
extern uint16_t stub_error_count;

void on_cmd_vel(const geometry_msgs__msg__Twist *msg)
{
    got_twist = *msg;
    got_twist_calls++;
}

void on_joints(const sensor_msgs__msg__JointState *msg)
{
    got_joints = *msg;
    got_joints_calls++;
}

#define CHECK(cond) \\
    do { \\
        if (!(cond)) { \\
            printf("fail line %d: %s\\n", __LINE__, #cond); \\
            return 1; \\
        } \\
    } while (0)

int main(void)
{
    static const uint8_t battery_payload[] = {"""
        + c_bytes(battery)
        + """};
    static const uint8_t greeting_payload[] = {"""
        + c_bytes(greeting)
        + """};
    static const uint8_t twist_payload[] = {"""
        + c_bytes(twist_payload)
        + """};
    static const uint8_t joints_payload[] = {"""
        + c_bytes(joints_payload)
        + """};
    static const uint8_t twist_narrow[] = {"""
        + c_bytes(twist_narrow)
        + """};
    static const uint8_t float_hash[] = {"""
        + hashes['std_msgs/msg/Float32']
        + """};
    std_msgs__msg__Float32 battery;
    std_msgs__msg__String greeting;
    sensor_msgs__msg__JointState joints;
    r2s_codec_out_t out = {NULL, 0u, 0u, 0u};
    uint8_t field = 0xFFu;
    uint8_t narrow = 0u;

    CHECK(R2S_TOPIC_COUNT == 4u);
    CHECK(R2S_MAX_FRAME == EXPECTED_FRAME);
    CHECK(R2S_MAX_NEST == EXPECTED_NEST);
    CHECK(r2s_topics[0].topic_id == 16u);
    CHECK(r2s_topics[3].topic_id == 19u);
    CHECK(r2s_topics[0].flags == (uint8_t)(0x00u | R2S_NARROW_FLAG));
    CHECK(r2s_topics[2].flags == (uint8_t)(0x01u | R2S_NARROW_FLAG));
    CHECK(strcmp(r2s_topics[1].type_name, "std_msgs/msg/String") == 0);
    CHECK(strcmp(r2s_topics[3].topic_name, "joints") == 0);
    CHECK(memcmp(r2s_topics[0].type_hash, float_hash, 8) == 0);

    memset(&battery, 0, sizeof battery);
    battery.data = 1.5f;
    CHECK(r2s_publish_battery_pub(&battery) == R2S_OK);
    CHECK(stub_tx_len == sizeof battery_payload);
    CHECK(memcmp(stub_tx_payload, battery_payload, sizeof battery_payload) == 0);

    memset(&greeting, 0, sizeof greeting);
    strcpy(greeting.data, "hi");
    CHECK(r2s_publish_greeting_pub(&greeting) == R2S_OK);
    CHECK(stub_tx_len == sizeof greeting_payload);
    CHECK(memcmp(stub_tx_payload, greeting_payload, sizeof greeting_payload) == 0);

    r2s_codec_dispatch(18u, 7u, twist_payload, (uint16_t)sizeof twist_payload);
    CHECK(got_twist_calls == 1u);
    CHECK(got_twist.linear.x == 1.0);
    CHECK(got_twist.angular.z == 6.0);
    CHECK(stub_refused == 0u);

    r2s_codec_dispatch(19u, 3u, joints_payload, (uint16_t)sizeof joints_payload);
    CHECK(got_joints_calls == 1u);
    CHECK(got_joints.name.size == 2u);
    CHECK(strcmp(got_joints.name.data[0], "a") == 0);
    CHECK(got_joints.position.data[1] == 2.0);
    CHECK(stub_refused == 0u);

    CHECK(stub_error_count == 0u);
    r2s_codec_dispatch(200u, 0u, twist_payload, (uint16_t)sizeof twist_payload);
    CHECK(stub_refused == 1u);
    CHECK(stub_error_code == 2u);
    CHECK(stub_error_topic == 200u);
    CHECK(stub_error_field == 0xFFu);
    CHECK(stub_error_count == 1u);
    r2s_codec_dispatch(18u, 8u, twist_payload, 1u);
    CHECK(stub_refused == 2u);
    CHECK(stub_error_count == 1u);

    memset(&joints, 0, sizeof joints);
    joints.header.stamp.sec = 1;
    joints.header.stamp.nanosec = 2;
    strcpy(joints.header.frame_id, "base");
    strcpy(joints.name.data[0], "a");
    strcpy(joints.name.data[1], "bb");
    joints.name.size = 2u;
    joints.position.data[0] = 1.0;
    joints.position.data[1] = 2.0;
    joints.position.size = 2u;
    joints.velocity.data[0] = 3.0;
    joints.velocity.size = 1u;
    out.len = 0u;
    field = 0xFFu;
    CHECK(
        r2s_codec_encode(
            &R2S_BUNDLED_TABLE_sensor_msgs_msg_JointState,
            R2S_BUNDLED_INDEX_sensor_msgs_msg_JointState,
            &joints,
            narrow,
            &out,
            &field) == R2S_OK);
    CHECK(out.len == sizeof joints_payload);
    CHECK(out.len + 4u <= R2S_MAX_FRAME);

    narrow = 1u;
    out.len = 0u;
    field = 0xFFu;
    {
        geometry_msgs__msg__Twist narrow_twist;
        uint8_t narrow_buf[64];
        out.buf = narrow_buf;
        out.cap = (uint16_t)sizeof narrow_buf;
        memset(&narrow_twist, 0, sizeof narrow_twist);
        narrow_twist.linear.x = 1.0;
        narrow_twist.linear.y = 2.0;
        narrow_twist.linear.z = 3.0;
        narrow_twist.angular.x = 4.0;
        narrow_twist.angular.y = 5.0;
        narrow_twist.angular.z = 6.0;
        CHECK(
            r2s_codec_encode(
                &R2S_BUNDLED_TABLE_geometry_msgs_msg_Twist,
                R2S_BUNDLED_INDEX_geometry_msgs_msg_Twist,
                &narrow_twist,
                narrow,
                &out,
                &field) == R2S_OK);
        CHECK(out.len == sizeof twist_narrow);
        CHECK(memcmp(narrow_buf, twist_narrow, sizeof twist_narrow) == 0);
    }

    printf("bundle-host-c-ok\\n");
    return 0;
}
"""
    )


def test_the_c_expansion_matches_the_reference_on_the_host(tmp_path):
    out_files = files()
    root = sketch_dir(tmp_path, out_files)
    frame = frame_limit(out_files)
    nest = nest_limit(out_files)
    (root / 'sketch.c').write_text(host_sketch_c(frame, nest), encoding='utf-8')
    (root / 'stubs.c').write_text(STUBS, encoding='utf-8')

    compile_sketch(
        root,
        [
            str(root / 'sketch.c'),
            str(root / 'stubs.c'),
            str(root / 'src' / 'r2s_bundled.c'),
        ],
        [
            str(core_src() / 'codec.c'),
            str(core_src() / 'float.c'),
            str(core_src() / 'varint.c'),
            str(core_src() / 'dispatch.c'),
        ],
        extra=(
            '-DR2S_WITH_CODEC',
            f'-DR2S_MAX_FRAME={frame}',
            f'-DR2S_MAX_NEST={nest}',
        ),
    )
    run = subprocess.run([str(root / 'sketch')], capture_output=True, text=True)

    assert run.returncode == 0, run.stdout + run.stderr
    assert 'bundle-host-c-ok' in run.stdout


def frame_limit(out_files):
    match = re.search(
        r'^#define R2S_MAX_FRAME ([0-9]+)u$', out_files['src/r2s_bundled.h'], re.MULTILINE
    )
    assert match is not None
    return match.group(1)


def nest_limit(out_files):
    match = re.search(
        r'^#define R2S_MAX_NEST ([0-9]+)u$', out_files['src/r2s_bundled.h'], re.MULTILINE
    )
    assert match is not None
    return match.group(1)


def compile_case(root, body):
    (root / 'case.c').write_text(body, encoding='utf-8')

    return subprocess.run(
        [
            'cc',
            '-std=c99',
            '-fsyntax-only',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            str(root / 'case.c'),
        ],
        capture_output=True,
        text=True,
    )


def compile_case_cxx(root, body):
    (root / 'case.cpp').write_text(body, encoding='utf-8')

    return subprocess.run(
        [
            'g++',
            '-std=c++11',
            '-fsyntax-only',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            str(root / 'case.cpp'),
        ],
        capture_output=True,
        text=True,
    )


def case_with_rows(rows):
    """One topic list, as a sketch writes it: the header brings the message types."""
    return '#define R2S_TOPICS(X) ' + rows + '\n#include "ros2serial.h"\n'


def test_an_unknown_type_in_the_list_fails_naming_it(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = case_with_rows('X(Subscription, foo_msgs::msg::Bar, x, "x")')

    compiled = compile_case_cxx(root, body)

    assert compiled.returncode != 0
    assert 'foo_msgs' in compiled.stderr
    assert 'Bar' in compiled.stderr


def test_a_missing_list_fails_naming_it(tmp_path):
    root = sketch_dir(tmp_path, files())

    compiled = compile_case(root, '#include "ros2serial.h"\n')

    assert compiled.returncode != 0
    assert 'R2S_TOPICS' in compiled.stderr
    assert 'pkg__msg__Type' in compiled.stderr


def test_a_c_list_with_cxx_rows_names_the_c_spelling(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = '#define R2S_TOPICS(X) X(Publisher, std_msgs::msg::Float32, battery_pub, "battery")\n'
    body += '#include "ros2serial.h"\n'

    compiled = compile_case(root, body)

    assert compiled.returncode != 0
    assert 'pkg__msg__Type' in compiled.stderr


def test_a_cxx_list_with_underscore_rows_names_the_cxx_spelling(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = '#define R2S_TOPICS(X) X(Publisher, std_msgs__msg__Float32, battery_pub, "battery")\n'
    body += '#include "ros2serial.h"\n'

    compiled = compile_case_cxx(root, body)

    assert compiled.returncode != 0
    assert 'double_colon' in compiled.stderr


def test_an_unknown_c_type_in_the_list_fails_naming_it(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = '#define R2S_TOPICS(X) X(Subscription, foo_msgs__msg__Bar, x, "x", on_x)\n'
    body += '#include "ros2serial.h"\n'
    body += 'void on_x(const foo_msgs__msg__Bar *msg)\n{\n    (void)msg;\n}\n'

    compiled = compile_case(root, body)

    assert compiled.returncode != 0
    assert 'R2S_CTYPE_HASH_foo_msgs__msg__Bar' in compiled.stderr


def test_an_empty_list_fails_in_cxx(tmp_path):
    root = sketch_dir(tmp_path, files())
    (root / 'case.cpp').write_text(
        '#define R2S_TOPICS(X)\n#include "ros2serial.h"\nint main()\n{\n    return 0;\n}\n',
        encoding='utf-8',
    )

    compiled = subprocess.run(
        [
            'g++',
            '-std=c++11',
            '-fsyntax-only',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            str(root / 'case.cpp'),
        ],
        capture_output=True,
        text=True,
    )

    assert compiled.returncode != 0
    assert 'a node with no topics has nothing to announce' in compiled.stderr


def test_an_unknown_direction_in_the_list_fails(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = case_with_rows('X(FOO, std_msgs::msg::Float32, x, "x")')

    compiled = compile_case_cxx(root, body)

    assert compiled.returncode != 0
    assert 'FOO' in compiled.stderr


def test_an_old_pub_row_fails_naming_the_new_shape(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = '#define R2S_TOPICS(X) X(PUB, battery, std_msgs, Float32)\n#include "ros2serial.h"\n'

    compiled = compile_case_cxx(root, body)

    assert compiled.returncode != 0
    assert 'R2S_error_rows_must_read_X_Publisher_or_X_Subscription' in compiled.stderr


def test_an_old_sub_row_fails_naming_the_new_shape(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = '#define R2S_TOPICS(X) X(SUB, cmd_vel, geometry_msgs, Twist)\n#include "ros2serial.h"\n'

    compiled = compile_case_cxx(root, body)

    assert compiled.returncode != 0
    assert 'R2S_error_rows_must_read_X_Publisher_or_X_Subscription' in compiled.stderr


def test_a_publish_only_list_compiles_cleanly(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = case_with_rows('X(Publisher, std_msgs::msg::Float32, battery_pub, "battery")')

    assert compile_strict_cxx(root, body).returncode == 0


def test_a_subscribe_only_list_compiles_cleanly(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = case_with_rows(
        'X(Subscription, geometry_msgs::msg::Twist, cmd_vel_sub, "cmd_vel", on_cmd_vel)'
    )
    body += 'void on_cmd_vel(const geometry_msgs::msg::Twist &msg)\n{\n    (void)msg;\n}\n'

    assert compile_strict_cxx(root, body).returncode == 0


CH32V_CFLAGS = (
    '-std=c99',
    '-pedantic',
    '-Wall',
    '-Wextra',
    '-Werror',
    '-Wconversion',
    '-Wshadow',
    '-Wstrict-prototypes',
    '-Wmissing-prototypes',
    '-Wundef',
)


def compile_ch32v_c(root, source):
    """Compile a C sketch on the host with the flag set ports/ch32v/build.sh uses."""
    return subprocess.run(
        [
            'cc',
            *CH32V_CFLAGS,
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            '-fsyntax-only',
            str(source),
        ],
        capture_output=True,
        text=True,
    )


def test_the_c_expansion_compiles_under_the_ch32v_flags(tmp_path):
    root = sketch_dir(tmp_path, files())
    body = C_SKETCH_TOPICS + '#include "ros2serial.h"\n'
    body += (
        'void on_cmd_vel(const geometry_msgs__msg__Twist *msg)\n{\n    (void)msg;\n}\n'
        'void on_joints(const sensor_msgs__msg__JointState *msg)\n{\n    (void)msg;\n}\n'
    )
    (root / 'case.c').write_text(body, encoding='utf-8')

    compiled = compile_ch32v_c(root, root / 'case.c')

    assert compiled.returncode == 0, compiled.stderr


def test_a_scalar_only_bundle_compiles_under_the_ch32v_flags(tmp_path, monkeypatch):
    """A type set without sequences gets `NULL` from the sketch header itself."""
    monkeypatch.setattr(
        bundle, 'BUNDLED_TYPES', ('std_msgs/msg/Float32', 'geometry_msgs/msg/Twist')
    )
    monkeypatch.setattr(bundle, 'BUNDLED_ACTIONS', ())
    monkeypatch.setattr(bundle, 'ACTION_NESTED_HEADERS', ())
    monkeypatch.setattr(bundle, 'BUNDLE_BOUNDS', {})
    root = sketch_dir(tmp_path, bundle.bundle())
    body = (
        '#define R2S_TOPICS(X) \\\n'
        '    X(Publisher, std_msgs__msg__Float32, battery_pub, "battery")\n'
        '#include "ros2serial.h"\n'
    )
    (root / 'case.c').write_text(body, encoding='utf-8')

    compiled = compile_ch32v_c(root, root / 'case.c')

    assert compiled.returncode == 0, compiled.stderr


def compile_strict_cxx(root, body):
    """Write a list that compiles warning-free: what a `-Werror` sketch build needs."""
    (root / 'case.cpp').write_text(body, encoding='utf-8')

    return subprocess.run(
        [
            'g++',
            '-std=c++11',
            '-pedantic',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-Wconversion',
            '-Wshadow',
            '-Wundef',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            '-c',
            str(root / 'case.cpp'),
            '-o',
            str(root / 'case.o'),
        ],
        capture_output=True,
        text=True,
    )


def test_a_bundled_type_without_entries_keeps_its_table_defined(tmp_path, monkeypatch):
    """A type with no fields still emits its table: one unread byte stands in for the entries."""
    root = tmp_path / 'messages'
    write_message(root, 'test_msgs/msg/Empty', '')
    repository = msgs.MessageRepository(msg_paths=[root])
    resolved = bounds.resolve(repository, ['test_msgs/msg/Empty'])
    table = descriptors.build(resolved, ['test_msgs/msg/Empty'])
    monkeypatch.setattr(bundle, 'BUNDLED_TYPES', ('test_msgs/msg/Empty',))
    library = bundle.Library(
        types=('test_msgs/msg/Empty',),
        bounds={},
        distro='jazzy',
        resolved=resolved,
        repository=repository,
        origin='bundle',
        name='ros2serial',
        digest=bundle._bundled_digest('jazzy'),
        sentence='ros2serial firmware library with bundled common types',
    )
    text = bundle._bundled_c(library, {'test_msgs/msg/Empty': table})

    assert (
        'const uint8_t R2S_FLASH r2s_bundled_entries_test_msgs_msg_Empty[1] = {0x00};'
        in text.splitlines()
    )


def test_a_long_comma_list_rides_on_its_own_line():
    """A comma list past the limit keeps one line: the head carries the backslash."""
    value = ', '.join(f'a{i}' for i in range(30))

    assert bundle._wrapped_define('#define R2S_X', value) == [
        '#define R2S_X \\',
        f'  {value}',
    ]
    assert bundle._wrapped_define('#define R2S_X', 'a, b') == ['#define R2S_X a, b']


def test_a_cxx_sketch_links_against_the_c_library(tmp_path):
    """A C++ sketch resolves the tables and dispatch with C linkage, as the Arduino build does."""
    root = sketch_dir(tmp_path, files())
    (root / 'case.cpp').write_text(
        '#define R2S_NODE_NAME "test_cpp"\n'
        + '#define R2S_TOPICS(X) X(Subscription, geometry_msgs::msg::Twist, '
        + 'cmd_vel_sub, "cmd_vel", on_cmd_vel)\n'
        + '#include "ros2serial.h"\n'
        + 'void on_cmd_vel(const geometry_msgs::msg::Twist &msg)\n'
        + '{\n'
        + '    (void)msg;\n'
        + '}\n'
        + 'int main()\n'
        + '{\n'
        + '    return 0;\n'
        + '}\n',
        encoding='utf-8',
    )

    compiled = subprocess.run(
        [
            'g++',
            '-std=c++11',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-I',
            str(root),
            '-I',
            str(root / 'src'),
            '-I',
            str(core_include()),
            '-c',
            str(root / 'case.cpp'),
            '-o',
            str(root / 'case.o'),
        ],
        capture_output=True,
        text=True,
    )

    assert compiled.returncode == 0, compiled.stderr

    (root / 'stubs.c').write_text(STUBS, encoding='utf-8')
    objects = [root / 'case.o']
    objects += [
        compile_unit(root, str(root / name))
        for name in (
            'stubs.c',
            'src/r2s_bundled.c',
            str(core_src() / 'codec.c'),
            str(core_src() / 'float.c'),
            str(core_src() / 'varint.c'),
            str(core_src() / 'dispatch.c'),
        )
    ]
    linked = subprocess.run(
        ['g++', *[str(obj) for obj in objects], '-o', str(root / 'case')],
        capture_output=True,
        text=True,
    )

    assert linked.returncode == 0, linked.stderr


ACTION_PARTS = (
    'tf2_msgs/action/LookupTransform_Goal',
    'tf2_msgs/action/LookupTransform_Result',
    'tf2_msgs/action/LookupTransform_Feedback',
)


def test_the_bundle_ships_the_lookup_transform_action_header():
    header = files()['src/tf2_msgs/action/lookup_transform.hpp']

    assert 'struct LookupTransform_Goal\n{' in header
    assert 'struct LookupTransform_Result\n{' in header
    assert 'struct LookupTransform_Feedback\n{' in header
    assert 'struct msg_traits<tf2_msgs::action::LookupTransform_Goal>' in header


def test_the_action_header_tables_match_the_bundle_tables():
    header = files()['src/tf2_msgs/action/lookup_transform.hpp']
    bundled_h = files()['src/r2s_bundled.h']
    bundled_c = files()['src/r2s_bundled.c']
    repository = msgs.MessageRepository(distro='jazzy')
    resolved = bounds.resolve(
        repository,
        [*bundle.BUNDLED_TYPES, *bundle.ACTION_NESTED_HEADERS],
        bounds=dict(bundle.BUNDLE_BOUNDS),
    )
    table = descriptors.build(resolved, list(ACTION_PARTS))

    for part in ACTION_PARTS:
        suffix = cpp.suffix(part)
        index = table.index_of[part]
        assert f'extern const r2s_codec_table_t r2s_bundled_table_{suffix};' in header
        assert f'return {index}u;' in header
        assert f'#define R2S_BUNDLED_INDEX_{suffix} {index}u' in bundled_h
        assert f'const uint8_t R2S_FLASH r2s_bundled_records_{suffix}[] = {{' in bundled_c
        assert f'const uint8_t R2S_FLASH r2s_bundled_entries_{suffix}[] = {{' in bundled_c


def test_the_bundle_ships_the_action_nested_headers():
    header = files()['src/tf2_msgs/action/lookup_transform.hpp']

    for path in (
        'src/builtin_interfaces/msg/duration.hpp',
        'src/tf2_msgs/msg/tf2_error.hpp',
        'src/tf2_msgs/action/lookup_transform.hpp',
    ):
        assert path in files(), path
        if path != 'src/tf2_msgs/action/lookup_transform.hpp':
            assert f'#include "{path.removeprefix("src/")}"' in header, path


def test_every_action_include_resolves_to_a_shipped_file():
    header = files()['src/tf2_msgs/action/lookup_transform.hpp']

    for include in re.findall(r'#include "(.*\.hpp)"', header):
        if include.startswith('r2s/'):
            continue
        assert f'src/{include}' in files(), include


def test_the_bundle_ships_every_frozen_action_nested_header():
    root = require_checkout('cpp')
    for type_name in bundle.ACTION_NESTED_HEADERS:
        path = f'src/{cpp.message_path(type_name)}'
        assert path in files(), path
        frozen = root / 'include' / Path(path).relative_to('src')
        assert files()[path] == frozen.read_text(encoding='utf-8'), path


def write_action(root: Path, type_name: str, text: str) -> Path:
    """Write `text` as the action definition of `type_name` under a message root."""
    package, _, name = type_name.partition('/action/')
    path = root / package / 'action' / f'{name}.action'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    return path


def test_a_message_and_an_action_part_keep_distinct_c_names(tmp_path):
    root = tmp_path / 'messages'
    write_message(root, 'demo_msgs/msg/X_Goal', 'int32 goal_count\n')
    write_action(
        root,
        'demo_msgs/action/X',
        'int32 order\n---\nint32 outcome\n---\nint32 progress\n',
    )
    library = typelib.plan(
        [typelib.Entry('demo_msgs/msg/X_Goal'), typelib.Entry('demo_msgs/action/X')],
        msg_paths=[str(root)],
    )

    cnames = [bundle._cname(name) for name in sorted(library.resolved)]
    suffixes = [cpp.suffix(name) for name in sorted(library.resolved)]
    structs = [emit._c_name(name) for name in sorted(library.resolved)]

    assert len(set(cnames)) == len(cnames), cnames
    assert len(set(suffixes)) == len(suffixes), suffixes
    assert len(set(structs)) == len(structs), structs


def test_a_bundled_header_with_a_missing_guard_marker_is_an_error(monkeypatch):
    monkeypatch.setattr(bundle.emit, 'emit_types', lambda _resolved, _max_nest: 'int x;\n')

    with pytest.raises(bundle.MessageError) as caught:
        bundle._bundled_h(SimpleNamespace(resolved={}), {}, 0)

    assert str(caught.value) == (
        'src/r2s_bundled.h: the guard splice found 0 R2S_GENERATED_H markers, expected 2;'
        ' regenerate the sources'
    )


def test_a_bundled_header_without_the_banner_is_an_error(monkeypatch):
    monkeypatch.setattr(
        bundle.emit,
        'emit_types',
        lambda _resolved, _max_nest: 'R2S_GENERATED_H\nint x;\nR2S_GENERATED_H\n#endif\n',
    )

    with pytest.raises(bundle.MessageError) as caught:
        bundle._bundled_h(SimpleNamespace(resolved={}), {}, 0)

    assert str(caught.value) == (
        'src/r2s_bundled.h: the banner splice missed the first line of the emitted types;'
        ' regenerate the sources'
    )


def test_a_bundled_header_without_the_closing_is_an_error(monkeypatch):
    monkeypatch.setattr(
        bundle.emit,
        'emit_types',
        lambda _resolved, _max_nest: (
            '/* Generated by r2s-gen 0 from x; do not edit. */\n'
            '#define R2S_GENERATED_H\n'
            'R2S_GENERATED_H\n'
        ),
    )
    library = SimpleNamespace(
        kind='bundle',
        origin='o',
        distro='jazzy',
        types=[],
        services=[],
        actions=[],
        resolved={},
        frame_checks=False,
        digest='deadbeef',
        sources={},
    )

    with pytest.raises(bundle.MessageError) as caught:
        bundle._bundled_h(library, {}, 0)

    assert str(caught.value) == (
        "src/r2s_bundled.h: the emitted types do not end with the '#endif' closing;"
        ' regenerate the sources'
    )


def test_bundled_publish_reports_an_unregistered_index_as_not_registered():
    published = []
    for name, text in files().items():
        for match in re.finditer(r'static .*?r2s_publish_one\(', text):
            end = text.find('\n}\n', match.start())
            assert end != -1, name
            published.append((name, text[match.start() : end]))

    assert published
    for name, body in published:
        assert 'if (index == 0xFFu ||' not in body.replace(' \\\n', ''), name
        assert 'return R2S_ERR_NOT_REGISTERED;' in body, name
        assert 'return R2S_ERR_TOPIC_REJECTED;' in body, name
