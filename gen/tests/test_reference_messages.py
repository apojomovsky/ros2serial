# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The reference message codec.

The message vectors, every bundled type, and the rules it enforces.
"""

import random
import struct

import pytest
from r2s_gen import msgs
from r2s_gen.reference import messages
from r2s_gen.reference.errors import Rejected
from support import SEED
from support import accept_vectors
from support import definitions_repository
from support import h
from support import matches
from support import random_message
from support import reject_vectors
from support import write_message

BUNDLED = (
    'builtin_interfaces/msg/Duration',
    'builtin_interfaces/msg/Time',
    'geometry_msgs/msg/Point',
    'geometry_msgs/msg/Pose',
    'geometry_msgs/msg/PoseStamped',
    'geometry_msgs/msg/Quaternion',
    'geometry_msgs/msg/Transform',
    'geometry_msgs/msg/TransformStamped',
    'geometry_msgs/msg/Twist',
    'geometry_msgs/msg/Vector3',
    'rcl_interfaces/msg/ListParametersResult',
    'sensor_msgs/msg/BatteryState',
    'sensor_msgs/msg/Imu',
    'sensor_msgs/msg/JointState',
    'sensor_msgs/msg/Range',
    'sensor_msgs/msg/Temperature',
    'std_msgs/msg/Bool',
    'std_msgs/msg/ColorRGBA',
    'std_msgs/msg/Empty',
    'std_msgs/msg/Float32',
    'std_msgs/msg/Float64',
    'std_msgs/msg/Header',
    'std_msgs/msg/Int16',
    'std_msgs/msg/Int32',
    'std_msgs/msg/Int64',
    'std_msgs/msg/Int8',
    'std_msgs/msg/String',
    'std_msgs/msg/UInt16',
    'std_msgs/msg/UInt32',
    'std_msgs/msg/UInt64',
    'std_msgs/msg/UInt8',
    'tf2_msgs/msg/TF2Error',
    'tf2_msgs/msg/TFMessage',
)
DISTROS = ('jazzy', 'lyrical', 'rolling')


def repository() -> msgs.MessageRepository:
    return msgs.MessageRepository()


def repository_for(tmp_path, vector) -> msgs.MessageRepository:
    if vector.get('definitions'):
        return definitions_repository(tmp_path, vector['definitions'])
    return repository()


def demo(tmp_path, type_name: str, text: str) -> msgs.MessageRepository:
    write_message(tmp_path / 'messages', type_name, text)
    return msgs.MessageRepository(msg_paths=[tmp_path / 'messages'])


def deep_chain(tmp_path, depth: int = 1000) -> msgs.MessageRepository:
    """A repository holding a chain of `depth` nested message types."""
    root = tmp_path / 'messages'
    for index in range(depth):
        text = f'demo_msgs/msg/Chain{index + 1} child\n' if index < depth - 1 else 'uint8 value\n'
        write_message(root, f'demo_msgs/msg/Chain{index}', text)
    return msgs.MessageRepository(msg_paths=[root])


def deep_values(depth: int = 1000) -> dict:
    """A message value nesting `depth` levels deep through the `child` field."""
    top: dict = {}
    current = top
    for _ in range(depth - 1):
        nested: dict = {}
        current['child'] = nested
        current = nested
    current['value'] = 1
    return top


def test_encoding_a_thousand_deep_chain_names_the_nesting(tmp_path):
    repo = deep_chain(tmp_path)

    with pytest.raises(msgs.MessageError) as caught:
        messages.encode(repo, 'demo_msgs/msg/Chain0', deep_values())

    assert 'nest' in str(caught.value)


def test_decoding_a_thousand_deep_chain_names_the_nesting(tmp_path):
    repo = deep_chain(tmp_path)

    with pytest.raises(msgs.MessageError) as caught:
        messages.decode(repo, 'demo_msgs/msg/Chain0', b'\x01')

    assert 'nest' in str(caught.value)


# covers: ENC-3, ENC-4
@pytest.mark.parametrize('vector', accept_vectors())
def test_the_reference_makes_every_message_vector(vector, tmp_path):
    repo = repository_for(tmp_path, vector)
    narrow = vector['profile']['narrow_float64']
    payload = messages.encode(repo, vector['type'], vector['message'], narrow=narrow)
    assert payload.hex(' ') == vector['payload']


# covers: ENC-11
@pytest.mark.parametrize('vector', accept_vectors())
def test_the_reference_reads_every_message_vector(vector, tmp_path):
    repo = repository_for(tmp_path, vector)
    narrow = vector['profile']['narrow_float64']
    decoded = messages.decode(repo, vector['type'], h(vector['payload']), narrow=narrow)
    assert matches(repo, vector['type'], vector['message'], decoded, narrow=narrow), decoded


def bundled(root) -> set:
    return {f'{path.parent.parent.name}/msg/{path.stem}' for path in root.glob('*/msg/*.msg')}


def test_the_round_trip_covers_every_bundled_type():
    for distro in DISTROS:
        assert bundled(msgs.SNAPSHOTS / distro) == set(BUNDLED), distro


# covers: ENC-1, ENC-2, ENC-5, ENC-7, ENC-8, ENC-9, GEN-1
@pytest.mark.parametrize('narrow', [False, True])
@pytest.mark.parametrize('distro', DISTROS)
@pytest.mark.parametrize('type_name', BUNDLED)
def test_every_bundled_type_round_trips(distro, type_name, narrow):
    repo = msgs.MessageRepository(distro=distro)
    rng = random.Random(f'{SEED}-{distro}-{type_name}-{narrow}')
    for _ in range(4):
        message = random_message(repo, type_name, rng)

        payload = messages.encode(repo, type_name, message, narrow=narrow)
        decoded = messages.decode(repo, type_name, payload, narrow=narrow)

        assert matches(repo, type_name, message, decoded, narrow=narrow), (message, decoded)
        # A signalling NaN quiets on its way through binary64, so the wire
        # settles one pass later rather than on the first.
        settled = messages.encode(repo, type_name, decoded, narrow=narrow)
        resettled = messages.decode(repo, type_name, settled, narrow=narrow)
        assert messages.encode(repo, type_name, resettled, narrow=narrow) == settled, (
            message,
            decoded,
            settled,
        )


# covers: GEN-1, ENC-2
def test_integers_travel_little_endian_in_twos_complement(tmp_path):
    repo = demo(
        tmp_path, 'demo_msgs/msg/Integers', 'int8 a\nint16 b\nint32 c\nint64 d\nuint64 e\nuint16 f'
    )
    message = {'a': -1, 'b': 0x1234, 'c': -0x12345678, 'd': -2, 'e': 2**64 - 1, 'f': 0xBEEF}

    payload = messages.encode(repo, 'demo_msgs/msg/Integers', message)

    assert (
        payload.hex(' ')
        == 'ff 34 12 88 a9 cb ed fe ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ef be'
    )
    assert messages.decode(repo, 'demo_msgs/msg/Integers', payload) == message


# covers: ENC-5
def test_a_bool_travels_as_one_byte(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Flags', 'bool set\nbool clear')

    payload = messages.encode(repo, 'demo_msgs/msg/Flags', {'set': True, 'clear': False})

    assert payload.hex(' ') == '01 00'
    assert messages.decode(repo, 'demo_msgs/msg/Flags', payload) == {'set': True, 'clear': False}


# covers: ENC-6
def test_a_decoder_drops_a_bool_byte_that_is_neither_zero_nor_one(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Flags', 'bool set')

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Flags', b'\x02')

    assert caught.value.rule == 'ENC-6'


# covers: ENC-7
def test_a_string_is_a_varint_length_and_its_bytes_with_no_terminator(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Text', 'string text')

    assert (
        messages.encode(repo, 'demo_msgs/msg/Text', {'text': 'hello'}).hex(' ')
        == '05 68 65 6c 6c 6f'
    )
    assert messages.encode(repo, 'demo_msgs/msg/Text', {'text': ''}) == b'\x00'


# covers: ENC-7
def test_a_string_passes_its_bytes_through_whatever_their_encoding(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Text', 'string text')

    payload = messages.encode(repo, 'demo_msgs/msg/Text', {'text': b'\xff\xfe'})

    assert payload.hex(' ') == '02 ff fe'
    assert messages.decode(repo, 'demo_msgs/msg/Text', payload)['text'] == b'\xff\xfe'


# covers: ENC-14
def test_a_string_holds_no_zero_byte(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Text', 'string text')

    with pytest.raises(Rejected) as caught:
        messages.encode(repo, 'demo_msgs/msg/Text', {'text': 'a\x00b'})
    assert caught.value.rule == 'ENC-14'

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Text', h('03 61 00 62'))
    assert caught.value.rule == 'ENC-14'


# covers: ENC-8
def test_a_fixed_array_is_its_elements_and_no_length(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Triple', 'int8[3] three')

    payload = messages.encode(repo, 'demo_msgs/msg/Triple', {'three': [1, 2, 3]})

    assert payload.hex(' ') == '01 02 03'
    assert messages.decode(repo, 'demo_msgs/msg/Triple', payload) == {'three': [1, 2, 3]}

    with pytest.raises(ValueError, match='3 elements'):
        messages.encode(repo, 'demo_msgs/msg/Triple', {'three': [1, 2]})


# covers: ENC-9
def test_a_sequence_is_a_varint_count_and_its_elements(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Items', 'uint8[] items')

    assert messages.encode(repo, 'demo_msgs/msg/Items', {'items': []}) == b'\x00'
    counted = messages.encode(repo, 'demo_msgs/msg/Items', {'items': [7] * 130})
    assert counted[:2] == h('82 01')
    assert messages.decode(repo, 'demo_msgs/msg/Items', counted) == {'items': [7] * 130}


# covers: ENC-13
def test_the_same_message_encodes_identically_under_different_bounds(tmp_path):
    tight = demo(tmp_path / 'tight', 'demo_msgs/msg/Entry', 'string<=4 name\nint16[<=4] values')
    loose = demo(tmp_path / 'loose', 'demo_msgs/msg/Entry', 'string<=16 name\nint16[<=16] values')
    message = {'name': 'ab', 'values': [1, 2, 3]}

    assert messages.encode(tight, 'demo_msgs/msg/Entry', message) == h(
        '02 61 62 03 01 00 02 00 03 00'
    )
    assert messages.encode(loose, 'demo_msgs/msg/Entry', message) == messages.encode(
        tight, 'demo_msgs/msg/Entry', message
    )


# covers: ENC-10
def test_the_narrow_flag_changes_float64_fields_and_no_other(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Mixed', 'float32 single\nfloat64 wide')
    message = {'single': 0.5, 'wide': 0.5}

    wide = messages.encode(repo, 'demo_msgs/msg/Mixed', message)
    narrow = messages.encode(repo, 'demo_msgs/msg/Mixed', message, narrow=True)

    assert wide[:4] == narrow[:4] == h('00 00 00 3f')
    assert wide[4:] == h('00 00 00 00 00 00 e0 3f')
    assert narrow[4:] == h('00 00 00 3f')


# covers: ENC-11
def test_a_narrow_float64_decodes_to_the_binary32_widened_exactly(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Mixed', 'float64 wide')
    narrow = messages.encode(repo, 'demo_msgs/msg/Mixed', {'wide': 0.1}, narrow=True)

    assert narrow.hex(' ') == 'cd cc cc 3d'
    assert (
        messages.decode(repo, 'demo_msgs/msg/Mixed', narrow, narrow=True)['wide']
        == struct.unpack('<f', h('cd cc cc 3d'))[0]
    )


# covers: ENC-17
def test_a_payload_that_ends_before_its_last_field_is_dropped(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Pair', 'bool first\nuint16 second')

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Pair', b'\x01\x02')
    assert caught.value.rule == 'ENC-17'


# covers: ENC-18
def test_a_payload_with_bytes_after_its_last_field_is_dropped(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Flags', 'bool set')

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Flags', b'\x01\x00')
    assert caught.value.rule == 'ENC-18'


# covers: VAR-3, VAR-4
def test_a_length_that_breaks_a_varint_rule_names_it(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Text', 'string text')

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Text', b'')
    assert caught.value.rule == 'VAR-3'

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Text', h('80 00'))
    assert caught.value.rule == 'VAR-4'


# covers: ENC-19
def test_a_wide_type_has_no_wire_encoding(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Wide', 'wstring text')

    with pytest.raises(Rejected) as caught:
        messages.encode(repo, 'demo_msgs/msg/Wide', {'text': 'wide'})
    assert caught.value.rule == 'ENC-19'

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Wide', b'')
    assert caught.value.rule == 'ENC-19'


def test_a_value_the_field_cannot_hold_is_an_error_naming_the_field(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Small', 'uint8 value')

    with pytest.raises(ValueError, match='demo_msgs/msg/Small.value: 256'):
        messages.encode(repo, 'demo_msgs/msg/Small', {'value': 256})

    with pytest.raises(ValueError, match='demo_msgs/msg/Small.value: no value'):
        messages.encode(repo, 'demo_msgs/msg/Small', {})


def test_an_unknown_field_is_an_error_naming_the_key(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Small', 'uint8 value')

    with pytest.raises(ValueError, match=r'demo_msgs/msg/Small\.dat: unknown field'):
        messages.encode(repo, 'demo_msgs/msg/Small', {'value': 7, 'dat': 9})


def test_an_unknown_nested_field_is_an_error_naming_the_key(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Outer', 'demo_msgs/msg/Small small')
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Small', 'uint8 value')
    repo = msgs.MessageRepository(msg_paths=[tmp_path / 'messages'])

    with pytest.raises(
        ValueError, match=r'demo_msgs/msg/Outer\.small\.demo_msgs/msg/Small\.dat: unknown field'
    ):
        messages.encode(repo, 'demo_msgs/msg/Outer', {'small': {'value': 7, 'dat': 9}})


def test_a_number_too_large_for_binary_floating_point_is_a_value_error(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Floats', 'float32 single\nfloat64 wide')

    with pytest.raises(ValueError, match='demo_msgs/msg/Floats.single'):
        messages.encode(repo, 'demo_msgs/msg/Floats', {'single': 1e300, 'wide': 0.0})

    with pytest.raises(ValueError, match='demo_msgs/msg/Floats.wide'):
        messages.encode(repo, 'demo_msgs/msg/Floats', {'single': 0.0, 'wide': 10**400})


def test_an_array_element_error_names_its_position(tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Small', 'uint8 value')
    repo = demo(
        tmp_path, 'demo_msgs/msg/Holding', 'demo_msgs/msg/Small[] items\nfloat32[] readings'
    )

    with pytest.raises(ValueError, match=r'demo_msgs/msg/Holding\.items\[1\].*expected a mapping'):
        messages.encode(
            repo, 'demo_msgs/msg/Holding', {'items': [{'value': 1}, 'oops'], 'readings': []}
        )

    with pytest.raises(
        ValueError, match=r'demo_msgs/msg/Holding\.readings\[0\].*does not fit binary32'
    ):
        messages.encode(repo, 'demo_msgs/msg/Holding', {'items': [], 'readings': [1e300]})


def test_an_error_inside_an_array_element_names_the_whole_path(tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Small', 'uint8 value')
    repo = demo(
        tmp_path, 'demo_msgs/msg/Holding', 'demo_msgs/msg/Small[] items\nfloat32[] readings'
    )

    with pytest.raises(
        ValueError, match=r'demo_msgs/msg/Holding\.items\[1\]\.demo_msgs/msg/Small\.value'
    ):
        messages.encode(
            repo,
            'demo_msgs/msg/Holding',
            {'items': [{'value': 1}, {'value': 256}], 'readings': []},
        )


def test_a_decode_error_inside_an_array_names_its_position(tmp_path):
    repo = demo(tmp_path, 'demo_msgs/msg/Strings', 'string[] names')

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, 'demo_msgs/msg/Strings', b'\x02\x02ok\x03a\x00b')

    assert caught.value.rule == 'ENC-14'
    assert 'demo_msgs/msg/Strings.names[1]' in str(caught.value)


# covers: ENC-6, ENC-14, ENC-17, ENC-18
@pytest.mark.parametrize('vector', reject_vectors())
def test_the_reference_rejects_every_reject_vector(tmp_path, vector):
    if vector['rejects'] == 'ENC-16':
        pytest.skip('over-bound payloads still decode on the host; covered below')
    repo = definitions_repository(tmp_path, vector.get('definitions') or {})
    narrow = vector['profile']['narrow_float64']

    with pytest.raises(Rejected) as caught:
        messages.decode(repo, vector['type'], h(vector['payload']), narrow=narrow)

    assert caught.value.rule == vector['rejects']


# covers: ENC-16
@pytest.mark.parametrize('vector', reject_vectors('ENC-16'))
def test_an_over_bound_payload_decodes_on_the_host_but_exceeds_its_bound(tmp_path, vector):
    repo = definitions_repository(tmp_path, vector.get('definitions') or {})
    narrow = vector['profile']['narrow_float64']

    assert messages.decode(repo, vector['type'], h(vector['payload']), narrow=narrow) == {
        'items': [1, 2, 3, 4, 5]
    }
