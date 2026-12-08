# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The `vectors` subcommand: payload hex from the reference codec, reproducing the hand vectors."""

import re
import sys

import pytest
import yaml
from r2s_gen import cli
from r2s_gen.msgs import MAX_DEPTH
from support import vector_files
from support import write_definitions
from support import write_message

HEX = re.compile(r'^$|^[0-9a-f]{2}( [0-9a-f]{2})*$')


@pytest.fixture(autouse=True)
def _hermetic_ros_env(monkeypatch):
    monkeypatch.delenv('AMENT_PREFIX_PATH', raising=False)
    monkeypatch.delenv('ROS_DISTRO', raising=False)


def run(capsys, *argv):
    code = cli.main(['vectors', *argv])
    out, err = capsys.readouterr()
    return code, out, err


def message_text(vector) -> str:
    return yaml.safe_dump(vector['message'])


# The S4a hand vectors: the subcommand reproduces the payload of each one.
# A reject vector carries no message, so only the accept vectors run here.
@pytest.mark.parametrize('vector', vector_files('messages'))
def test_vectors_reproduces_every_hand_message_vector(capsys, tmp_path, vector):
    if 'rejects' in vector:
        pytest.skip('a reject vector carries no message to encode')
    extra = ['--narrow'] if vector['profile']['narrow_float64'] else []
    msg_path = []
    if vector.get('definitions'):
        root = write_definitions(tmp_path / 'definitions', vector['definitions'])
        msg_path = ['--msg-path', str(root)]
    code, out, err = run(
        capsys, '--type', vector['type'], '--message', message_text(vector), *extra, *msg_path
    )
    assert code == 0, err
    assert out == vector['payload'] + '\n'
    assert HEX.fullmatch(out.strip())


def test_vectors_reads_the_message_from_a_file(capsys, tmp_path):
    path = tmp_path / 'message.yaml'
    path.write_text('{data: 1.5}\n')
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', f'@{path}')
    assert code == 0, err
    assert out == '00 00 c0 3f\n'


def test_vectors_resolves_a_custom_type_through_msg_path(capsys, tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Small', 'uint8 value')
    code, out, err = run(
        capsys,
        '--type',
        'demo_msgs/msg/Small',
        '--message',
        '{value: 7}',
        '--msg-path',
        str(tmp_path / 'messages'),
    )
    assert code == 0, err
    assert out == '07\n'


def test_vectors_encodes_a_service_request_and_response(capsys, tmp_path):
    from support import write_service

    write_service(
        tmp_path / 'messages', 'demo_srvs/srv/Spin', 'int32 order\n---\nint32[<=4] sequence\n'
    )
    args = [
        '--type',
        'demo_srvs/srv/Spin_Request',
        '--message',
        '{order: 3}',
        '--msg-path',
        str(tmp_path / 'messages'),
    ]
    code, out, err = run(capsys, *args)
    assert code == 0, err
    assert out == '03 00 00 00\n'
    args = [
        '--type',
        'demo_srvs/srv/Spin_Response',
        '--message',
        '{sequence: [1, 2]}',
        '--msg-path',
        str(tmp_path / 'messages'),
    ]
    code, out, err = run(capsys, *args)
    assert code == 0, err
    assert out == '02 01 00 00 00 02 00 00 00\n'


def test_vectors_encodes_an_empty_service_request_as_zero_bytes(capsys, tmp_path):
    from support import write_service

    write_service(tmp_path / 'messages', 'demo_srvs/srv/Ping', '---\nint32 sequence\n')
    args = [
        '--type',
        'demo_srvs/srv/Ping_Request',
        '--message',
        '{}',
        '--msg-path',
        str(tmp_path / 'messages'),
    ]
    code, out, err = run(capsys, *args)
    assert code == 0, err
    # A message with no fields encodes to no bytes (spec [ENC-1]).
    assert out == '\n'


def test_narrow_encodes_float64_as_binary32(capsys, tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Wide', 'float64 wide')
    args = [
        '--type',
        'demo_msgs/msg/Wide',
        '--message',
        '{wide: 0.1}',
        '--msg-path',
        str(tmp_path / 'messages'),
    ]
    code, out, err = run(capsys, *args)
    assert code == 0, err
    assert out == '9a 99 99 99 99 99 b9 3f\n'
    code, out, err = run(capsys, *args, '--narrow')
    assert code == 0, err
    assert out == 'cd cc cc 3d\n'


def test_an_unknown_type_names_itself_and_suggests_msg_path(capsys):
    code, out, err = run(capsys, '--type', 'demo_msgs/msg/Foo', '--message', '{value: 1}')
    assert code == 1
    assert out == ''
    assert err == (
        'r2s-gen: error: demo_msgs/msg/Foo: no message definition found; '
        'add its package to --msg-path or check the type name\n'
    )


def test_a_file_msg_path_is_an_error(capsys, tmp_path):
    package = tmp_path / 'package.msg'
    package.write_text('int32 value\n')
    code, out, err = run(
        capsys,
        '--type',
        'std_msgs/msg/Float32',
        '--message',
        '{data: 1.5}',
        '--msg-path',
        str(package),
    )
    assert code == 1
    assert out == ''
    assert err == (
        f"r2s-gen: error: --msg-path: '{package}' is not a directory; "
        'pass a directory holding message packages\n'
    )


def test_a_type_without_a_package_names_the_expected_shapes(capsys):
    code, out, err = run(capsys, '--type', 'Float32', '--message', '{data: 1.5}')
    assert code == 1
    assert out == ''
    assert err == (
        "r2s-gen: error: Float32: expected a type as 'package/Type', 'package/msg/Type', "
        "'package/srv/Type' or 'package/action/Type'; check the type name\n"
    )


def test_an_invalid_yaml_message_says_so_and_how_to_fix_it(capsys):
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '{data: [unclosed')
    assert code == 1
    assert out == ''
    assert err == (
        'r2s-gen: error: --message: not valid YAML; '
        'write the message as a YAML mapping, or @path to read it from a file\n'
    )


def test_a_non_mapping_message_names_the_expected_shape(capsys):
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '1.5')
    assert code == 1
    assert out == ''
    assert err == (
        'r2s-gen: error: --message: expected a mapping of field names to values; '
        'write the message as a YAML mapping, or @path to read it from a file\n'
    )


def test_a_missing_field_names_the_field(capsys):
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '{}')
    assert code == 1
    assert out == ''
    assert err == 'r2s-gen: error: std_msgs/msg/Float32.data: no value\n'


def test_an_unknown_field_names_the_key(capsys):
    code, out, err = run(
        capsys, '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5, dat: 9}'
    )
    assert code == 1
    assert out == ''
    assert err == 'r2s-gen: error: std_msgs/msg/Float32.dat: unknown field\n'


def test_a_value_the_field_cannot_hold_names_the_field(capsys, tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Small', 'uint8 value')
    code, out, err = run(
        capsys,
        '--type',
        'demo_msgs/msg/Small',
        '--message',
        '{value: 256}',
        '--msg-path',
        str(tmp_path / 'messages'),
    )
    assert code == 1
    assert out == ''
    assert err == 'r2s-gen: error: demo_msgs/msg/Small.value: 256 does not fit 8 bits\n'


def test_a_missing_message_file_names_the_path(capsys, tmp_path):
    missing = tmp_path / 'missing.yaml'
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', f'@{missing}')
    assert code == 1
    assert out == ''
    assert err == (
        f'r2s-gen: error: {missing}: cannot read the message file '
        f"([Errno 2] No such file or directory: '{missing}'); check the path\n"
    )


def _write_raw_definition(root, kind, type_name, data):
    """Write `data` bytes as the definition file of `type_name`, returning its path."""
    package, _, name = type_name.partition(f'/{kind}/')
    path = root / package / kind / f'{name}.{kind}'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


@pytest.mark.parametrize(
    ('kind', 'file_name', 'type_name'),
    [
        ('msg', 'demo_msgs/msg/Note', 'demo_msgs/msg/Note'),
        ('srv', 'demo_srvs/srv/Spin', 'demo_srvs/srv/Spin_Request'),
        ('action', 'demo_actions/action/Spin', 'demo_actions/action/Spin_Goal'),
    ],
)
def test_a_non_utf8_definition_reports_one_line(capsys, tmp_path, kind, file_name, type_name):
    path = _write_raw_definition(
        tmp_path / 'messages', kind, file_name, b'\xff\xfe not utf-8 \x00\n'
    )
    code, out, err = run(
        capsys,
        '--type',
        type_name,
        '--message',
        '{}',
        '--msg-path',
        str(tmp_path / 'messages'),
    )
    assert code == 1
    assert out == ''
    assert err.count('\n') == 1
    assert 'Traceback' not in err
    assert str(path) in err
    assert 'UTF-8' in err


def test_without_pyyaml_names_the_missing_dependency(capsys, monkeypatch):
    monkeypatch.setitem(sys.modules, 'yaml', None)
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5}')
    assert code == 1
    assert out == ''
    assert err == 'r2s-gen: error: vectors needs PyYAML; install it with pip install pyyaml\n'


def test_a_cyclic_alias_reports_the_error_without_a_traceback(capsys, tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/A', 'demo_msgs/msg/B b')
    write_message(tmp_path / 'messages', 'demo_msgs/msg/B', 'demo_msgs/msg/A a')
    code, out, err = run(
        capsys,
        '--type',
        'demo_msgs/msg/A',
        '--message',
        '&x {b: {a: *x}}',
        '--msg-path',
        str(tmp_path / 'messages'),
    )
    assert code == 1
    assert out == ''
    assert err == (
        'r2s-gen: error: demo_msgs/msg/B: '
        f'nested deeper than {MAX_DEPTH} levels; flatten the chain of nested types\n'
    )


def test_a_cyclic_alias_in_an_array_reports_the_error_without_a_traceback(capsys, tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/A', 'demo_msgs/msg/A[] kids')
    code, out, err = run(
        capsys,
        '--type',
        'demo_msgs/msg/A',
        '--message',
        '&x {kids: [*x]}',
        '--msg-path',
        str(tmp_path / 'messages'),
    )
    assert code == 1
    assert out == ''
    assert err == (
        'r2s-gen: error: demo_msgs/msg/A: '
        f'nested deeper than {MAX_DEPTH} levels; flatten the chain of nested types\n'
    )


def test_a_scalar_for_an_array_field_is_an_error(capsys, tmp_path):
    write_message(tmp_path / 'messages', 'demo_msgs/msg/Items', 'uint8[] values')
    code, out, err = run(
        capsys,
        '--type',
        'demo_msgs/msg/Items',
        '--message',
        '{values: 5}',
        '--msg-path',
        str(tmp_path / 'messages'),
    )
    assert code == 1
    assert out == ''
    assert err == "r2s-gen: error: 'int' object is not iterable\n"


def test_a_sourced_prefix_shadows_the_snapshot(capsys, tmp_path, monkeypatch):
    write_message(tmp_path / 'prefix' / 'share', 'std_msgs/msg/Float32', 'float64 data')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path / 'prefix'))
    monkeypatch.setenv('ROS_DISTRO', 'jazzy')
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5}')
    assert code == 0, err
    assert out == '00 00 00 00 00 00 f8 3f\n'
    assert err == ''


def test_a_sourced_distro_other_than_the_configured_one_warns(capsys, tmp_path, monkeypatch):
    write_message(tmp_path / 'prefix' / 'share', 'std_msgs/msg/Float32', 'float64 data')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path / 'prefix'))
    monkeypatch.setenv('ROS_DISTRO', 'lyrical')
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5}')
    assert code == 0, err
    assert out == '00 00 00 00 00 00 f8 3f\n'
    assert err == (
        "r2s-gen: warning: the sourced ROS distro is 'lyrical' but 'jazzy' is configured; "
        'search paths may resolve different definitions\n'
    )


def test_no_searched_prefix_means_no_distro_warning(capsys, monkeypatch):
    monkeypatch.setenv('ROS_DISTRO', 'rolling')
    code, out, err = run(capsys, '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5}')
    assert code == 0, err
    assert out == '00 00 c0 3f\n'
    assert err == ''
