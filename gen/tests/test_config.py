# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Config validation: every schema rule has a failing config with a golden message."""

import json
import sys
from pathlib import Path

import jsonschema
import pytest
from r2s_gen import cli
from r2s_gen import config
from r2s_gen.docs import BOUNDS_URL
from r2s_gen.msgs import MessageError

VALID = """\
node: base_controller
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
"""


@pytest.fixture(autouse=True)
def _hermetic_ros_env(monkeypatch):
    # Check builds the message repository, which warns on stderr when the
    # sourced distro differs from the config one; scrub the sourcing so the
    # golden errors below hold on every farm distro.
    monkeypatch.delenv('AMENT_PREFIX_PATH', raising=False)
    monkeypatch.delenv('ROS_DISTRO', raising=False)


def write(path, text):
    path.write_text(text, encoding='utf-8')
    return path


def load_text(tmp_path, text):
    return config.load(write(tmp_path / 'r2s.yaml', text))


def test_a_valid_config_loads_with_the_defaults_filled(tmp_path):
    loaded = load_text(tmp_path, VALID)

    assert loaded.node == 'base_controller'
    assert loaded.distro == 'jazzy'
    assert loaded.handshake == 'full'
    assert loaded.tier == 'M'
    assert loaded.features == ('time', 'log')
    assert [(topic.name, topic.type_name, topic.direction) for topic in loaded.topics] == [
        ('battery', 'std_msgs/msg/Float32', 'pub')
    ]
    assert loaded.topics[0].qos == 'best_effort'
    assert loaded.topics[0].narrow_float64 is False
    assert loaded.bounds == {}
    assert loaded.max_frame is None


def test_a_full_config_keeps_every_value(tmp_path):
    loaded = load_text(
        tmp_path,
        """\
node: base_controller
distro: lyrical
handshake: compact
tier: L
features: [time, params]
topics:
  - name: cmd_vel
    type: geometry_msgs/msg/Twist
    direction: sub
    qos: keep_latest
    narrow_float64: true
bounds:
  std_msgs/msg/Header.frame_id: 24
  sensor_msgs/msg/JointState.name: [4, 12]
limits:
  max_frame: 256
""",
    )

    assert loaded.distro == 'lyrical'
    assert loaded.handshake == 'compact'
    assert loaded.tier == 'L'
    assert loaded.features == ('time', 'params')
    assert loaded.topics[0].qos == 'keep_latest'
    assert loaded.topics[0].narrow_float64 is True
    assert loaded.bounds == {
        'std_msgs/msg/Header.frame_id': 24,
        'sensor_msgs/msg/JointState.name': [4, 12],
    }
    assert loaded.max_frame == 256


def test_the_schema_file_is_a_valid_json_schema():
    schema = json.loads(config.SCHEMA_PATH.read_text(encoding='utf-8'))
    jsonschema.validators.validator_for(schema).check_schema(schema)


def test_a_missing_file_is_an_error_naming_the_path(tmp_path):
    missing = tmp_path / 'r2s.yaml'

    with pytest.raises(MessageError) as caught:
        config.load(missing)

    assert (
        str(caught.value)
        == f"{missing}: cannot read the config ([Errno 2] No such file or directory: '"
        f"{missing}'); check the path"
    )


def test_invalid_yaml_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', '\tnode: base_controller\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f'{path}: not valid YAML; fix the indentation and quoting'


def test_a_list_root_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', '- node: base_controller\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: the config must be a mapping of keys; start the file with node: <name>'
    )


def test_a_missing_node_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'topics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f"{path}: missing required key 'node'; add node: <name>"


def test_missing_topics_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: missing required key 'topics'; add topics: with one entry per topic"
    )


def test_a_numeric_node_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: 42\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: node: expected a string; write the node name, such as node: base_controller'
    )


def test_an_invalid_node_name_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: 9lives\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: node: '9lives' is not a valid ROS node name; "
        'use letters, digits and underscores, starting with a letter'
    )


def test_an_unknown_distro_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ndistro: lunar\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: distro: 'lunar' is not a known distro; use one of: jazzy, lyrical, rolling"
    )


def test_an_unknown_handshake_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\nhandshake: shake\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f"{path}: handshake: 'shake' is not valid; use one of: full, compact"
    )


def test_an_unknown_tier_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntier: XL\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f"{path}: tier: 'XL' is not valid; use one of: S, M, L"


def test_nonlist_features_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\nfeatures: time\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f'{path}: features: expected a list; write one feature per line, '
        'such as features: [time, log]'
    )


def test_an_unknown_feature_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\nfeatures: [time, nap]\ntopics: []\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: features[1]: 'nap' is not a known feature; use one of: time, log, "
        'params, reliable, rx_ring'
    )


def test_nonlist_topics_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics:\n  name: battery\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f'{path}: topics: expected a list; write one entry per topic, '
        'starting each with - name: <topic>'
    )


def test_a_topic_missing_direction_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: topics[0]: missing required key 'direction'; add direction: pub "
        'or direction: sub'
    )


def test_an_absolute_topic_name_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: /battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0].name: '/battery' is not a relative topic name; drop the "
        'leading slash, such as battery'
    )


def test_a_topic_name_with_a_space_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: bat tery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0].name: 'bat tery' is not a valid topic name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


def test_a_short_type_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: std_msgs/Float32\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0].type: 'std_msgs/Float32' is not a message type; "
        'write package/msg/Type, such as std_msgs/msg/Float32'
    )


def test_an_unknown_direction_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: publish\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: topics[0].direction: 'publish' is not valid; use one of: pub, sub"
    )


def test_an_unknown_qos_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\n    qos: fast\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0].qos: 'fast' is not valid; use one of: best_effort, "
        'keep_latest, reliable'
    )


def test_a_string_narrow_flag_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\n    narrow_float64: sometimes\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f'{path}: topics[0].narrow_float64: expected true or false; '
        'write narrow_float64: true to send float64 fields as binary32'
    )


def test_duplicate_topic_names_are_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: pub\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: sub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: topics[1].name: duplicate topic name 'battery'; give each topic its own name"
    )


def test_an_empty_topic_list_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f'{path}: topics: a node with no topics has nothing to announce; add at least one topic'
    )


def test_an_unknown_root_key_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\nnodes: 2\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: unknown key 'nodes'; "
        'remove it (expected one of: actions, bounds, distro, features, handshake, limits, node, '
        'services, tier, topics)'
    )


def test_an_unknown_topic_key_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\n    rate: 10\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0]: unknown key 'rate'; "
        'remove it (expected one of: direction, name, narrow_float64, qos, type)'
    )


def test_a_short_bounds_key_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nbounds:\n  Float32.data: 8\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds: 'Float32.data' is not a field path; "
        'write package/msg/Type.field, such as std_msgs/msg/Header.frame_id; '
        f'see {BOUNDS_URL}'
    )


def test_a_string_bound_value_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n  std_msgs/msg/Header.frame_id: lots\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['std_msgs/msg/Header.frame_id']: expected an integer bound or "
        f'[count, string_bound]; write 24 or [4, 12]; see {BOUNDS_URL}'
    )


def test_a_bounds_pair_needs_two_entries(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n  sensor_msgs/msg/JointState.name: [4]\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['sensor_msgs/msg/JointState.name']: a list bound is "
        f'[count, string_bound]; give the count and the string bound; see {BOUNDS_URL}'
    )


def test_a_zero_sequence_count_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n  sensor_msgs/msg/JointState.name: [0, 12]\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['sensor_msgs/msg/JointState.name']: the sequence bound must be "
        f'at least 1; raise it; see {BOUNDS_URL}'
    )


def test_a_negative_bound_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n  std_msgs/msg/Header.frame_id: -1\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['std_msgs/msg/Header.frame_id']: the bound must be at least 0; "
        f'raise it; see {BOUNDS_URL}'
    )


def test_a_default_string_bound_is_refused_as_an_unknown_field_path(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: pub\n'
        'bounds:\n  default_string_bound: 16\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds: 'default_string_bound' is not a field path; "
        'write package/msg/Type.field, such as std_msgs/msg/Header.frame_id; '
        f'see {BOUNDS_URL}'
    )


def test_a_string_max_frame_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nlimits:\n  max_frame: big\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: limits.max_frame: expected an integer; give a whole number of bytes'
    )


def test_a_zero_max_frame_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nlimits:\n  max_frame: 0\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f'{path}: limits.max_frame: must be at least 1; raise it'


def test_an_empty_file_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', '')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: the config must be a mapping of keys; start the file with node: <name>'
    )


def test_check_accepts_a_valid_config(capsys, tmp_path):
    path = write(tmp_path / 'r2s.yaml', VALID)

    assert cli.main(['check', '--config', str(path)]) == 0
    out, err = capsys.readouterr()
    assert out == ''
    assert err == ''


def test_check_rejects_an_invalid_config_with_the_golden_message(capsys, tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ndistro: lunar\ntopics: []\n')

    assert cli.main(['check', '--config', str(path)]) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert err == (
        f"r2s-gen: error: {path}: distro: 'lunar' is not a known distro; "
        'use one of: jazzy, lyrical, rolling\n'
    )


def test_check_rejects_a_missing_file(capsys, tmp_path):
    missing = tmp_path / 'r2s.yaml'

    assert cli.main(['check', '--config', str(missing)]) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert f'r2s-gen: error: {missing}: cannot read the config' in err


def test_a_nonmapping_bounds_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nbounds: 5\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f'{path}: bounds: expected a mapping; write bounds: with one '
        'package/msg/Type.field per line'
    )


def test_a_nonmapping_limits_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nlimits: 5\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: limits: expected a mapping; write limits: with max_frame: <bytes>'
    )


def test_a_nonmapping_topic_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics:\n  - battery\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: topics[0]: expected a topic entry; write - name: <topic> with '
        'type: and direction:'
    )


def test_a_negative_pair_string_bound_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n  sensor_msgs/msg/JointState.name: [4, -1]\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['sensor_msgs/msg/JointState.name']: the string bound must be at least "
        f'0; raise it; see {BOUNDS_URL}'
    )


def test_a_bounds_pair_with_three_entries_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n'
        '  sensor_msgs/msg/JointState.name: [4, 12, 7]\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['sensor_msgs/msg/JointState.name']: a list bound is "
        f'[count, string_bound]; give the count and the string bound; see {BOUNDS_URL}'
    )


def test_a_missing_pyyaml_is_an_error(tmp_path, monkeypatch):
    path = write(tmp_path / 'r2s.yaml', VALID)
    monkeypatch.setitem(sys.modules, 'yaml', None)

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f'{path}: cannot read the config without PyYAML; install it with pip install pyyaml'
    )


def test_a_missing_jsonschema_is_an_error(tmp_path, monkeypatch):
    path = write(tmp_path / 'r2s.yaml', VALID)
    monkeypatch.setitem(sys.modules, 'jsonschema', None)

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f'{path}: cannot validate the config without jsonschema; '
        'install it with pip install jsonschema'
    )


def test_a_string_pair_count_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n'
        '  sensor_msgs/msg/JointState.name: [four, 12]\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['sensor_msgs/msg/JointState.name']: the sequence bound must be an "
        f'integer; give a whole number; see {BOUNDS_URL}'
    )


def test_a_string_pair_string_bound_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nbounds:\n'
        '  sensor_msgs/msg/JointState.name: [4, twelve]\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: bounds['sensor_msgs/msg/JointState.name']: the string bound must be an integer; "
        f'give a whole number of characters; see {BOUNDS_URL}'
    )


def test_a_topic_missing_name_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - type: std_msgs/msg/Float32\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f"{path}: topics[0]: missing required key 'name'; add name: <topic>"
    )


def test_a_topic_missing_type_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: topics[0]: missing required key 'type'; add type: <package/msg/Type>"
    )


def test_an_unknown_limits_key_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nlimits:\n  max_bytes: 3\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value)
        == f"{path}: limits: unknown key 'max_bytes'; remove it (expected one of: max_frame)"
    )


def test_a_nonstring_root_key_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', '1: x\nnode: base_controller\ntopics: []\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f'{path}: key 1 must be a string; quote the key'


def test_a_nonstring_topic_key_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - 1: x\n    name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f'{path}: topics[0]: key 1 must be a string; quote the key'


def test_a_nonstring_bounds_key_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nbounds:\n  1: 2\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f'{path}: bounds: key 1 must be a string; quote the key'


def test_a_nonmapping_action_entry_is_an_error(tmp_path):
    path = write(tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nactions:\n  - spin\n')

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == f'{path}: actions[0]: expected a mapping object; fix the value'


def test_a_non_utf8_file_is_an_error(tmp_path):
    path = tmp_path / 'r2s.yaml'
    path.write_bytes('node: base_controller # caf\xe9\ntopics: []\n'.encode('latin-1'))

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: cannot read the config ('utf-8' codec can't decode byte 0xe9 in position 27: "
        'invalid continuation byte); save the file as UTF-8'
    )


def test_a_digit_token_topic_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery/1\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0].name: 'battery/1' is not a valid topic name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


def test_an_underscore_topic_is_valid(tmp_path):
    loaded = load_text(
        tmp_path,
        'node: base_controller\ntopics:\n  - name: _battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
    )

    assert [topic.name for topic in loaded.topics] == ['_battery']


def test_services_default_to_empty(tmp_path):
    loaded = load_text(tmp_path, VALID)

    assert loaded.services == ()


def test_valid_services_load_with_roles(tmp_path):
    loaded = load_text(
        tmp_path,
        'node: base_controller\ntopics:\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: pub\n'
        'services:\n'
        '  - name: reset\n    type: std_srvs/srv/Trigger\n    role: server\n'
        '  - name: trigger\n    type: std_srvs/srv/Trigger\n    role: client\n',
    )

    assert [(service.name, service.type_name, service.role) for service in loaded.services] == [
        ('reset', 'std_srvs/srv/Trigger', 'server'),
        ('trigger', 'std_srvs/srv/Trigger', 'client'),
    ]


def test_nonlist_services_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nservices:\n  name: reset\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f'{path}: services: expected a list; write one entry per service, '
        'starting each with - name: <service>'
    )


def test_a_service_missing_role_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nservices:\n  - name: reset\n'
        '    type: std_srvs/srv/Trigger\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f"{path}: services[0]: missing required key 'role'; "
        'add role: server or role: client'
    )


def test_a_service_with_a_bad_role_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: reset\n    type: std_srvs/srv/Trigger\n'
        '    role: pub\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f"{path}: services[0].role: 'pub' is not valid; "
        'use one of: server, client'
    )


def test_duplicate_service_names_are_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: reset\n    type: std_srvs/srv/Trigger\n'
        '    role: server\n  - name: reset\n    type: std_srvs/srv/Trigger\n'
        '    role: client\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: services[1].name: duplicate service name 'reset'; give each service its own name"
    )


def test_a_service_missing_type_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nservices:\n  - name: reset\n    role: server\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f"{path}: services[0]: missing required key 'type'; "
        'add type: <package/srv/Type>'
    )


def test_an_absolute_service_name_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: /reset\n    type: std_srvs/srv/Trigger\n'
        '    role: server\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: services[0].name: '/reset' is not a relative service name; "
        'drop the leading slash, such as reset'
    )


def test_a_service_name_with_a_space_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: re set\n    type: std_srvs/srv/Trigger\n'
        '    role: server\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: services[0].name: 're set' is not a valid service name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


def test_a_non_mapping_service_entry_reaches_the_model_check(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - reset\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert 'services[0]' in str(caught.value)


def test_actions_default_to_empty(tmp_path):
    loaded = load_text(tmp_path, VALID)

    assert loaded.actions == ()


def test_valid_actions_load_without_roles(tmp_path):
    loaded = load_text(
        tmp_path,
        'node: base_controller\ntopics:\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: pub\n'
        'actions:\n'
        '  - name: spin\n    type: tf2_msgs/action/LookupTransform\n',
    )

    assert [(action.name, action.type_name) for action in loaded.actions] == [
        ('spin', 'tf2_msgs/action/LookupTransform')
    ]


def test_nonlist_actions_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml', 'node: base_controller\ntopics: []\nactions:\n  name: spin\n'
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f'{path}: actions: expected a list; write one entry per action, '
        'starting each with - name: <action>'
    )


def test_duplicate_action_names_are_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nactions:\n  - name: spin\n    type: tf2_msgs/action/LookupTransform\n'
        '  - name: spin\n    type: tf2_msgs/action/LookupTransform\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[1].name: duplicate action name 'spin'; give each action its own name"
    )


def test_an_action_missing_type_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics: []\nactions:\n  - name: spin\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert (
        str(caught.value) == f"{path}: actions[0]: missing required key 'type'; "
        'add type: <package/action/Type>'
    )


def test_an_action_with_a_bad_type_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nactions:\n  - name: spin\n    type: std_srvs/srv/Trigger\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[0].type: 'std_srvs/srv/Trigger' is not an action type; "
        'write package/action/Type, such as tf2_msgs/action/LookupTransform'
    )


def test_an_absolute_action_name_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nactions:\n  - name: /spin\n'
        '    type: tf2_msgs/action/LookupTransform\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[0].name: '/spin' is not a relative action name; "
        'drop the leading slash, such as spin'
    )


def test_an_action_name_with_a_space_is_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nactions:\n  - name: sp in\n'
        '    type: tf2_msgs/action/LookupTransform\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[0].name: 'sp in' is not a valid action name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


def test_an_action_field_bound_loads(tmp_path):
    loaded = load_text(
        tmp_path,
        'node: base_controller\ntopics:\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: pub\nactions:\n'
        '  - name: spin\n    type: tf2_msgs/action/LookupTransform\n'
        'bounds:\n  tf2_msgs/action/LookupTransform_Goal.target_frame: 16\n',
    )

    assert loaded.bounds == {'tf2_msgs/action/LookupTransform_Goal.target_frame': 16}


def test_colliding_service_names_are_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: arm/reset\n    type: std_srvs/srv/Trigger\n'
        '    role: server\n  - name: arm_reset\n    type: std_srvs/srv/Trigger\n'
        '    role: client\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: services[1].name: service name 'arm_reset' collides with 'arm/reset' "
        "as C identifier 'arm_reset'; rename one of the services"
    )


def test_service_names_differing_only_by_case_collide(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: Reset\n    type: std_srvs/srv/Trigger\n'
        '    role: server\n  - name: reset\n    type: std_srvs/srv/Trigger\n'
        '    role: client\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: services[1].name: service name 'reset' collides with 'Reset' "
        "as C identifier 'reset'; rename one of the services"
    )


def test_colliding_action_names_are_an_error(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nactions:\n  - name: arm/reset\n'
        '    type: tf2_msgs/action/LookupTransform\n  - name: arm_reset\n'
        '    type: tf2_msgs/action/LookupTransform\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[1].name: action name 'arm_reset' collides with 'arm/reset' "
        "as C identifier 'arm_reset'; rename one of the actions"
    )


def test_action_names_differing_only_by_case_collide(tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nactions:\n  - name: Reset\n'
        '    type: tf2_msgs/action/LookupTransform\n  - name: reset\n'
        '    type: tf2_msgs/action/LookupTransform\n',
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[1].name: action name 'reset' collides with 'Reset' "
        "as C identifier 'reset'; rename one of the actions"
    )


def test_an_exact_duplicate_passes_the_collision_check():
    """Exact duplicates are the schema's duplicate error, not a collision."""
    assert config.check_collisions(['battery', 'battery'], 'r2s.yaml', 'topics', 'topic') is None


def test_the_same_name_in_each_section_is_valid(tmp_path):
    loaded = load_text(
        tmp_path,
        'node: base_controller\ntopics:\n  - name: reset\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: reset\n    type: std_srvs/srv/Trigger\n'
        '    role: server\nactions:\n  - name: reset\n'
        '    type: tf2_msgs/action/LookupTransform\n',
    )

    assert [topic.name for topic in loaded.topics] == ['reset']
    assert [service.name for service in loaded.services] == ['reset']
    assert [action.name for action in loaded.actions] == ['reset']


def test_check_rejects_colliding_service_names(capsys, tmp_path):
    path = write(
        tmp_path / 'r2s.yaml',
        'node: base_controller\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: arm/reset\n    type: std_srvs/srv/Trigger\n'
        '    role: server\n  - name: arm_reset\n    type: std_srvs/srv/Trigger\n'
        '    role: client\n',
    )

    assert cli.main(['check', '--config', str(path)]) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert err == (
        f"r2s-gen: error: {path}: services[1].name: service name 'arm_reset' "
        "collides with 'arm/reset' as C identifier 'arm_reset'; "
        'rename one of the services\n'
    )


@pytest.mark.parametrize(
    ('suffix', 'yaml'), [('\n', '\\n'), ('\r', '\\r'), ('"', '\\"'), ('\\', '\\\\')]
)
def test_a_node_name_with_a_trailing_special_is_an_error(tmp_path, suffix, yaml):
    text = f'node: "base_controller{yaml}"\ntopics: []\n'
    path = write(tmp_path / 'r2s.yaml', text)

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: node: 'base_controller{suffix}' is not a valid ROS node name; "
        'use letters, digits and underscores, starting with a letter'
    )


@pytest.mark.parametrize(
    ('suffix', 'yaml'), [('\n', '\\n'), ('\r', '\\r'), ('"', '\\"'), ('\\', '\\\\')]
)
def test_a_topic_name_with_a_trailing_special_is_an_error(tmp_path, suffix, yaml):
    text = (
        'node: base_controller\ntopics:\n'
        f'  - name: "battery{yaml}"\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n'
    )
    path = write(tmp_path / 'r2s.yaml', text)

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: topics[0].name: 'battery{suffix}' is not a valid topic name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


@pytest.mark.parametrize(
    ('suffix', 'yaml'), [('\n', '\\n'), ('\r', '\\r'), ('"', '\\"'), ('\\', '\\\\')]
)
def test_a_service_name_with_a_trailing_special_is_an_error(tmp_path, suffix, yaml):
    text = (
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\nservices:\n'
        f'  - name: "reset{yaml}"\n'
        '    type: std_srvs/srv/Trigger\n    role: server\n'
    )
    path = write(tmp_path / 'r2s.yaml', text)

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: services[0].name: 'reset{suffix}' is not a valid service name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


@pytest.mark.parametrize(
    ('suffix', 'yaml'), [('\n', '\\n'), ('\r', '\\r'), ('"', '\\"'), ('\\', '\\\\')]
)
def test_an_action_name_with_a_trailing_special_is_an_error(tmp_path, suffix, yaml):
    text = (
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\nactions:\n'
        f'  - name: "spin{yaml}"\n'
        '    type: tf2_msgs/action/LookupTransform\n'
    )
    path = write(tmp_path / 'r2s.yaml', text)

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert str(caught.value) == (
        f"{path}: actions[0].name: 'spin{suffix}' is not a valid action name; "
        'use letters, digits, underscores and slashes, starting with a letter or underscore'
    )


def test_no_golden_header_defines_a_macro_twice():
    import re

    golden = Path(__file__).parent / 'golden'
    headers = sorted(golden.rglob('*.h')) + sorted(golden.rglob('*.hpp'))
    assert headers, 'no golden headers found'
    for header in headers:
        seen: dict[tuple[str, tuple], tuple[int, str]] = {}
        branch: list[int] = []
        logical = ''
        for lineno, line in enumerate(header.read_text(encoding='utf-8').splitlines(), 1):
            logical += line if logical else line.strip()
            if logical.endswith('\\'):
                logical = logical[:-1]
                continue
            text, logical = logical, ''
            if re.match(r'#\s*(if|ifdef|ifndef)\b', text):
                branch.append(0)
            elif re.match(r'#\s*(else|elif)\b', text):
                branch[-1] += 1
            elif re.match(r'#\s*endif\b', text):
                branch.pop()
            match = re.match(r'#\s*define\s+(\w+)(.*)', text)
            if match:
                key = (match.group(1), tuple(branch))
                body = match.group(2)
                if key in seen and seen[key][1] != body:
                    raise AssertionError(
                        f'{header}: macro {key[0]} defined twice with different bodies '
                        f'(lines {seen[key][0]} and {lineno})'
                    )
                seen.setdefault(key, (lineno, body))


def _assert_check_matches_generate(capsys, tmp_path, config_text, messages=None):
    """Check and generate fail the same way; the config names both errors."""
    path = write(tmp_path / 'r2s.yaml', config_text)
    check_args = ['check', '--config', str(path)]
    generate_args = ['generate', '--config', str(path), '--out', str(tmp_path / 'out')]
    if messages is not None:
        check_args += ['--msg-path', str(messages)]
        generate_args += ['--msg-path', str(messages)]

    assert cli.main(check_args) == 1
    check_err = capsys.readouterr().err
    assert cli.main(generate_args) == 1
    generate_err = capsys.readouterr().err

    assert check_err == generate_err
    assert check_err.startswith('r2s-gen: error: ')


def test_check_rejects_an_unbounded_string_in_a_service_response(capsys, tmp_path):
    from support import write_service

    messages = tmp_path / 'messages'
    write_service(messages, 'demo_srvs/srv/Spin', 'int32 order\n---\nstring result\n')
    config_text = (
        'node: r2s_svc\ntopics:\n  - name: battery\n    type: std_msgs/msg/Float32\n'
        '    direction: pub\nservices:\n  - name: reset\n    type: demo_srvs/srv/Spin\n'
        '    role: server\n'
    )

    _assert_check_matches_generate(capsys, tmp_path, config_text, messages)

    path = tmp_path / 'r2s.yaml'
    assert cli.main(['check', '--config', str(path), '--msg-path', str(messages)]) == 1
    assert 'unbounded string' in capsys.readouterr().err


def test_check_rejects_a_missing_message_definition(capsys, tmp_path):
    config_text = (
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: demo_msgs/msg/Missing\n    direction: pub\n'
    )

    _assert_check_matches_generate(capsys, tmp_path, config_text)


def test_check_rejects_an_unbounded_sequence(capsys, tmp_path):
    from support import write_message

    messages = tmp_path / 'messages'
    write_message(messages, 'demo_msgs/msg/Label', 'int32[] values\n')
    config_text = (
        'node: base_controller\ntopics:\n  - name: label\n'
        '    type: demo_msgs/msg/Label\n    direction: pub\n'
    )

    _assert_check_matches_generate(capsys, tmp_path, config_text, messages)


def test_check_rejects_a_compact_handshake(capsys, tmp_path):
    config_text = (
        'node: r2s_posix\nhandshake: compact\ntopics:\n  - name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n'
    )

    _assert_check_matches_generate(capsys, tmp_path, config_text)


def test_check_rejects_an_empty_topic_list_like_generate(capsys, tmp_path):
    _assert_check_matches_generate(capsys, tmp_path, 'node: r2s_posix\ntopics: []\n')


def test_check_writes_no_files(tmp_path, capsys):
    path = write(tmp_path / 'r2s.yaml', VALID)

    assert cli.main(['check', '--config', str(path)]) == 0
    assert capsys.readouterr().out == ''

    assert sorted(entry.name for entry in tmp_path.iterdir()) == ['r2s.yaml']


def test_check_rejects_a_msg_path_that_is_not_a_directory(capsys, tmp_path):
    path = write(tmp_path / 'r2s.yaml', VALID)
    package = write(tmp_path / 'package.msg', 'int32 value\n')
    missing = tmp_path / 'missing'

    for bogus in (package, missing):
        assert cli.main(['check', '--config', str(path), '--msg-path', str(bogus)]) == 1
        err = capsys.readouterr().err
        assert '--msg-path' in err
        assert 'is not a directory' in err

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(path),
                '--out',
                str(tmp_path / 'out'),
                '--msg-path',
                str(package),
            ]
        )
        == 1
    )
    assert '--msg-path' in capsys.readouterr().err
