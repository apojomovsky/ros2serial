# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
C emission: the topic table, publish wrappers, dispatch and limits.

Covers the static path past the descriptors: IDs from 16 in configuration
order, depth-first type indices, RIHS01 hashes, per-direction limits, and the
name collision checks. The golden pair pins the exact bytes; the compile test
proves they are C99.
"""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
from r2s_gen import bounds
from r2s_gen import config
from r2s_gen import msgs
from r2s_gen import topics
from r2s_gen import typehash as typehash_module
from r2s_gen.config import Config
from r2s_gen.config import Topic
from r2s_gen.msgs import MessageError
from r2s_gen.version import __version__
from support import require_checkout
from support import require_core_tree

GOLDEN = Path(__file__).parent / 'golden' / 'topics'


def core_include() -> Path:
    """The core headers here, from the checkout or the installed share."""
    return require_core_tree('include')


POSIX_TEXT = """\
node: r2s_posix
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
  - name: cmd_vel
    type: geometry_msgs/msg/Twist
    direction: sub
  - name: log_text
    type: std_msgs/msg/String
    direction: pub
bounds:
  std_msgs/msg/String.data: 8
"""


def load(text, tmp_path):
    path = tmp_path / 'r2s.yaml'
    path.write_text(text, encoding='utf-8')
    return config.load(path)


def write_config(text, tmp_path):
    path = tmp_path / 'r2s.yaml'
    path.write_text(text, encoding='utf-8')
    return path


def resolve_for(loaded):
    repository = msgs.MessageRepository()
    roots = [topic.type_name for topic in loaded.topics]
    bound_map = dict(loaded.bounds)
    resolved = bounds.resolve(repository, roots, bounds=bound_map)
    return repository, resolved


def build_loaded(loaded, source='r2s.yaml'):
    repository, resolved = resolve_for(loaded)
    return topics.build(loaded, resolved, repository, source=source)


def test_slash_names_map_to_underscore_identifiers():
    assert topics.c_identifier('sensors/battery') == 'sensors_battery'
    assert topics.c_identifier('battery') == 'battery'


def test_a_slash_and_an_underscore_name_collide():
    loaded = Config(
        node='base_controller',
        topics=(
            Topic(name='a/b', type_name='std_msgs/msg/Float32', direction='pub'),
            Topic(name='a_b', type_name='std_msgs/msg/Float32', direction='pub'),
        ),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )

    with pytest.raises(MessageError) as caught:
        build_loaded(loaded)

    assert str(caught.value) == (
        "r2s.yaml: topics[1].name: topic name 'a_b' collides with 'a/b' as C "
        "identifier 'a_b'; rename one of the topics"
    )


def test_a_collision_is_already_a_check_error(tmp_path):
    path = write_config(
        'node: base_controller\ntopics:\n'
        '  - name: a/b\n    type: std_msgs/msg/Float32\n    direction: pub\n'
        '  - name: a_b\n    type: std_msgs/msg/Float32\n    direction: pub\n',
        tmp_path,
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)
    assert str(caught.value) == (
        f"{path}: topics[1].name: topic name 'a_b' collides with 'a/b' as C "
        "identifier 'a_b'; rename one of the topics"
    )


def test_names_differing_only_by_case_collide():
    loaded = Config(
        node='base_controller',
        topics=(
            Topic(name='battery', type_name='std_msgs/msg/Float32', direction='pub'),
            Topic(name='BATTERY', type_name='std_msgs/msg/Float32', direction='pub'),
        ),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )

    with pytest.raises(MessageError) as caught:
        build_loaded(loaded)

    assert str(caught.value) == (
        "r2s.yaml: topics[1].name: topic name 'BATTERY' collides with 'battery' "
        "as C identifier 'BATTERY'; rename one of the topics"
    )


@pytest.mark.parametrize('name', ['one', 'int', 'switch', '_Bool', '_Generic'])
def test_taken_c_names_are_an_error(name):
    loaded = Config(
        node='base_controller',
        topics=(Topic(name=name, type_name='std_msgs/msg/Float32', direction='pub'),),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )

    with pytest.raises(MessageError) as caught:
        build_loaded(loaded)

    assert str(caught.value) == (
        f"r2s.yaml: topics[0].name: topic name '{name}' has no C identifier the "
        f"generated file can use ('{name}' is taken); rename the topic"
    )


def test_same_name_twice_stays_a_duplicate_error(tmp_path):
    path = write_config(
        'node: base_controller\ntopics:\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: pub\n'
        '  - name: battery\n    type: std_msgs/msg/Float32\n    direction: sub\n',
        tmp_path,
    )

    with pytest.raises(MessageError) as caught:
        config.load(path)

    assert "duplicate topic name 'battery'" in str(caught.value)


def test_topic_ids_start_at_16_in_configuration_order(tmp_path):
    table = build_loaded(load(POSIX_TEXT, tmp_path))

    assert [(entry.name, entry.topic_id) for entry in table.entries] == [
        ('battery', 16),
        ('cmd_vel', 17),
        ('log_text', 18),
    ]


def test_type_indices_follow_the_depth_first_order(tmp_path):
    table = build_loaded(load(POSIX_TEXT, tmp_path))

    assert [(entry.name, entry.type_index) for entry in table.entries] == [
        ('battery', 0),
        ('cmd_vel', 2),
        ('log_text', 3),
    ]


def test_hashes_are_the_first_8_bytes_of_the_rihs01_hash(tmp_path):
    table = build_loaded(load(POSIX_TEXT, tmp_path))
    repository = msgs.MessageRepository()

    for entry in table.entries:
        digest = typehash_module.type_hash(repository, entry.type_name)
        assert entry.type_hash == bytes.fromhex(digest[len('RIHS01_') :])[:8]


def test_direction_and_qos_set_the_flags():
    loaded = Config(
        node='base_controller',
        topics=(
            Topic(name='plain', type_name='std_msgs/msg/Float32', direction='pub'),
            Topic(name='sub', type_name='std_msgs/msg/Float32', direction='sub'),
            Topic(
                name='kept', type_name='std_msgs/msg/Float32', direction='sub', qos='keep_latest'
            ),
            Topic(name='rel', type_name='std_msgs/msg/Float32', direction='pub', qos='reliable'),
            Topic(
                name='narrow',
                type_name='geometry_msgs/msg/Twist',
                direction='sub',
                narrow_float64=True,
            ),
        ),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32', 'geometry_msgs/msg/Twist'])
    table = topics.build(loaded, resolved, repository)

    assert [(entry.name, entry.flags) for entry in table.entries] == [
        ('plain', 0x00),
        ('sub', 0x01),
        ('kept', 0x05),
        ('rel', 0x08),
        ('narrow', 0x03),
    ]


def test_max_frame_covers_the_largest_payload_and_the_control_frames(tmp_path):
    table = build_loaded(load(POSIX_TEXT, tmp_path))

    # covers: FRM-9
    assert table.max_frame == 52


def test_a_max_frame_override_is_used(tmp_path):
    loaded = load(POSIX_TEXT + 'limits:\n  max_frame: 128\n', tmp_path)

    assert build_loaded(loaded).max_frame == 128


def test_frame_need_names_the_configuration_minimum(tmp_path):
    table = build_loaded(load(POSIX_TEXT, tmp_path))

    # covers: FRM-9
    assert table.frame_need == 52


def test_a_max_frame_override_keeps_the_need(tmp_path):
    loaded = load(POSIX_TEXT + 'limits:\n  max_frame: 128\n', tmp_path)
    table = build_loaded(loaded)

    assert table.max_frame == 128
    assert table.frame_need == 52


def test_the_header_guards_an_undersized_frame_flag(tmp_path):
    header, _source = generated_pair(tmp_path)

    assert '#define R2S_FRAME_NEED 52u' in header
    assert '#if R2S_MAX_FRAME < R2S_FRAME_NEED' in header
    assert 'R2S_MAX_FRAME is below R2S_FRAME_NEED' in header


def test_a_max_frame_override_below_the_need_is_an_error(tmp_path):
    loaded = load(POSIX_TEXT + 'limits:\n  max_frame: 40\n', tmp_path)

    with pytest.raises(MessageError) as caught:
        build_loaded(loaded)

    assert str(caught.value) == (
        'r2s.yaml: limits.max_frame: max_frame 40 is below the 52 the configuration needs; '
        'raise it'
    )


def test_a_max_frame_above_the_protocol_limit_is_an_error(tmp_path):
    loaded = load(POSIX_TEXT + 'limits:\n  max_frame: 65278\n', tmp_path)

    with pytest.raises(MessageError) as caught:
        build_loaded(loaded)

    assert str(caught.value) == (
        'r2s.yaml: limits.max_frame: max_frame 65278 exceeds the protocol limit of 65277; lower it'
    )


def test_more_than_240_topics_is_an_error():
    loaded = Config(
        node='base_controller',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(241)
        ),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )

    with pytest.raises(MessageError) as caught:
        topics.build(loaded, {}, msgs.MessageRepository())

    assert str(caught.value) == (
        'r2s.yaml: topics: 241 topics exceed the 240 user topic IDs (16 to 255); '
        'remove some topics'
    )


def generated_pair(tmp_path):
    loaded = load(POSIX_TEXT, tmp_path)
    repository, resolved = resolve_for(loaded)
    return topics.generate(loaded, resolved, repository)


def test_the_pair_banner_names_the_source_and_the_config_hash(tmp_path):
    loaded = load(POSIX_TEXT, tmp_path)
    repository, resolved = resolve_for(loaded)
    header, source = topics.generate(loaded, resolved, repository)
    roots = [topic.type_name for topic in loaded.topics]
    config_hash = topics.config_hash(loaded, repository.closure_sources(roots))
    banner = (
        f'/* Generated by r2s-gen {__version__} from r2s.yaml '
        f'(config {config_hash}); do not edit. */'
    )

    assert header.splitlines()[0] == banner
    assert source.splitlines()[0] == banner


def test_display_source_names_the_basename_by_default():
    assert topics.display_source('/tmp/checkout/r2s.yaml') == 'r2s.yaml'


def test_display_source_names_a_path_relative_to_the_root():
    assert topics.display_source('/tmp/pkg/fw/r2s.yaml', source_root='/tmp/pkg') == 'fw/r2s.yaml'


def test_display_source_label_overrides_the_root():
    assert (
        topics.display_source(
            '/tmp/pkg/fw/r2s.yaml', source_root='/tmp/pkg', source_label='custom/label.yaml'
        )
        == 'custom/label.yaml'
    )


def test_display_source_falls_back_to_the_basename_outside_the_root():
    assert topics.display_source('/tmp/other/r2s.yaml', source_root='/tmp/pkg') == 'r2s.yaml'


def test_the_golden_pair_is_emitted(tmp_path):
    header, source = generated_pair(tmp_path)

    assert header == (GOLDEN / 'posix.h').read_text(encoding='utf-8')
    assert source == (GOLDEN / 'posix.c').read_text(encoding='utf-8')


def test_the_topics_header_matches_golden_under_optimization(tmp_path):
    """The pair splicing holds without asserts: normal and -O emits are golden."""
    golden = (GOLDEN / 'posix.h').read_text(encoding='utf-8')
    package = Path(topics.__file__).resolve().parent.parent
    script = tmp_path / 'emit_pair.py'
    script.write_text(
        '\n'.join(
            [
                'import sys',
                'from pathlib import Path',
                'from r2s_gen import bounds, config, msgs, topics',
                f'TEXT = {POSIX_TEXT!r}',
                'path = Path(sys.argv[1]) / "r2s.yaml"',
                'path.parent.mkdir(parents=True, exist_ok=True)',
                'path.write_text(TEXT, encoding="utf-8")',
                'loaded = config.load(path)',
                'repository = msgs.MessageRepository()',
                'resolved = bounds.resolve(',
                '    repository,',
                '    [topic.type_name for topic in loaded.topics],',
                '    bounds=dict(loaded.bounds),',
                ')',
                'header, _ = topics.generate(loaded, resolved, repository)',
                'sys.stdout.write(header)',
            ]
        ),
        encoding='utf-8',
    )
    for flag in ([], ['-O']):
        emitted = subprocess.run(
            [sys.executable, *flag, str(script), str(tmp_path / f'out{len(flag)}')],
            capture_output=True,
            text=True,
            env={**os.environ, 'PYTHONPATH': str(package)},
        )

        assert emitted.returncode == 0, emitted.stderr
        assert emitted.stdout == golden


def compile_pair(tmp_path, header, source):
    """Write a generated pair that compiles as C99 with the core headers and -Werror."""
    (tmp_path / 'r2s_generated.h').write_text(header, encoding='utf-8')
    (tmp_path / 'r2s_generated.c').write_text(source, encoding='utf-8')

    compiled = subprocess.run(
        [
            'cc',
            '-std=c99',
            '-pedantic',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-I',
            str(tmp_path),
            '-I',
            str(core_include()),
            '-DR2S_WITH_CODEC',
            '-c',
            str(tmp_path / 'r2s_generated.c'),
            '-o',
            str(tmp_path / 'r2s_generated.o'),
        ],
        capture_output=True,
        text=True,
    )

    assert compiled.returncode == 0, compiled.stderr


def test_the_golden_pair_compiles_as_c99(tmp_path):
    header, source = generated_pair(tmp_path)

    compile_pair(tmp_path, header, source)


def compile_user(tmp_path, header, defines=()):
    """Compile a translation unit over the generated header with extra defines."""
    (tmp_path / 'r2s_generated.h').write_text(header, encoding='utf-8')
    (tmp_path / 'user.c').write_text(
        '#include "r2s_generated.h"\nint main(void)\n{\n    return 0;\n}\n',
        encoding='utf-8',
    )

    return subprocess.run(
        [
            'cc',
            '-std=c99',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-I',
            str(tmp_path),
            '-I',
            str(core_include()),
            *defines,
            '-c',
            str(tmp_path / 'user.c'),
            '-o',
            str(tmp_path / 'user.o'),
        ],
        capture_output=True,
        text=True,
    )


def test_an_undersized_frame_flag_fails_the_build_naming_the_need(tmp_path):
    header, _source = generated_pair(tmp_path)
    need = build_loaded(load(POSIX_TEXT, tmp_path)).frame_need

    small = compile_user(tmp_path, header, (f'-DR2S_MAX_FRAME={need - 1}',))
    exact = compile_user(tmp_path, header, (f'-DR2S_MAX_FRAME={need}',))

    assert small.returncode != 0
    assert 'R2S_FRAME_NEED' in small.stderr
    assert exact.returncode == 0, exact.stderr


def test_the_generated_header_exposes_session_configure(tmp_path):
    header, _source = generated_pair(tmp_path)
    (tmp_path / 'r2s_generated.h').write_text(header, encoding='utf-8')
    (tmp_path / 'user.c').write_text(
        '#include "r2s_generated.h"\n'
        'int main(void)\n'
        '{\n'
        '    return (int)r2s_session_configure("node", r2s_topics, R2S_TOPIC_COUNT);\n'
        '}\n',
        encoding='utf-8',
    )

    compiled = subprocess.run(
        [
            'cc',
            '-std=c99',
            '-pedantic',
            '-Werror',
            '-Wall',
            '-Wextra',
            '-I',
            str(tmp_path),
            '-I',
            str(core_include()),
            '-c',
            str(tmp_path / 'user.c'),
            '-o',
            str(tmp_path / 'user.o'),
        ],
        capture_output=True,
        text=True,
    )

    assert compiled.returncode == 0, compiled.stderr


def test_a_publish_only_config_has_no_receive_buffer(tmp_path):
    loaded = load(
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
        tmp_path,
    )
    repository, resolved = resolve_for(loaded)
    header, source = topics.generate(loaded, resolved, repository)

    assert 'r2s_publish_battery' in header
    assert 'union' not in source
    assert 'switch (topic_id)' not in source
    assert 'r2s_framer_count_refused' in source


def test_a_subscribe_only_config_compiles_without_a_publish_path(tmp_path):
    loaded = load(
        'node: base_controller\ntopics:\n  - name: cmd_vel\n'
        '    type: geometry_msgs/msg/Twist\n    direction: sub\n',
        tmp_path,
    )
    repository, resolved = resolve_for(loaded)
    header, source = topics.generate(loaded, resolved, repository)

    assert 'r2s_publish_one' not in source
    assert 'r2s_on_cmd_vel' in header
    compile_pair(tmp_path, header, source)


def test_a_buffer_named_topic_still_compiles(tmp_path):
    loaded = load(
        'node: base_controller\ntopics:\n  - name: rx_buf\n'
        '    type: std_msgs/msg/Float32\n    direction: sub\n',
        tmp_path,
    )
    repository, resolved = resolve_for(loaded)
    header, source = topics.generate(loaded, resolved, repository)

    compile_pair(tmp_path, header, source)


def test_a_topic_table_above_16_raises_the_topic_limit():
    loaded = Config(
        node='base_controller',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    header, _source = topics.generate(loaded, resolved, repository)

    assert '#define R2S_TOPIC_MAX_COUNT 17u' in header


def test_an_empty_topic_list_is_an_error():
    loaded = Config(node='base_controller', topics=(), bounds={})

    with pytest.raises(MessageError) as caught:
        topics.build(loaded, {}, msgs.MessageRepository())

    assert str(caught.value) == (
        'r2s.yaml: topics: a node with no topics has nothing to announce; add at least one topic'
    )


def test_an_empty_topic_list_is_an_error_at_pair_generation():
    loaded = Config(node='base_controller', topics=(), bounds={})

    with pytest.raises(MessageError) as caught:
        topics.generate(loaded, {}, msgs.MessageRepository())

    assert str(caught.value) == (
        'r2s.yaml: topics: a node with no topics has nothing to announce; add at least one topic'
    )


def _uncrustify_clean(paths):
    """Check the gate the emitted C must pass: uncrustify changes none of it."""
    binary = shutil.which('uncrustify')
    if binary is None:
        pytest.skip('uncrustify is not installed')
    config = require_checkout('tools', 'vendor', 'ament_code_style.cfg')
    completed = subprocess.run(
        [binary, '-c', str(config), '-l', 'C', '--check', *(str(path) for path in paths)],
        capture_output=True,
        text=True,
    )
    assert completed.returncode == 0, completed.stdout + completed.stderr


def test_the_golden_pair_is_uncrustify_clean():
    _uncrustify_clean([GOLDEN / 'posix.h', GOLDEN / 'posix.c'])


def test_a_nested_call_packing_onto_its_line():
    """A nested call that fits joins the open line instead of flushing it."""
    assert topics._fill('  R2S_FOO(', '    ', ['bar', ('R2S_BAR', ['x' * 30], ')')], ');', 40) == [
        '  R2S_FOO(bar, R2S_BAR(',
        '    ' + 'x' * 30 + ')));',
    ]


def test_long_topic_names_emit_uncrustify_clean_code(tmp_path):
    """Long names wrap the way uncrustify wraps them, at every length."""
    entries = [
        Topic(
            name='a_very_long_topic_name_for_the_dispatch_call',
            type_name='std_msgs/msg/Float32',
            direction='sub',
        ),
        Topic(
            name='another_very_long_topic_name_for_the_publish_call',
            type_name='std_msgs/msg/Float32',
            direction='pub',
        ),
    ]
    entries.extend(
        Topic(name=f's_{"a" * length}', type_name='std_msgs/msg/Float32', direction='sub')
        for length in range(1, 101)
    )
    entries.extend(
        Topic(name=f'p_{"a" * length}', type_name='std_msgs/msg/Float32', direction='pub')
        for length in range(1, 101)
    )
    entries.append(
        Topic(name=f'e_sub_{"a" * 190}', type_name='geometry_msgs/msg/Twist', direction='sub')
    )
    entries.append(
        Topic(name=f'e_pub_{"a" * 190}', type_name='geometry_msgs/msg/Twist', direction='pub')
    )
    entries.extend(
        Topic(name=f'b_{"a" * length}', type_name='std_msgs/msg/Float32', direction='sub')
        for length in (111, 112, 113, 114)
    )
    entries.extend(
        Topic(name=f'q_{"a" * length}', type_name='std_msgs/msg/Float32', direction='pub')
        for length in (111, 112, 113, 114)
    )
    entries.extend(
        Topic(
            name=f'{prefix}{"a" * length}', type_name='std_msgs/msg/Float32', direction=direction
        )
        for prefix, direction, length in (
            ('t', 'sub', 101),
            ('t', 'sub', 195),
            ('u', 'pub', 101),
            ('u', 'pub', 195),
        )
    )
    entries.extend(
        Topic(
            name=f'{prefix}_{"a" * 100}_tail_{"a" * 100}',
            type_name='std_msgs/msg/Float32',
            direction=direction,
        )
        for prefix, direction in (('w', 'sub'), ('x', 'pub'))
    )
    loaded = Config(
        node='r2s_long',
        topics=tuple(entries),
        distro='jazzy',
        handshake='full',
        tier='M',
        features=('time', 'log'),
        bounds={},
        max_frame=None,
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(
        repository, [topic.type_name for topic in loaded.topics], bounds=dict(loaded.bounds)
    )
    header, source = topics.generate(loaded, resolved, repository)
    pair_h = tmp_path / 'r2s_generated.h'
    pair_c = tmp_path / 'r2s_generated.c'
    pair_h.write_text(header, encoding='utf-8')
    pair_c.write_text(source, encoding='utf-8')
    singles = []
    for index, (name, direction) in enumerate(
        [
            ('a' * 113, 'sub'),
            ('a' * 114, 'sub'),
            ('a' * 113, 'pub'),
            ('a' * 114, 'pub'),
            (f'e_sub_{"a" * 190}', 'sub'),
            ('n1_x2_' + 'a' * 100, 'sub'),
            ('n1_x2_' + 'a' * 100, 'pub'),
        ]
    ):
        single = Config(
            node='r2s_single',
            topics=(Topic(name=name, type_name='std_msgs/msg/Float32', direction=direction),),
            distro='jazzy',
            handshake='full',
            tier='M',
            features=('time', 'log'),
            bounds={},
            max_frame=None,
        )
        repository = msgs.MessageRepository()
        resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
        header, source = topics.generate(single, resolved, repository)
        single_h = tmp_path / f'r2s_single_{index}.h'
        single_c = tmp_path / f'r2s_single_{index}.c'
        single_h.write_text(header, encoding='utf-8')
        single_c.write_text(source, encoding='utf-8')
        singles.extend([single_h, single_c])
    _uncrustify_clean([pair_h, pair_c] + singles)


def test_an_overflowing_call_head_without_a_paren_is_an_error():
    with pytest.raises(MessageError) as caught:
        topics._call_lines('r2s_publish_' + 'x' * 100, ['battery'], ');')

    assert str(caught.value) == (
        'topics._call_lines: the overflowing head does not end with an opening paren;'
        ' regenerate the sources'
    )


def test_a_text_without_the_banner_is_an_error():
    with pytest.raises(MessageError) as caught:
        topics._stamped('no banner here\nint x;\n', 'r2s.yaml', 'abc123')

    assert str(caught.value) == (
        'r2s.yaml: the stamped text does not start with the generated banner;'
        ' regenerate the sources'
    )


def test_a_pair_without_the_closing_is_an_error(tmp_path, monkeypatch):
    loaded = load(POSIX_TEXT, tmp_path)
    repository, resolved = resolve_for(loaded)
    monkeypatch.setattr(
        topics.emit,
        'emit_types',
        lambda _resolved, **_kwargs: '/* Generated by r2s-gen 0 from x; do not edit. */\nint x;\n',
    )

    with pytest.raises(MessageError) as caught:
        topics.generate(loaded, resolved, repository)

    assert str(caught.value) == (
        "r2s.yaml: the emitted header does not end with the '#endif' closing;"
        ' regenerate the sources'
    )


def test_a_pair_without_the_stdint_anchor_is_an_error(tmp_path, monkeypatch):
    loaded = load(POSIX_TEXT, tmp_path)
    repository, resolved = resolve_for(loaded)
    monkeypatch.setattr(
        topics.emit,
        'emit_types',
        lambda _resolved, **_kwargs: (
            '/* Generated by r2s-gen 0 from x; do not edit. */\nint x;\n#endif\n'
        ),
    )

    with pytest.raises(MessageError) as caught:
        topics.generate(loaded, resolved, repository)

    assert str(caught.value) == (
        'r2s.yaml: the anchor splice found 0 stdint includes, expected 1; regenerate the sources'
    )


def test_publish_one_reports_an_unregistered_index_as_not_registered(tmp_path):
    loaded = load(
        'node: base_controller\ntopics:\n  - name: battery\n'
        '    type: std_msgs/msg/Float32\n    direction: pub\n',
        tmp_path,
    )
    repository, resolved = resolve_for(loaded)
    _, source = topics.generate(loaded, resolved, repository)

    assert 'if (index == 0xFFu ||' not in source
    assert 'return R2S_ERR_NOT_REGISTERED;' in source
    assert 'return R2S_ERR_TOPIC_REJECTED;' in source
