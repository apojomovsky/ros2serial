# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Where each type definition was resolved from: one resolver, recorded sources."""

import ast
from pathlib import Path

import pytest
from r2s_gen import layouts
from r2s_gen import msgs
from r2s_gen import topics
from r2s_gen.config import Config
from r2s_gen.config import Topic
from support import write_message

PACKAGE = Path(msgs.__file__).resolve().parent


@pytest.fixture(autouse=True)
def _hermetic_ros_env(monkeypatch):
    monkeypatch.delenv('AMENT_PREFIX_PATH', raising=False)
    monkeypatch.delenv('ROS_DISTRO', raising=False)


def test_one_resolver_builds_every_repository():
    assert layouts.repository is msgs.repository


def test_no_other_module_instantiates_a_repository():
    offenders = []
    for path in sorted(PACKAGE.glob('*.py')):
        if path.name == 'msgs.py':
            continue
        tree = ast.parse(path.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Call)
                and getattr(node.func, 'attr', '') == 'MessageRepository'
            ):
                offenders.append(path.name)
    assert offenders == []


def test_sources_record_kind_package_and_sha(tmp_path):
    root = tmp_path / 'messages'
    write_message(root, 'demo_msgs/msg/Small', 'uint8 value\n')
    repository = msgs.repository([str(root)], 'jazzy')
    source = repository.source_of('demo_msgs/msg/Small')

    assert source.kind == 'msg'
    assert source.package == 'demo_msgs'
    assert len(source.sha256) == 64
    assert source == repository.source_of('demo_msgs/msg/Small')


def test_comment_only_changes_keep_the_source_hash(tmp_path):
    first = tmp_path / 'first'
    second = tmp_path / 'second'
    write_message(first, 'demo_msgs/msg/Small', 'uint8 value\n')
    write_message(second, 'demo_msgs/msg/Small', '# a comment\nuint8 value  \n')

    assert msgs.repository([str(first)], 'jazzy').source_of(
        'demo_msgs/msg/Small'
    ) == msgs.repository([str(second)], 'jazzy').source_of('demo_msgs/msg/Small')


def test_snapshot_types_resolve_from_the_snapshot():
    repository = msgs.repository([], 'jazzy')
    source = repository.source_of('std_msgs/msg/Float32')

    assert source.kind == 'msg'
    assert source.package == 'std_msgs'
    assert len(source.sha256) == 64


def test_the_banner_hash_folds_the_sources(tmp_path):
    root = tmp_path / 'messages'
    write_message(root, 'demo_msgs/msg/Small', 'uint8 value\n')
    loaded = Config(
        node='probe',
        topics=(Topic(name='small', type_name='demo_msgs/msg/Small', direction='pub'),),
    )
    first = msgs.repository([str(root)], 'jazzy')
    second = msgs.repository([str(root)], 'jazzy')
    digest_first = topics.config_hash(loaded, first.closure_sources(['demo_msgs/msg/Small']))
    (root / 'demo_msgs' / 'msg' / 'Small.msg').write_text('uint16 value\n', encoding='utf-8')
    digest_second = topics.config_hash(loaded, second.closure_sources(['demo_msgs/msg/Small']))

    assert digest_first != digest_second


def test_generated_output_records_each_source(tmp_path):
    from r2s_gen import bounds

    root = tmp_path / 'messages'
    write_message(root, 'demo_msgs/msg/Small', 'uint8 value\n')
    loaded = Config(
        node='probe',
        topics=(Topic(name='small', type_name='demo_msgs/msg/Small', direction='pub'),),
    )
    repository = msgs.repository([str(root)], 'jazzy')
    resolved = bounds.resolve(repository, ['demo_msgs/msg/Small'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')

    header = files['r2s_generated.h']
    assert 'demo_msgs/msg/Small msg demo_msgs' in header


def test_hermetic_mode_ignores_a_shadowing_prefix(tmp_path, monkeypatch):
    from r2s_gen import bounds

    shadow = tmp_path / 'prefix' / 'share'
    write_message(shadow, 'std_msgs/msg/Float32', 'float64 data\n')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path / 'prefix'))

    ambient = msgs.repository([], 'jazzy')
    ambient_source = ambient.source_of('std_msgs/msg/Float32')
    assert ambient_source.kind == 'msg'
    assert ambient_source.package == 'std_msgs'

    hermetic = msgs.repository([], 'jazzy', hermetic=True)
    hermetic_source = hermetic.source_of('std_msgs/msg/Float32')
    assert hermetic_source.kind == 'msg'
    assert hermetic_source.package == 'std_msgs'

    # The shadow carries a different definition, so the recorded hash moves.
    assert ambient_source.sha256 != hermetic_source.sha256

    loaded = Config(
        node='probe',
        topics=(Topic(name='battery', type_name='std_msgs/msg/Float32', direction='pub'),),
    )
    ambient_resolved = bounds.resolve(ambient, ['std_msgs/msg/Float32'])
    hermetic_resolved = bounds.resolve(hermetic, ['std_msgs/msg/Float32'])
    ambient_files = layouts.generate(loaded, ambient_resolved, ambient, 'platformio')
    hermetic_files = layouts.generate(loaded, hermetic_resolved, hermetic, 'platformio')

    assert ambient_files['library.json'] != hermetic_files['library.json']


def test_the_vectors_command_resolves_hermetically(capsys, tmp_path, monkeypatch):
    from r2s_gen import cli

    shadow = tmp_path / 'prefix' / 'share'
    write_message(shadow, 'std_msgs/msg/Float32', 'float64 data\n')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path / 'prefix'))

    assert cli.main(['vectors', '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5}']) == 0
    assert capsys.readouterr().out == '00 00 00 00 00 00 f8 3f\n'

    assert (
        cli.main(
            ['vectors', '--type', 'std_msgs/msg/Float32', '--message', '{data: 1.5}', '--hermetic']
        )
        == 0
    )
    assert capsys.readouterr().out == '00 00 c0 3f\n'
