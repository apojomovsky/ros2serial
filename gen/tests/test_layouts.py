# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""
The generate layouts: the exact file set each layout writes, and the generate command.

Covers the G10 output contract: cmake writes the generated pair plus a
CMakeLists static library, arduino writes library.properties plus the pair
under src/, platformio writes library.json plus the pair under src/, every
file names the generator version and the config hash, and unsupported
layouts and compact handshakes fail precisely. The help text is pinned, with
no C++ flag.
"""

import argparse
import re
import subprocess
from dataclasses import replace
from pathlib import Path

import pytest
from r2s_gen import bounds
from r2s_gen import cli
from r2s_gen import config
from r2s_gen import layouts
from r2s_gen import msgs
from r2s_gen import topics
from r2s_gen.config import Action
from r2s_gen.config import Config
from r2s_gen.config import Service
from r2s_gen.config import Topic
from r2s_gen.msgs import MessageError
from r2s_gen.version import __version__
from support import require_checkout
from support import require_core_tree
from support import write_message
from support import write_service

GOLDEN = Path(__file__).parent / 'golden' / 'layouts'


def core_root() -> Path:
    """The core tree here, from the checkout or the installed share."""
    return require_core_tree()


def examples() -> Path:
    """The checkout examples here; an isolated build has none and skips."""
    return require_checkout('examples')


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


def write_config(text, tmp_path):
    path = tmp_path / 'r2s.yaml'
    path.write_text(text, encoding='utf-8')
    return path


def load(text, tmp_path):
    return config.load(write_config(text, tmp_path))


def resolve_for(loaded):
    repository = msgs.MessageRepository()
    roots = [topic.type_name for topic in loaded.topics]
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    return repository, resolved


def digest_for(loaded):
    """The banner digest the generator stamps: the config plus where each type came from."""
    from r2s_gen import actions
    from r2s_gen import services

    repository = msgs.MessageRepository()
    roots = (
        [topic.type_name for topic in loaded.topics]
        + services.roots(loaded)
        + actions.roots(loaded)
    )
    return topics.config_hash(loaded, repository.closure_sources(roots))


def generated(layout, tmp_path, text=POSIX_TEXT):
    loaded = load(text, tmp_path)
    repository, resolved = resolve_for(loaded)
    return loaded, layouts.generate(loaded, resolved, repository, layout)


def test_cmake_layout_names_its_exact_file_set():
    assert layouts.files_for('cmake') == (
        'r2s_generated.h',
        'r2s_generated.c',
        'CMakeLists.txt',
        'r2s_sources.txt',
    )


def test_arduino_layout_names_its_exact_file_set():
    assert layouts.files_for('arduino') == (
        'library.properties',
        'src/r2s_generated.h',
        'src/r2s_generated.c',
        'r2s_sources.txt',
    )


def test_an_unknown_layout_names_the_supported_ones():
    with pytest.raises(MessageError) as caught:
        layouts.files_for('zephyr')

    assert str(caught.value) == (
        "--layout: unknown layout 'zephyr'; use one of: arduino, cmake, platformio"
    )


def test_generate_writes_exactly_the_cmake_file_set(tmp_path):
    _, files = generated('cmake', tmp_path)

    assert sorted(files) == sorted(layouts.files_for('cmake'))


def test_generate_writes_exactly_the_arduino_file_set(tmp_path):
    _, files = generated('arduino', tmp_path)

    assert sorted(files) == sorted(layouts.files_for('arduino'))


def test_both_layouts_share_the_same_generated_pair(tmp_path):
    _, cmake_files = generated('cmake', tmp_path)
    _, arduino_files = generated('arduino', tmp_path)

    assert arduino_files['src/r2s_generated.h'] == cmake_files['r2s_generated.h']
    assert arduino_files['src/r2s_generated.c'] == cmake_files['r2s_generated.c']


def test_generate_is_byte_identical_run_to_run(tmp_path):
    _, first = generated('cmake', tmp_path)
    _, second = generated('cmake', tmp_path)

    assert first == second


def test_every_file_names_the_version_and_the_config_hash(tmp_path):
    loaded, files = generated('cmake', tmp_path)
    digest = digest_for(loaded)

    assert len(digest) == 16
    for name, text in files.items():
        assert f'r2s-gen {__version__}' in text, name
        assert digest in text, name


def test_the_config_hash_moves_with_the_config(tmp_path):
    loaded, _ = generated('cmake', tmp_path)
    renamed, _ = generated('cmake', tmp_path, POSIX_TEXT.replace('node: r2s_posix', 'node: other'))

    assert topics.config_hash(loaded) != topics.config_hash(renamed)


def _hash_base() -> Config:
    """One entry in every hashed section: a topic, a service and an action."""
    return Config(
        node='r2s_posix',
        topics=(Topic(name='battery', type_name='std_msgs/msg/Float32', direction='pub'),),
        services=(Service(name='reset', type_name='demo_srvs/srv/Spin', role='server'),),
        actions=(Action(name='spin', type_name='demo_msgs/action/Spin'),),
    )


def _retitle(base: Config) -> Config:
    """Rename the base topic, keeping its type and direction."""
    return replace(base, topics=(replace(base.topics[0], name='charge'),))


def _retype_topic(base: Config) -> Config:
    """Give the base topic another type, keeping its name."""
    return replace(base, topics=(replace(base.topics[0], type_name='std_msgs/msg/UInt32'),))


def _reverse_topic(base: Config) -> Config:
    """Subscribe the base topic instead of publishing it."""
    return replace(base, topics=(replace(base.topics[0], direction='sub'),))


def _reliable_topic(base: Config) -> Config:
    """Ask for reliable delivery on the base topic."""
    return replace(base, topics=(replace(base.topics[0], qos='reliable'),))


def _narrow_topic(base: Config) -> Config:
    """Narrow float64 fields on the base topic."""
    return replace(base, topics=(replace(base.topics[0], narrow_float64=True),))


def _extra_topic(base: Config) -> Config:
    """Add a second topic beside the base one."""
    extra = Topic(name='cmd_vel', type_name='geometry_msgs/msg/Twist', direction='sub')
    return replace(base, topics=(*base.topics, extra))


def _no_topics(base: Config) -> Config:
    """Drop the base topic, leaving its services behind."""
    return replace(base, topics=())


def _rename_service(base: Config) -> Config:
    """Rename the base service, keeping its type and role."""
    return replace(base, services=(replace(base.services[0], name='wipe'),))


def _retype_service(base: Config) -> Config:
    """Give the base service another type, keeping its name."""
    return replace(base, services=(replace(base.services[0], type_name='std_srvs/srv/Trigger'),))


def _client_service(base: Config) -> Config:
    """Call the base service instead of serving it."""
    return replace(base, services=(replace(base.services[0], role='client'),))


def _extra_service(base: Config) -> Config:
    """Add a second service beside the base one."""
    extra = Service(name='wipe', type_name='std_srvs/srv/Trigger', role='client')
    return replace(base, services=(*base.services, extra))


def _no_services(base: Config) -> Config:
    """Drop the base service, keeping its topics behind."""
    return replace(base, services=())


def _rename_action(base: Config) -> Config:
    """Rename the base action, keeping its type."""
    return replace(base, actions=(replace(base.actions[0], name='turn'),))


def _retype_action(base: Config) -> Config:
    """Give the base action another type, keeping its name."""
    return replace(base, actions=(replace(base.actions[0], type_name='demo_msgs/action/Turn'),))


def _extra_action(base: Config) -> Config:
    """Add a second action beside the base one."""
    extra = Action(name='turn', type_name='demo_msgs/action/Turn')
    return replace(base, actions=(*base.actions, extra))


def _no_actions(base: Config) -> Config:
    """Drop the base action, keeping its topics behind."""
    return replace(base, actions=())


@pytest.mark.parametrize(
    'mutate',
    [
        lambda base: replace(base, node='other'),
        lambda base: replace(base, distro='rolling'),
        lambda base: replace(base, handshake='compact'),
        lambda base: replace(base, tier='S'),
        lambda base: replace(base, features=('time',)),
        _retitle,
        _retype_topic,
        _reverse_topic,
        _reliable_topic,
        _narrow_topic,
        _extra_topic,
        _no_topics,
        _rename_service,
        _retype_service,
        _client_service,
        _extra_service,
        _no_services,
        _rename_action,
        _retype_action,
        _extra_action,
        _no_actions,
        lambda base: replace(base, bounds={'std_msgs/msg/String.data': 8}),
        lambda base: replace(base, max_frame=128),
    ],
    ids=[
        'node',
        'distro',
        'handshake',
        'tier',
        'features',
        'topic-name',
        'topic-type',
        'topic-direction',
        'topic-qos',
        'topic-narrow-float64',
        'topic-added',
        'topic-removed',
        'service-name',
        'service-type',
        'service-role',
        'service-added',
        'service-removed',
        'action-name',
        'action-type',
        'action-added',
        'action-removed',
        'bounds',
        'max-frame',
    ],
)
def test_the_config_hash_moves_with_every_field(mutate):
    base = _hash_base()

    assert topics.config_hash(mutate(base)) != topics.config_hash(base)


def _generate_help(monkeypatch) -> str:
    """The generate help at a fixed width, so the golden pins every line."""
    monkeypatch.setenv('COLUMNS', '80')
    parser = cli.build_parser()
    subparsers = next(
        action for action in parser._actions if isinstance(action, argparse._SubParsersAction)
    )
    return subparsers.choices['generate'].format_help()


def test_generate_help_is_pinned_and_names_no_cpp(monkeypatch):
    help_text = _generate_help(monkeypatch)

    assert '--cpp' not in help_text
    assert help_text == (GOLDEN / 'generate_help.txt').read_text(encoding='utf-8')


def test_the_cpp_flag_is_not_accepted(tmp_path, capsys):
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(POSIX_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--cpp',
            ]
        )
        == 2
    )
    assert 'unrecognized arguments: --cpp' in capsys.readouterr().err


def test_no_assert_remains_in_the_generator_package():
    """Asserts vanish under -O, so every guard raises instead: none remain."""
    root = Path(layouts.__file__).resolve().parent
    offenders = sorted(
        f'{path.relative_to(root.parent)}:{number}'
        for path in root.rglob('*.py')
        for number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1)
        if re.match(r'\s*assert(\s|\(|$)', line)
    )

    assert offenders == []


def test_a_compact_handshake_is_rejected_precisely(tmp_path):
    path = write_config(
        POSIX_TEXT.replace('node: r2s_posix', 'node: r2s_posix\nhandshake: compact'), tmp_path
    )
    loaded = config.load(path)
    repository, resolved = resolve_for(loaded)

    with pytest.raises(MessageError) as caught:
        layouts.generate(loaded, resolved, repository, 'cmake', source=str(path))

    assert str(caught.value) == (
        f'{path}: compact handshakes need the node map, which generate does not emit yet; '
        'use handshake: full'
    )


def test_the_generate_command_writes_the_cmake_layout(tmp_path, capsys):
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(POSIX_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
            ]
        )
        == 0
    )
    assert sorted(path.name for path in out.iterdir()) == [
        'CMakeLists.txt',
        'r2s_generated.c',
        'r2s_generated.h',
        'r2s_sources.txt',
    ]


def test_generate_from_two_absolute_directories_is_byte_identical(tmp_path):
    first = tmp_path / 'first-checkout'
    second = tmp_path / 'second-checkout'
    first.mkdir()
    second.mkdir()
    (first / 'r2s.yaml').write_text(POSIX_TEXT, encoding='utf-8')
    (second / 'r2s.yaml').write_text(POSIX_TEXT, encoding='utf-8')
    first_out = tmp_path / 'first-out'
    second_out = tmp_path / 'second-out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(first / 'r2s.yaml'),
                '--out',
                str(first_out),
                '--layout',
                'cmake',
            ]
        )
        == 0
    )
    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(second / 'r2s.yaml'),
                '--out',
                str(second_out),
                '--layout',
                'cmake',
            ]
        )
        == 0
    )

    first_files = {path.name: path.read_bytes() for path in sorted(first_out.iterdir())}
    second_files = {path.name: path.read_bytes() for path in sorted(second_out.iterdir())}
    assert first_files == second_files
    header = (first_out / 'r2s_generated.h').read_text(encoding='utf-8')
    assert str(first) not in header
    assert 'from r2s.yaml (config ' in header.splitlines()[0]


def test_generate_source_root_names_a_relative_path(tmp_path):
    package = tmp_path / 'pkg' / 'fw'
    package.mkdir(parents=True)
    (package / 'r2s.yaml').write_text(POSIX_TEXT, encoding='utf-8')
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(package / 'r2s.yaml'),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--source-root',
                str(tmp_path / 'pkg'),
            ]
        )
        == 0
    )

    header = (out / 'r2s_generated.h').read_text(encoding='utf-8')
    assert 'from fw/r2s.yaml (config ' in header.splitlines()[0]
    assert str(tmp_path) not in header


def test_generate_source_label_overrides_the_path(tmp_path):
    path = write_config(POSIX_TEXT, tmp_path)
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(path),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--source-root',
                str(tmp_path),
                '--source-label',
                'fw/r2s.yaml',
            ]
        )
        == 0
    )

    header = (out / 'r2s_generated.h').read_text(encoding='utf-8')
    assert 'from fw/r2s.yaml (config ' in header.splitlines()[0]
    assert str(tmp_path) not in header
    wrapper = (out / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert 'from fw/r2s.yaml (config ' in wrapper.splitlines()[0]


def test_generate_empty_source_names_fall_back_to_the_basename(tmp_path):
    path = write_config(POSIX_TEXT, tmp_path)
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(path),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--source-root',
                '',
                '--source-label',
                '',
            ]
        )
        == 0
    )

    header = (out / 'r2s_generated.h').read_text(encoding='utf-8')
    assert 'from r2s.yaml (config ' in header.splitlines()[0]
    assert str(tmp_path) not in header


def test_generate_hostile_source_label_stays_inside_the_comment(tmp_path):
    path = write_config(POSIX_TEXT, tmp_path)
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(path),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--source-label',
                'x */ \n /* injected',
            ]
        )
        == 0
    )

    header = (out / 'r2s_generated.h').read_text(encoding='utf-8')
    assert header.splitlines()[0].endswith('do not edit. */')
    wrapper = (out / 'CMakeLists.txt').read_text(encoding='utf-8')
    assert wrapper.splitlines()[0].endswith('do not edit.')
    assert 'x * /' in wrapper
    build = tmp_path / 'hostile'
    build.mkdir()
    completed = run_encode(
        build,
        header,
        (out / 'r2s_generated.c').read_text(encoding='utf-8'),
        layouts.build_defines(header),
    )

    assert completed.returncode == 0


SERVICE_TEXT = """\
node: r2s_svc
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
services:
  - name: reset
    type: demo_srvs/srv/Spin
    role: server
bounds:
  demo_srvs/srv/Spin_Response.sequence: 4
"""

SPIN_TEXT = 'int32 order\n---\nint32[] sequence\n'


ACTION_TEXT = """\
node: r2s_spin
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
actions:
  - name: spin
    type: demo_msgs/action/Spin
"""

SPIN_ACTION_TEXT = 'int32 order\n---\nint32 sequence\n---\nint32 partial\n'


def write_action(root, type_name, text):
    package, _, name = type_name.partition('/action/')
    path = root / package / 'action' / f'{name}.action'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    return path


def test_the_generate_command_resolves_action_roots(tmp_path, capsys):
    write_action(tmp_path / 'messages', 'demo_msgs/action/Spin', SPIN_ACTION_TEXT)
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(ACTION_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--msg-path',
                str(tmp_path / 'messages'),
            ]
        )
        == 0
    )
    header = (out / 'r2s_generated.h').read_text(encoding='utf-8')
    source = (out / 'r2s_generated.c').read_text(encoding='utf-8')
    assert 'demo_msgs__action__Spin_Goal' in header
    assert 'spin' in source


def test_the_generate_command_resolves_service_roots(tmp_path, capsys):
    write_service(tmp_path / 'messages', 'demo_srvs/srv/Spin', SPIN_TEXT)
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(SERVICE_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--msg-path',
                str(tmp_path / 'messages'),
            ]
        )
        == 0
    )
    header = (out / 'r2s_generated.h').read_text(encoding='utf-8')
    source = (out / 'r2s_generated.c').read_text(encoding='utf-8')
    assert 'demo_srvs__srv__Spin_Request' in header
    assert 'reset' in source


DEP_TEXT = """\
node: r2s_dep
topics:
  - name: battery
    type: std_msgs/msg/Float32
    direction: pub
services:
  - name: reset
    type: demo_srvs/srv/Spin
    role: server
actions:
  - name: spin
    type: demo_msgs/action/Spin
"""

DEP_SRV_TEXT = 'demo_msgs/msg/Nested reading\n---\nint32 result\n'
DEP_NESTED_TEXT = 'int32 value\n'


def _split_tokens(fragment):
    """Split a depfile fragment on unescaped spaces, unescaping each token."""
    tokens, current, escaped = [], '', False
    for char in fragment:
        if escaped:
            current += char
            escaped = False
        elif char == '\\':
            escaped = True
        elif char == ' ':
            if current:
                tokens.append(current)
                current = ''
        else:
            current += char
    if current:
        tokens.append(current)
    return tokens


def split_depfile(text):
    """Split a depfile into its target and dependency token lists."""
    line = text.strip()
    split_at, escaped = None, False
    for index, char in enumerate(line):
        if escaped:
            escaped = False
        elif char == '\\':
            escaped = True
        elif char == ':':
            split_at = index
            break
    assert split_at is not None
    return _split_tokens(line[:split_at]), _split_tokens(line[split_at + 1 :])


def test_the_generate_command_writes_a_depfile_naming_every_input(tmp_path, capsys):
    messages = tmp_path / 'messages'
    write_message(messages, 'demo_msgs/msg/Nested', DEP_NESTED_TEXT)
    write_service(messages, 'demo_srvs/srv/Spin', DEP_SRV_TEXT)
    write_action(tmp_path / 'messages', 'demo_msgs/action/Spin', SPIN_ACTION_TEXT)
    out = tmp_path / 'out'
    depfile = tmp_path / 'out.d'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(DEP_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--msg-path',
                str(messages),
                '--depfile',
                str(depfile),
            ]
        )
        == 0
    )

    targets, deps = split_depfile(depfile.read_text(encoding='utf-8'))
    assert sorted(targets) == sorted(str(out / name) for name in layouts.files_for('cmake'))
    for name in (
        tmp_path / 'r2s.yaml',
        messages / 'demo_srvs' / 'srv' / 'Spin.srv',
        messages / 'demo_msgs' / 'action' / 'Spin.action',
        messages / 'demo_msgs' / 'msg' / 'Nested.msg',
    ):
        assert str(name) in deps
    assert len(deps) == len(set(deps))


def test_the_generate_command_escapes_depfile_paths_with_spaces(tmp_path, capsys):
    messages = tmp_path / 'my msgs'
    write_message(messages, 'demo_msgs/msg/Nested', DEP_NESTED_TEXT)
    write_service(messages, 'demo_srvs/srv/Spin', DEP_SRV_TEXT)
    write_action(messages, 'demo_msgs/action/Spin', SPIN_ACTION_TEXT)
    out = tmp_path / 'out'
    depfile = tmp_path / 'out.d'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(DEP_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--msg-path',
                str(messages),
                '--depfile',
                str(depfile),
            ]
        )
        == 0
    )

    text = depfile.read_text(encoding='utf-8')
    assert 'my\\ msgs' in text
    _, deps = split_depfile(text)
    assert str(messages / 'demo_msgs' / 'msg' / 'Nested.msg') in deps


def test_the_generate_command_escapes_depfile_hash_and_colon(tmp_path, capsys):
    messages = tmp_path / 'my#msgs:1'
    write_message(messages, 'demo_msgs/msg/Nested', DEP_NESTED_TEXT)
    write_service(messages, 'demo_srvs/srv/Spin', DEP_SRV_TEXT)
    write_action(messages, 'demo_msgs/action/Spin', SPIN_ACTION_TEXT)
    out = tmp_path / 'out'
    depfile = tmp_path / 'out.d'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(DEP_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
                '--msg-path',
                str(messages),
                '--depfile',
                str(depfile),
            ]
        )
        == 0
    )

    text = depfile.read_text(encoding='utf-8')
    assert 'my\\#msgs\\:1' in text
    _, deps = split_depfile(text)
    assert str(messages / 'demo_msgs' / 'msg' / 'Nested.msg') in deps


def test_the_generate_command_writes_no_depfile_by_default(tmp_path, capsys):
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(POSIX_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
            ]
        )
        == 0
    )

    assert list(tmp_path.glob('*.d')) == []


def test_the_generate_command_rejects_an_unknown_layout(tmp_path, capsys):
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config(POSIX_TEXT, tmp_path)),
                '--out',
                str(out),
                '--layout',
                'zephyr',
            ]
        )
        == 1
    )
    assert "--layout: unknown layout 'zephyr'" in capsys.readouterr().err


def test_platformio_layout_names_its_exact_file_set():
    assert layouts.files_for('platformio') == (
        'library.json',
        'src/r2s_generated.h',
        'src/r2s_generated.c',
        'r2s_sources.txt',
    )


def test_generate_writes_exactly_the_platformio_file_set(tmp_path):
    _, files = generated('platformio', tmp_path)

    assert sorted(files) == sorted(layouts.files_for('platformio'))


def test_all_layouts_share_the_same_generated_pair(tmp_path):
    _, cmake_files = generated('cmake', tmp_path)
    _, arduino_files = generated('arduino', tmp_path)
    _, platformio_files = generated('platformio', tmp_path)

    assert platformio_files['src/r2s_generated.h'] == cmake_files['r2s_generated.h']
    assert platformio_files['src/r2s_generated.c'] == cmake_files['r2s_generated.c']
    assert arduino_files['src/r2s_generated.h'] == cmake_files['r2s_generated.h']
    assert arduino_files['src/r2s_generated.c'] == cmake_files['r2s_generated.c']


def test_the_platformio_manifest_names_the_node_and_the_toolchain(tmp_path):
    import json

    _, files = generated('platformio', tmp_path)

    manifest = json.loads(files['library.json'])
    assert set(manifest) == {
        'generated',
        'name',
        'version',
        'description',
        'keywords',
        'repository',
        'authors',
        'license',
        'frameworks',
        'platforms',
        'headers',
        'build',
    }
    assert manifest['name'] == 'r2s_posix'
    assert manifest['version'] == __version__
    assert manifest['frameworks'] == 'arduino'
    assert manifest['platforms'] == ['atmelavr', 'espressif32']
    assert manifest['headers'] == 'r2s_generated.h'
    assert manifest['license'] == 'MIT'


def test_the_platformio_manifest_carries_the_build_flags(tmp_path):
    import json

    _, files = generated('platformio', tmp_path)

    manifest = json.loads(files['library.json'])
    assert manifest['build']['flags'] == [
        f'-D{define}' for define in layouts.build_defines(files['src/r2s_generated.h'])
    ]


def test_every_platformio_file_names_the_version_and_the_config_hash(tmp_path):
    loaded, files = generated('platformio', tmp_path)
    digest = digest_for(loaded)

    assert len(digest) == 16
    for name, text in files.items():
        assert f'r2s-gen {__version__}' in text, name
        assert digest in text, name


def test_the_platformio_library_json_matches_the_golden(tmp_path):
    config_path = examples() / 'cmake_minimal' / 'r2s.yaml'
    loaded = config.load(config_path)
    repository = msgs.MessageRepository()
    roots = [topic.type_name for topic in loaded.topics]
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    files = layouts.generate(loaded, resolved, repository, 'platformio', source=config_path.name)

    assert files['library.json'] == (GOLDEN / 'library.json').read_text(encoding='utf-8')


def configure_lib(tmp_path, files):
    """Configure the cmake layout against the in-tree core, returning the result."""
    source = tmp_path / 'lib'
    for name, text in files.items():
        path = source / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding='utf-8')
    core = f'-DR2S_CORE_DIR={core_root()}'
    return subprocess.run(
        ['cmake', '-S', str(source), '-B', str(tmp_path / 'build'), core],
        capture_output=True,
        text=True,
    )


def test_the_cmake_layout_builds_as_a_static_library(tmp_path):
    _, files = generated('cmake', tmp_path)

    configured = configure_lib(tmp_path, files)
    assert configured.returncode == 0, configured.stderr
    built = subprocess.run(
        ['cmake', '--build', str(tmp_path / 'build')], capture_output=True, text=True
    )
    assert built.returncode == 0, built.stderr
    assert list((tmp_path / 'build').glob('libr2s_generated.a'))


def test_the_cmake_layout_rejects_a_malformed_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    broken = files['r2s_generated.h'].replace(
        '#define R2S_TOPIC_MAX_COUNT 17u', '#define R2S_TOPIC_MAX_COUNT 17'
    )
    assert broken != files['r2s_generated.h']

    configured = configure_lib(tmp_path, dict(files, **{'r2s_generated.h': broken}))

    assert configured.returncode != 0
    assert 'malformed topic limit' in configured.stderr


def test_the_cmake_layout_rejects_a_valueless_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    broken = files['r2s_generated.h'].replace(
        '#define R2S_TOPIC_MAX_COUNT 17u', '#define R2S_TOPIC_MAX_COUNT'
    )
    assert broken != files['r2s_generated.h']

    configured = configure_lib(tmp_path, dict(files, **{'r2s_generated.h': broken}))

    assert configured.returncode != 0
    assert 'malformed topic limit' in configured.stderr


def test_the_cmake_layout_accepts_tab_separated_limits(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    tabbed = files['r2s_generated.h']
    for name in ('R2S_MAX_FRAME', 'R2S_MAX_NEST', 'R2S_TOPIC_MAX_COUNT'):
        tabbed = re.sub(rf'^#define {name} ', f'#define {name}\t', tabbed, flags=re.MULTILINE)
    assert tabbed != files['r2s_generated.h']

    configured = configure_lib(tmp_path, dict(files, **{'r2s_generated.h': tabbed}))

    assert configured.returncode == 0, configured.stderr


def test_the_cmake_layout_rejects_a_tab_separated_valueless_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    broken = files['r2s_generated.h'].replace(
        '#define R2S_TOPIC_MAX_COUNT 17u', '#define R2S_TOPIC_MAX_COUNT\t'
    )
    assert broken != files['r2s_generated.h']

    configured = configure_lib(tmp_path, dict(files, **{'r2s_generated.h': broken}))

    assert configured.returncode != 0
    assert 'malformed topic limit' in configured.stderr


def test_the_arduino_properties_name_the_node_and_the_toolchain(tmp_path):
    _, files = generated('arduino', tmp_path)

    properties = files['library.properties']
    assert 'name=r2s_posix' in properties.splitlines()
    assert 'architectures=avr,esp32' in properties.splitlines()


@pytest.mark.parametrize('layout', ['cmake', 'arduino', 'platformio'])
def test_an_empty_topic_list_is_an_error_in_every_layout(tmp_path, layout):
    loaded = Config(node='r2s_posix', topics=(), bounds={})
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, [])

    with pytest.raises(MessageError) as caught:
        layouts.generate(loaded, resolved, repository, layout)

    assert str(caught.value) == (
        'r2s.yaml: topics: a node with no topics has nothing to announce; add at least one topic'
    )


def test_the_generate_command_rejects_an_empty_topic_list(tmp_path, capsys):
    out = tmp_path / 'out'

    assert (
        cli.main(
            [
                'generate',
                '--config',
                str(write_config('node: r2s_posix\ntopics: []\n', tmp_path)),
                '--out',
                str(out),
                '--layout',
                'cmake',
            ]
        )
        == 1
    )
    assert 'a node with no topics has nothing to announce' in capsys.readouterr().err


def test_the_cmake_example_matches_the_generator(tmp_path):
    config_path = examples() / 'cmake_minimal' / 'r2s.yaml'
    loaded = config.load(config_path)
    repository = msgs.MessageRepository()
    roots = [topic.type_name for topic in loaded.topics]
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    files = layouts.generate(loaded, resolved, repository, 'cmake', source=config_path.name)

    for name, text in files.items():
        assert text == (examples() / 'cmake_minimal' / 'lib' / name).read_text(encoding='utf-8'), (
            name
        )


def test_the_arduino_example_matches_the_generator(tmp_path):
    # The Arduino example declares its topics at runtime, so it has no
    # r2s.yaml and no generated output to pin. The arduino layout's
    # generated pair is the cmake layout's pair, so the cmake example
    # covers both layouts' bytes.
    config_path = examples() / 'cmake_minimal' / 'r2s.yaml'
    loaded = config.load(config_path)
    repository = msgs.MessageRepository()
    roots = [topic.type_name for topic in loaded.topics]
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    files = layouts.generate(loaded, resolved, repository, 'arduino', source=config_path.name)

    for name in ('src/r2s_generated.h', 'src/r2s_generated.c'):
        assert files[name] == (examples() / 'cmake_minimal' / 'lib' / Path(name).name).read_text(
            encoding='utf-8'
        ), name


def test_the_arduino_layout_names_the_node_and_the_config(tmp_path):
    config_path = examples() / 'cmake_minimal' / 'r2s.yaml'
    loaded = config.load(config_path)
    repository = msgs.MessageRepository()
    roots = [topic.type_name for topic in loaded.topics]
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    files = layouts.generate(loaded, resolved, repository, 'arduino', source=config_path.name)

    assert files['library.properties'] == (GOLDEN / 'library.properties').read_text(
        encoding='utf-8'
    )


def test_build_defines_names_the_codec_flag_and_limits(tmp_path):
    _, files = generated('cmake', tmp_path)

    assert layouts.build_defines(files['r2s_generated.h']) == [
        'R2S_WITH_CODEC',
        'R2S_MAX_FRAME=52',
        'R2S_MAX_NEST=2',
    ]


def test_build_defines_carries_the_raised_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')

    assert layouts.build_defines(files['r2s_generated.h'])[-1] == 'R2S_TOPIC_MAX_COUNT=17'


def test_build_defines_rejects_a_header_without_the_frame_limit(tmp_path):
    _, files = generated('cmake', tmp_path)
    broken = files['r2s_generated.h'].replace(
        '#define R2S_MAX_FRAME 52u', '#define R2S_MAX_FRAME 52'
    )

    with pytest.raises(MessageError) as caught:
        layouts.build_defines(broken)

    assert str(caught.value) == 'r2s_generated.h: no R2S_MAX_FRAME limit; regenerate the sources'


def test_build_defines_rejects_a_header_without_the_nest_limit(tmp_path):
    _, files = generated('cmake', tmp_path)
    broken = files['r2s_generated.h'].replace('#define R2S_MAX_NEST 2u', '#define R2S_MAX_NEST 2')

    with pytest.raises(MessageError) as caught:
        layouts.build_defines(broken)

    assert str(caught.value) == 'r2s_generated.h: no R2S_MAX_NEST limit; regenerate the sources'


def test_build_defines_rejects_a_malformed_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    broken = files['r2s_generated.h'].replace(
        '#define R2S_TOPIC_MAX_COUNT 17u', '#define R2S_TOPIC_MAX_COUNT 17'
    )

    with pytest.raises(MessageError) as caught:
        layouts.build_defines(broken)

    assert (
        str(caught.value)
        == 'r2s_generated.h: no R2S_TOPIC_MAX_COUNT limit; regenerate the sources'
    )


def test_build_defines_rejects_a_valueless_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    broken = files['r2s_generated.h'].replace(
        '#define R2S_TOPIC_MAX_COUNT 17u', '#define R2S_TOPIC_MAX_COUNT'
    )

    with pytest.raises(MessageError) as caught:
        layouts.build_defines(broken)

    assert (
        str(caught.value)
        == 'r2s_generated.h: no R2S_TOPIC_MAX_COUNT limit; regenerate the sources'
    )


def test_build_defines_accepts_tab_separated_limits(tmp_path):
    _, files = generated('cmake', tmp_path)
    tabbed = (
        files['r2s_generated.h']
        .replace('#define R2S_MAX_FRAME 52u', '#define R2S_MAX_FRAME\t52u')
        .replace('#define R2S_MAX_NEST 2u', '#define R2S_MAX_NEST\t2u')
    )
    assert tabbed != files['r2s_generated.h']

    assert layouts.build_defines(tabbed) == [
        'R2S_WITH_CODEC',
        'R2S_MAX_FRAME=52',
        'R2S_MAX_NEST=2',
    ]


def test_build_defines_rejects_a_tab_separated_valueless_topic_limit(tmp_path):
    loaded = Config(
        node='wide',
        topics=tuple(
            Topic(name=f't{i}', type_name='std_msgs/msg/Float32', direction='pub')
            for i in range(17)
        ),
        bounds={},
    )
    repository = msgs.MessageRepository()
    resolved = bounds.resolve(repository, ['std_msgs/msg/Float32'])
    files = layouts.generate(loaded, resolved, repository, 'cmake')
    broken = files['r2s_generated.h'].replace(
        '#define R2S_TOPIC_MAX_COUNT 17u', '#define R2S_TOPIC_MAX_COUNT\t'
    )
    assert broken != files['r2s_generated.h']

    with pytest.raises(MessageError) as caught:
        layouts.build_defines(broken)

    assert (
        str(caught.value)
        == 'r2s_generated.h: no R2S_TOPIC_MAX_COUNT limit; regenerate the sources'
    )


def test_the_posix_build_mirrors_the_malformed_topic_limit_guard():
    text = (require_checkout('ports', 'posix', 'CMakeLists.txt')).read_text(encoding='utf-8')

    assert (
        'file(STRINGS src/r2s_generated.h R2S_MAX_FRAME_LINE '
        'REGEX "^#define R2S_MAX_FRAME[ \\t]+[0-9]+u$")' in text
    )
    assert (
        'file(STRINGS src/r2s_generated.h R2S_TOPIC_MAX_COUNT_ANY '
        'REGEX "^#define R2S_TOPIC_MAX_COUNT([ \\t]|$)")' in text
    )
    assert 'if(R2S_TOPIC_MAX_COUNT_ANY AND NOT R2S_TOPIC_MAX_COUNT_LINE)' in text
    assert 'message(FATAL_ERROR "r2s_generated.h names a malformed topic limit")' in text


ENCODE_MAIN = """\
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "r2s_generated.h"

uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
    (void)buf;
    (void)max;
    return 0u;
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
    (void)buf;
    (void)len;
}

uint16_t r2s_port_tx_free(void)
{
    return 0xFFFFu;
}

uint32_t r2s_port_tick(void)
{
    return 0u;
}

void r2s_on_cmd_vel(const geometry_msgs__msg__Twist *msg)
{
    (void)msg;
}

int main(void)
{
    geometry_msgs__msg__Twist msg;
    static uint8_t buf[128];
    r2s_codec_out_t out = {buf, sizeof buf, 0u, 0u};
    uint8_t field = 0xFFu;
    int8_t rc;

    memset(&msg, 0, sizeof msg);
    msg.linear.x = 1.0;
    rc = r2s_codec_encode(&r2s_generated_table, R2S_TOPIC_CMD_VEL_TYPE, &msg, 0u, &out, &field);
    printf("rc=%d len=%u field=%u\\n", rc, out.len, field);
    return rc == 0 ? 0 : 1;
}
"""


def run_encode(tmp_path, header, source, defines):
    """Compile the pair with the core and run the nested Twist encode."""
    (tmp_path / 'r2s_generated.h').write_text(header, encoding='utf-8')
    (tmp_path / 'r2s_generated.c').write_text(source, encoding='utf-8')
    (tmp_path / 'encode_main.c').write_text(ENCODE_MAIN, encoding='utf-8')
    core_sources = [
        str(path)
        for path in sorted((core_root() / 'src').glob('*.c'))
        if path.name != 'test_reset.c'
    ]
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
            str(core_root() / 'include'),
        ]
        + [f'-D{define}' for define in defines]
        + core_sources
        + [
            str(tmp_path / 'r2s_generated.c'),
            str(tmp_path / 'encode_main.c'),
            '-o',
            str(tmp_path / 'encode_main'),
        ],
        capture_output=True,
        text=True,
    )
    assert compiled.returncode == 0, compiled.stderr
    return subprocess.run([str(tmp_path / 'encode_main')], capture_output=True, text=True)


def test_the_defines_make_the_nested_twist_encode_succeed(tmp_path):
    _, files = generated('cmake', tmp_path)
    defines = layouts.build_defines(files['r2s_generated.h'])

    completed = run_encode(tmp_path, files['r2s_generated.h'], files['r2s_generated.c'], defines)

    assert completed.returncode == 0, completed.stdout
    assert 'len=48' in completed.stdout


def test_the_encode_fails_without_the_defines(tmp_path):
    _, files = generated('cmake', tmp_path)
    # The frame limit is a build input no build may omit (#640), so it rides
    # along alone: the nesting and codec defines stay out, and their absence
    # is what this test pins as the reason the nested encode fails.
    limit = [
        define
        for define in layouts.build_defines(files['r2s_generated.h'])
        if define.startswith('R2S_MAX_FRAME')
    ]

    completed = run_encode(tmp_path, files['r2s_generated.h'], files['r2s_generated.c'], limit)

    assert completed.returncode != 0
    assert 'rc=-2' in completed.stdout
