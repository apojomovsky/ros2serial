# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Wire frame sizing: R2S_MAX_FRAME covers every frame the config can move.

One test per channel whose frame the old topic-only sizing missed: a
service request, a service response, a long-named service declare, an
action goal, an action result and an action feedback. Each config keeps
one small Bool topic, so every expected value below is the hand-computed
frame for the named channel: its fixed header bytes, the payload the
bounds allow, and the four framing bytes around both.
"""

from pathlib import Path

import pytest
from r2s_gen import actions
from r2s_gen import bounds
from r2s_gen import config
from r2s_gen import msgs
from r2s_gen import services
from r2s_gen import topics
from r2s_gen import wire
from r2s_gen.msgs import MessageError
from support import deep_resolved

TOPIC_TEXT = """\
node: wire_check
topics:
  - name: t
    type: std_msgs/msg/Bool
    direction: pub
"""


def write_action(root: Path, type_name: str, text: str) -> Path:
    """Write `text` as the definition of the action `type_name`."""
    package, _, name = type_name.partition('/action/')
    path = root / package / 'action' / f'{name}.action'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    return path


def load(tmp_path: Path, extra: str, idl) -> config.Config:
    """Load the topic-plus-channel config after writing its throwaway IDL."""
    root = tmp_path / 'messages'
    idl(root)
    path = tmp_path / 'r2s.yaml'
    path.write_text(TOPIC_TEXT + extra, encoding='utf-8')
    return config.load(path)


def build_loaded(loaded: config.Config, tmp_path: Path):
    """Resolve and build the topic table, the way `generate` does."""
    repository = msgs.MessageRepository(msg_paths=[tmp_path / 'messages'], distro='jazzy')
    roots = (
        [topic.type_name for topic in loaded.topics]
        + services.roots(loaded)
        + actions.roots(loaded)
    )
    resolved = bounds.resolve(repository, roots, bounds=dict(loaded.bounds))
    return topics.build(loaded, resolved, repository)


def test_a_service_request_sizes_the_frame(tmp_path):
    # covers: FRM-9
    from support import write_service

    loaded = load(
        tmp_path,
        'services:\n'
        '  - name: big\n'
        '    type: demo_srvs/srv/Big\n'
        '    role: server\n'
        'bounds:\n'
        '  demo_srvs/srv/Big_Request.text: 200\n',
        lambda root: write_service(root, 'demo_srvs/srv/Big', 'string text\n---\nint32 code\n'),
    )
    table = build_loaded(loaded, tmp_path)

    # The request carries 2 length bytes and 200 text bytes; the call adds
    # its 4 header bytes and the frame its 4 framing bytes.
    assert table.max_frame == 202 + 4 + 4


def test_a_service_response_sizes_the_frame(tmp_path):
    # covers: FRM-9
    from support import write_service

    loaded = load(
        tmp_path,
        'services:\n'
        '  - name: big\n'
        '    type: demo_srvs/srv/Big\n'
        '    role: server\n'
        'bounds:\n'
        '  demo_srvs/srv/Big_Response.text: 200\n',
        lambda root: write_service(root, 'demo_srvs/srv/Big', 'int32 code\n---\nstring text\n'),
    )
    table = build_loaded(loaded, tmp_path)

    # The response carries 2 length bytes and 200 text bytes; the call adds
    # its 4 header bytes and the frame its 4 framing bytes.
    assert table.max_frame == 202 + 4 + 4


def test_a_long_named_declare_sizes_the_frame(tmp_path):
    # covers: FRM-9
    from support import write_service

    name = 's' * 150
    loaded = load(
        tmp_path,
        f'services:\n  - name: {name}\n    type: demo_srvs/srv/Spin\n    role: server\n',
        lambda root: write_service(root, 'demo_srvs/srv/Spin', 'int32 order\n---\nint32 done\n'),
    )
    table = build_loaded(loaded, tmp_path)

    # The declare carries 11 fixed bytes, the 18-character type name with
    # its 1 length byte, and the 150-character service name with its
    # 2 length bytes; the frame adds its 4 framing bytes.
    assert table.max_frame == 11 + (1 + 18) + (2 + 150) + 4


def test_an_action_goal_sizes_the_frame(tmp_path):
    # covers: FRM-9
    loaded = load(
        tmp_path,
        'actions:\n'
        '  - name: move\n'
        '    type: demo_actions/action/Move\n'
        'bounds:\n'
        '  demo_actions/action/Move_Goal.target: 100\n',
        lambda root: write_action(
            root,
            'demo_actions/action/Move',
            'string target\n---\nint32 code\n---\nint32 progress\n',
        ),
    )
    table = build_loaded(loaded, tmp_path)

    # The goal carries 1 length byte and 100 text bytes; the goal frame
    # adds its 4 header bytes and the frame its 4 framing bytes.
    assert table.max_frame == 101 + 4 + 4


def test_an_action_result_sizes_the_frame(tmp_path):
    # covers: FRM-9
    loaded = load(
        tmp_path,
        'actions:\n'
        '  - name: move\n'
        '    type: demo_actions/action/Move\n'
        'bounds:\n'
        '  demo_actions/action/Move_Result.note: 100\n',
        lambda root: write_action(
            root,
            'demo_actions/action/Move',
            'int32 order\n---\nstring note\n---\nint32 progress\n',
        ),
    )
    table = build_loaded(loaded, tmp_path)

    # The result carries 1 length byte and 100 text bytes; the result frame
    # adds its 4 header bytes and the frame its 4 framing bytes.
    assert table.max_frame == 101 + 4 + 4


def test_a_need_above_the_protocol_limit_is_an_error(tmp_path):
    # covers: FRM-9
    from support import write_service

    loaded = load(
        tmp_path,
        'services:\n'
        '  - name: big\n'
        '    type: demo_srvs/srv/Big\n'
        '    role: server\n'
        'bounds:\n'
        '  demo_srvs/srv/Big_Request.text: 70000\n',
        lambda root: write_service(root, 'demo_srvs/srv/Big', 'string text\n---\nint32 code\n'),
    )

    with pytest.raises(MessageError) as caught:
        build_loaded(loaded, tmp_path)

    # The request carries 3 length bytes and 70000 text bytes; the call adds
    # its 4 header bytes and the frame its 4 framing bytes, past the limit.
    assert str(caught.value) == (
        'r2s.yaml: topics: the configuration needs a max_frame of 70011, '
        'past the protocol limit of 65277; shrink a bound or split the topics'
    )


def test_an_action_feedback_sizes_the_frame(tmp_path):
    # covers: FRM-9
    loaded = load(
        tmp_path,
        'actions:\n'
        '  - name: move\n'
        '    type: demo_actions/action/Move\n'
        'bounds:\n'
        '  demo_actions/action/Move_Feedback.note: 100\n',
        lambda root: write_action(
            root,
            'demo_actions/action/Move',
            'int32 order\n---\nint32 code\n---\nstring note\n',
        ),
    )
    table = build_loaded(loaded, tmp_path)

    # The feedback carries 1 length byte and 100 text bytes; the feedback
    # frame adds its 3 header bytes and the frame its 4 framing bytes.
    assert table.max_frame == 101 + 3 + 4


def test_a_thousand_deep_chain_has_no_wire_size():
    with pytest.raises(MessageError) as caught:
        wire.payload_size(deep_resolved(), 'demo_msgs/msg/Chain0', False, {})

    assert 'nest' in str(caught.value)
