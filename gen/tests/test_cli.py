# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The r2s-gen command line: the version command, the refusals, and the docs pointers."""

import argparse

import pytest
from r2s_gen import cli
from r2s_gen.docs import BOUNDS_URL
from r2s_gen.version import PROTOCOL_VERSION
from r2s_gen.version import __version__
from support import write_message


@pytest.fixture(autouse=True)
def _hermetic_ros_env(monkeypatch):
    monkeypatch.delenv('AMENT_PREFIX_PATH', raising=False)
    monkeypatch.delenv('ROS_DISTRO', raising=False)


def test_version_prints_the_generator_version(capsys):
    assert cli.main(['version']) == 0
    assert f'r2s-gen {__version__}' in capsys.readouterr().out


def test_version_prints_the_protocol_version(capsys):
    assert cli.main(['version']) == 0
    assert f'protocol version {PROTOCOL_VERSION}' in capsys.readouterr().out


def test_an_unknown_subcommand_names_itself_and_exits_with_the_usage_code(capsys):
    assert cli.main(['frobnicate']) == 2
    assert 'frobnicate' in capsys.readouterr().err


def test_no_subcommand_exits_with_the_usage_code(capsys):
    assert cli.main([]) == 2
    assert 'usage' in capsys.readouterr().err.lower()


def test_a_bad_input_exits_1_with_one_line(capsys, tmp_path):
    assert cli.main(['types', '--out', str(tmp_path / 'a')]) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert err.count('\n') == 1
    assert 'Traceback' not in err


def test_main_maps_a_subcommand_os_error_to_exit_1(monkeypatch, capsys):
    def _fail(_args):
        raise OSError('disk gone')

    monkeypatch.setattr(cli, '_print_version', _fail)
    assert cli.main(['version']) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert err == 'r2s-gen: error: disk gone\n'


def test_main_maps_a_recursion_error_to_exit_1(monkeypatch, capsys):
    def _fail(_args):
        raise RecursionError('maximum recursion depth exceeded')

    monkeypatch.setattr(cli, '_print_version', _fail)
    assert cli.main(['version']) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert err == 'r2s-gen: error: maximum recursion depth exceeded\n'


def test_a_thousand_deep_chain_reports_one_line(capsys, tmp_path):
    root = tmp_path / 'messages'
    depth = 1000
    for index in range(depth):
        text = f'demo_msgs/msg/Chain{index + 1} child\n' if index < depth - 1 else 'uint8 value\n'
        write_message(root, f'demo_msgs/msg/Chain{index}', text)
    config = tmp_path / 'r2s.yaml'
    config.write_text(
        'node: base_controller\ntopics:\n  - name: chain\n'
        '    type: demo_msgs/msg/Chain0\n    direction: pub\n',
        encoding='utf-8',
    )
    assert cli.main(['check', '--config', str(config), '--msg-path', str(root)]) == 1
    out, err = capsys.readouterr()
    assert out == ''
    assert err.count('\n') == 1
    assert 'Traceback' not in err
    assert 'nest' in err


def test_every_bound_taking_command_points_at_the_bounds_section():
    """A reader who meets a bound in help needs the one page that explains it."""
    parser = cli.build_parser()
    subparsers = next(
        action for action in parser._actions if isinstance(action, argparse._SubParsersAction)
    )

    for name in ('check', 'generate', 'limits', 'types'):
        help_text = subparsers.choices[name].format_help()
        assert BOUNDS_URL in help_text, f'{name} help does not name the bounds section'
