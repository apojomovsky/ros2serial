# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""`make regen` rewrites the stamped files and prints which groups changed."""

from pathlib import Path

import refresh_generated


def test_write_reports_a_new_file_as_changed(tmp_path: Path):
    target = tmp_path / 'sub' / 'out.h'
    assert refresh_generated._write(target, 'text\n') is True
    assert target.read_text(encoding='utf-8') == 'text\n'


def test_write_reports_identical_content_as_unchanged(tmp_path: Path):
    target = tmp_path / 'out.h'
    target.write_text('same\n', encoding='utf-8')
    assert refresh_generated._write(target, 'same\n') is False


def test_write_reports_different_content_as_changed(tmp_path: Path):
    target = tmp_path / 'out.h'
    target.write_text('old\n', encoding='utf-8')
    assert refresh_generated._write(target, 'new\n') is True
    assert target.read_text(encoding='utf-8') == 'new\n'


def test_main_prints_the_groups_that_changed(monkeypatch, capsys):
    """The summary names the changed groups and no other."""
    monkeypatch.setattr(refresh_generated, '_refresh_types', lambda: True)
    monkeypatch.setattr(refresh_generated, '_refresh_actions', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_action_emit', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_descriptors', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_service_emit', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_topics', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_bundle', lambda: True)
    monkeypatch.setattr(refresh_generated, '_refresh_limits', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_layouts', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_example', lambda *args: False)
    monkeypatch.setattr(refresh_generated, '_refresh_custom_example', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_posix', lambda: False)
    assert refresh_generated.main() == 0
    out = capsys.readouterr().out
    assert 'types' in out and 'bundle' in out
    assert 'actions' not in out


def test_main_says_so_when_nothing_changed(monkeypatch, capsys):
    """A no-op regen says it changed nothing."""
    monkeypatch.setattr(refresh_generated, '_refresh_types', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_actions', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_action_emit', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_descriptors', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_service_emit', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_topics', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_bundle', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_limits', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_layouts', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_example', lambda *args: False)
    monkeypatch.setattr(refresh_generated, '_refresh_custom_example', lambda: False)
    monkeypatch.setattr(refresh_generated, '_refresh_posix', lambda: False)
    assert refresh_generated.main() == 0
    assert 'no changes' in capsys.readouterr().out
