# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The required checks stay the gates the workflows run.

The live ruleset names every check that must pass before a merge. The
tree derives the same names from its workflow files, so a job added in
one place and missed in the other fails the drift gate instead of
silently under-protecting master or blocking every pull request.
"""

import json

import required_checks

EXPECTED = {'core', 'lint', 'plan'}


def write_settings(path, contexts):
    """Write one ruleset-shaped fixture holding these check contexts."""
    payload = {
        'rules': [
            {
                'type': 'required_status_checks',
                'parameters': {'required_status_checks': [{'context': name} for name in contexts]},
            }
        ]
    }
    path.write_text(json.dumps(payload), encoding='utf-8')


def test_a_missing_check_is_reported(tmp_path):
    """A gate the workflows run but the ruleset lacks must fail the drift."""
    settings = tmp_path / 'settings.json'
    write_settings(settings, ['core', 'plan'])
    problems = required_checks.drift(EXPECTED, required_checks.settings_contexts(settings))
    assert any('lint' in line and 'missing' in line for line in problems)


def test_an_extra_check_is_reported(tmp_path):
    """A ruleset entry no workflow reports must fail the drift."""
    settings = tmp_path / 'settings.json'
    write_settings(settings, ['core', 'lint', 'plan', 'legacy'])
    problems = required_checks.drift(EXPECTED, required_checks.settings_contexts(settings))
    assert any('legacy' in line and 'extra' in line for line in problems)


def test_matching_sets_have_no_drift(tmp_path):
    """The same names on both sides mean there is nothing to change."""
    settings = tmp_path / 'settings.json'
    write_settings(settings, sorted(EXPECTED))
    assert required_checks.drift(EXPECTED, required_checks.settings_contexts(settings)) == []
