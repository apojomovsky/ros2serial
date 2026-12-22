# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The required checks stay the gates the workflows run.

The live ruleset names every check that must pass before a merge. The
tree derives the same names from its workflow files, so a job added in
one place and missed in the other fails the drift gate instead of
silently under-protecting master or blocking every pull request.
"""

import json
from pathlib import Path

import required_checks
import yaml

ROOT = Path(__file__).resolve().parent.parent

EXPECTED = {'core', 'lint', 'plan'}

# Gates the decision on #900 keeps advisory: the farm matrix could stall
# merges on a flake, the nightly and release callers never report a bare
# name on a pull request, and the rest never fail a merge.
ADVISORY = {
    'ament-lint',
    'pic-canary',
    'farm (jazzy)',
    'farm (lyrical)',
    'farm (rolling)',
    'rosdoc2',
    'nightly',
    'nightly / fuzz-long',
    'release',
}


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


def write_tree(root):
    """Write a fixture tree with one job of each shape."""
    workflows = root / '.github' / 'workflows'
    workflows.mkdir(parents=True)
    (workflows / 'ci.yml').write_text(
        yaml.safe_dump(
            {
                'jobs': {
                    'plan': {},
                    'lint': {},
                    'scripts': {'strategy': {'matrix': {'shard': [0, 1]}}},
                    'bridge': {},
                    'e2e-posix': {'strategy': {'matrix': {'rmw': ['rmw_a']}}},
                    'e2e-avr': {'strategy': {'matrix': {'shard': [0, 1]}}},
                    'advisory': {'continue-on-error': True},
                    'caller': {'uses': './.github/workflows/other.yml'},
                    'isolated': {
                        'uses': './.github/workflows/isolated-package-build.yml',
                        'with': {'only_distro': 'jazzy', 'selected': '1'},
                    },
                }
            }
        ),
        encoding='utf-8',
    )
    (workflows / 'isolated-package-build.yml').write_text(
        yaml.safe_dump(
            {
                'on': {'workflow_call': {'inputs': {}}},
                'jobs': {
                    'pins': {},
                    'isolated': {'strategy': {'matrix': {'distro': ['jazzy']}}},
                },
            }
        ),
        encoding='utf-8',
    )
    (workflows / 'pr-title.yml').write_text(
        yaml.safe_dump({'jobs': {'commits': {}, 'merge-settings': {}}}), encoding='utf-8'
    )
    (workflows / 'pr-body.yml').write_text(
        yaml.safe_dump({'jobs': {'newlines': {}, 'docs-surface': {}}}), encoding='utf-8'
    )
    (workflows / 'farm.yml').write_text(
        yaml.safe_dump({'jobs': {'pins': {}, 'farm': {}}}), encoding='utf-8'
    )
    versions = root / 'ci'
    versions.mkdir()
    (versions / 'versions.env').write_text('ROS_JAZZY_IMAGE=x\n', encoding='utf-8')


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


def test_other_rule_types_are_not_required_checks(tmp_path):
    """Only the required status checks rule feeds the comparison."""
    settings = tmp_path / 'settings.json'
    write_settings(settings, ['core'])
    payload = json.loads(settings.read_text(encoding='utf-8'))
    payload['rules'].insert(0, {'type': 'pull_request', 'parameters': {}})
    settings.write_text(json.dumps(payload), encoding='utf-8')
    assert required_checks.settings_contexts(settings) == {'core'}


def test_each_job_shape_derives_its_check_names(tmp_path):
    """Plain, matrix, advisory, caller, isolated-caller and extra jobs map to checks.

    The generic caller stays out while the isolated caller expands to its
    inner checks, so only the always-running isolated call can be required.
    """
    write_tree(tmp_path)
    names = required_checks.expected_checks(tmp_path)
    assert names == {
        'plan',
        'lint',
        'scripts (0)',
        'scripts (1)',
        'bridge (jazzy)',
        'e2e-posix (jazzy, rmw_a)',
        'e2e-avr (0)',
        'e2e-avr (1)',
        'commits',
        'merge-settings',
        'newlines',
        'docs-surface',
        'pins',
        'isolated / pins',
        'isolated / isolated (jazzy)',
    }


def test_an_unknown_matrix_job_fails_instead_of_guessing(tmp_path):
    """A matrix no expansion knows must fail the derivation loudly."""
    write_tree(tmp_path)
    doc = {'jobs': {'mystery': {'strategy': {'matrix': {'thing': [1]}}}}}
    try:
        required_checks.ci_checks(doc, ['jazzy'])
    except AssertionError as exc:
        assert 'mystery' in str(exc)
    else:
        raise AssertionError('an unknown matrix job derived names')


def test_the_tree_requires_the_decided_gates_and_nothing_advisory():
    """The live tree derives the ci.yml gates, the isolated checks and the extras."""
    names = required_checks.expected_checks(ROOT)
    assert len(names) == 44, sorted(names)
    assert {'commits', 'merge-settings', 'newlines', 'docs-surface', 'pins'} <= names
    assert {'isolated / pins', 'isolated / isolated (jazzy)'} <= names
    assert not (ADVISORY & names), sorted(ADVISORY & names)
