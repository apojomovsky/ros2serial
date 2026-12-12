# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Every workflow's job graph tolerates the gates it needs.

A job whose `if:` names no status function inherits the implicit success
check over its whole needs chain: one skipped need skips the job with no
failure and no signal. The release publish once had that shape: its `if:`
named the tag and the build result but no status function, while the build
it needed tolerates the nightly caller concluding skipped with every leg
off on a tag. The publish stayed skipped on every tag run and nothing
failed. `workflow_guards.py` fails on that shape in every workflow: a
checked job fails when any job in its transitive needs can be skipped
through an `if:`, a reusable call whose called jobs can be skipped, or a
matrix that can be empty.
"""

import re
import shutil
from pathlib import Path

import ci_jobs
import workflow_guards

ROOT = Path(__file__).resolve().parent.parent
WORKFLOWS = ROOT / '.github' / 'workflows'

# The publish condition as the v0.6.0 tag ran it: the tag, the build result
# and the dry run, but no status function, so the skipped nightly caller
# upstream skipped the publish with no failure. No other workflow file
# changed since that tag, so restoring this line rebuilds that file.
PRE_FIX_PUBLISH_IF = (
    "startsWith(github.ref, 'refs/tags/v') && needs.build.result == 'success' "
    "&& needs.isolated.result == 'success' "
    "&& (github.event_name != 'workflow_dispatch' || github.event.inputs.dry_run == false)"
)


def check_files(tmp_path, files):
    """Run the guard over workflow files written under one directory."""
    out = tmp_path / '.github' / 'workflows'
    out.mkdir(parents=True)
    for name, text in files.items():
        (out / name).write_text(text, encoding='utf-8')
    return workflow_guards.check_all(out)


GATE_AND_DOWNSTREAM = """\
jobs:
  gate:
    if: github.ref == 'refs/tags/v'
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: gate
    if: needs.gate.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
"""


def test_current_workflows_have_no_skipped_gate():
    assert workflow_guards.check_all(WORKFLOWS) == []


def test_the_pre_fix_publish_fails_the_guard(tmp_path):
    out = tmp_path / '.github' / 'workflows'
    shutil.copytree(WORKFLOWS, out)
    text = (out / 'release.yml').read_text(encoding='utf-8')
    pattern = re.compile(
        r"(?m)^([ ]+)if: always\(\) && .*startsWith\(github\.ref, 'refs/tags/v'\).*$"
    )
    fixed, count = pattern.subn(r'\1if: ' + PRE_FIX_PUBLISH_IF, text)
    assert count == 1, 'the publish guard moved: ' + pattern.pattern
    (out / 'release.yml').write_text(fixed, encoding='utf-8')
    errors = workflow_guards.check_all(out)
    assert any('publish' in error and 'build' in error for error in errors), errors
    assert any('nightly' in error for error in errors), (
        'the guard never names the skipped caller that caused the incident: ' + repr(errors)
    )


def test_a_need_with_an_if_skips_a_downstream_without_a_status_function(tmp_path):
    errors = check_files(tmp_path, {'flow.yml': GATE_AND_DOWNSTREAM})
    assert any('downstream' in error and 'gate' in error for error in errors), errors


def test_always_lifts_the_implicit_check_over_a_skipped_gate(tmp_path):
    text = GATE_AND_DOWNSTREAM.replace(
        "if: needs.gate.result == 'success'",
        "if: always() && needs.gate.result == 'success'",
    )
    assert check_files(tmp_path, {'flow.yml': text}) == []


def test_each_status_function_lifts_the_implicit_check(tmp_path):
    for function in ('always()', 'success()', 'failure()', 'cancelled()'):
        text = GATE_AND_DOWNSTREAM.replace(
            "if: needs.gate.result == 'success'",
            'if: ' + function + " && needs.gate.result == 'success'",
        )
        probe = tmp_path / ('probe_' + function.strip('()'))
        assert check_files(probe, {'flow.yml': text}) == [], function


def test_a_result_comparison_is_no_status_function():
    assert not workflow_guards.has_status_function("needs.build.result == 'success'")
    assert workflow_guards.has_status_function("always() && needs.build.result == 'success'")


def test_a_reusable_call_with_conditional_jobs_can_be_skipped(tmp_path):
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  call:
    uses: ./.github/workflows/called.yml
    permissions:
      contents: read
  downstream:
    needs: call
    if: needs.call.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
            'called.yml': """\
on:
  workflow_call:
jobs:
  leg:
    if: inputs.run
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'call' in error for error in errors), errors


def test_a_reusable_call_without_conditional_jobs_cannot_be_skipped(tmp_path):
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  call:
    uses: ./.github/workflows/called.yml
    permissions:
      contents: read
  downstream:
    needs: call
    if: needs.call.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
            'called.yml': """\
on:
  workflow_call:
jobs:
  pins:
    runs-on: ubuntu-24.04
    steps:
      - run: true
  build:
    needs: pins
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert errors == [], errors


def test_a_matrix_from_a_live_value_can_be_empty(tmp_path):
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  pins:
    runs-on: ubuntu-24.04
    steps:
      - run: true
  farm:
    needs: pins
    strategy:
      matrix: ${{ fromJSON(needs.pins.outputs.matrix) }}
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: farm
    if: needs.farm.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'farm' in error for error in errors), errors


def test_a_static_matrix_cannot_be_empty(tmp_path):
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  pins:
    runs-on: ubuntu-24.04
    steps:
      - run: true
  farm:
    needs: pins
    strategy:
      matrix:
        shard: [0, 1, 2, 3]
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: farm
    if: needs.farm.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert errors == [], errors


def test_a_transitive_need_can_skip_the_downstream(tmp_path):
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  gate:
    if: github.ref == 'refs/tags/v'
    runs-on: ubuntu-24.04
    steps:
      - run: true
  middle:
    needs: gate
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: middle
    if: needs.middle.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'gate' in error for error in errors), errors


def test_a_job_without_an_if_is_checked_through_its_needs(tmp_path):
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  gate:
    if: github.ref == 'refs/tags/v'
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: gate
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'gate' in error for error in errors), errors


def test_a_skipped_caller_reaches_through_a_tolerant_middle(tmp_path):
    """The incident shape: the caller concludes skipped with every leg
    off, the middle tolerates it with `always()`, and the downstream has
    no status function, so the downstream goes out with the caller."""
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  caller:
    uses: ./.github/workflows/called.yml
    permissions:
      contents: read
  middle:
    needs: caller
    if: always() && (needs.caller.result == 'success' || needs.caller.result == 'skipped')
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: middle
    if: needs.middle.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
            'called.yml': """\
on:
  workflow_call:
jobs:
  leg:
    if: inputs.run
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'caller' in error for error in errors), errors


def test_a_caller_with_needs_checks_both_chains(tmp_path):
    """A caller with its own needs can be skipped through either chain:
    the called workflow or its own needs."""
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  gate:
    if: github.ref == 'refs/tags/v'
    runs-on: ubuntu-24.04
    steps:
      - run: true
  call:
    needs: gate
    uses: ./.github/workflows/called.yml
    permissions:
      contents: read
  downstream:
    needs: call
    if: needs.call.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
            'called.yml': """\
on:
  workflow_call:
jobs:
  build:
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'gate' in error for error in errors), errors


def test_a_yaml_workflow_is_checked_too(tmp_path):
    out = tmp_path / '.github' / 'workflows'
    out.mkdir(parents=True)
    (out / 'flow.yaml').write_text(GATE_AND_DOWNSTREAM, encoding='utf-8')
    errors = workflow_guards.check_all(out)
    assert any('downstream' in error and 'gate' in error for error in errors), errors


def test_every_skippable_need_is_reported(tmp_path):
    """One fixed need must not hide the next: a job with two skippable
    needs reports both, so the second cannot land after the first."""
    errors = check_files(
        tmp_path,
        {
            'flow.yml': """\
jobs:
  first:
    if: github.ref == 'refs/tags/v'
    runs-on: ubuntu-24.04
    steps:
      - run: true
  second:
    if: github.ref == 'refs/tags/v'
    runs-on: ubuntu-24.04
    steps:
      - run: true
  downstream:
    needs: [first, second]
    if: needs.first.result == 'success'
    runs-on: ubuntu-24.04
    steps:
      - run: true
""",
        },
    )
    assert any('downstream' in error and 'first' in error for error in errors), errors
    assert any('downstream' in error and 'second' in error for error in errors), errors


def test_a_workflow_change_runs_the_guard():
    """Workflow files select the full matrix, so the scripts job holding
    this guard runs on every pull request that touches one."""
    for path in (
        '.github/workflows/release.yml',
        '.github/workflows/nightly-jobs.yml',
        '.github/workflows/isolated-package-build.yml',
        '.github/workflows/ci.yml',
    ):
        assert ci_jobs.select([path]) == {ci_jobs.FULL: '1'}, path
