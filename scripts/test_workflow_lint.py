# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The workflow lint covers workflows and composite actions.

`lint_workflows` in `scripts/ci-test.sh` runs actionlint over
`.github/workflows/*.yml` with shellcheck required beside it, and
`scripts/action-shellcheck.sh` shellchecks the composite actions' run
blocks, which actionlint cannot read: handed a composite action it fails
on the missing jobs section. Dropping either half would stay silently
green, so this pins both.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def lint_body() -> str:
    """The lint_workflows function, which must exist to stay pinned."""
    text = (ROOT / 'scripts' / 'ci-test.sh').read_text()
    start = text.index('lint_workflows()')
    return text[start : text.index('\n}', start)]


def test_actionlint_covers_the_workflows_beside_shellcheck():
    """actionlint keeps the workflow glob and the shellcheck requirement."""
    assert 'need shellcheck' in lint_body()
    assert 'actionlint .github/workflows/*.yml' in lint_body()
    assert 'action.yml' not in lint_body()


def test_the_composite_actions_keep_their_shell_gate():
    """The run blocks stay under shellcheck through the extractor."""
    assert 'action-shellcheck' in (ROOT / 'scripts' / 'ci-test.sh').read_text()
