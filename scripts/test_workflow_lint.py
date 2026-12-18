# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""actionlint covers the composite actions beside the workflows.

`lint_workflows` in `scripts/ci-test.sh` runs actionlint over
`.github/workflows/*.yml` and `.github/actions/*/action.yml`, with
shellcheck required beside it. Dropping the composite-action glob would
stay silently green, so this pins both.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def lint_body() -> str:
    """The lint_workflows function, which must exist to stay pinned."""
    text = (ROOT / 'scripts' / 'ci-test.sh').read_text()
    start = text.index('lint_workflows()')
    return text[start : text.index('\n}', start)]


def test_actionlint_covers_the_composite_actions():
    """The composite-action glob stays in the workflow lint."""
    assert '.github/actions/*/action.yml' in lint_body()


def test_actionlint_runs_beside_shellcheck():
    """Shell expansions in actions need the shell linter present."""
    assert 'need shellcheck' in lint_body()
