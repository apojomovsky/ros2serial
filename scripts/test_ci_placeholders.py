# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""No stale placeholder wording remains for the real CI jobs.

ci.yml once marked each test layer with a placeholder job naming the ticket
that would fill it in (#879). Every job is real now, so the word must not
appear: a reader meeting "placeholder" would wait for a job that already runs.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CI_YML = ROOT / '.github' / 'workflows' / 'ci.yml'


def test_ci_yml_names_no_placeholder_jobs():
    text = CI_YML.read_text(encoding='utf-8')
    hits = [
        f'line {number}: {line.strip()}'
        for number, line in enumerate(text.splitlines(), start=1)
        if 'placeholder' in line.lower()
    ]
    assert not hits, 'stale placeholder wording in ci.yml: ' + '; '.join(hits)
