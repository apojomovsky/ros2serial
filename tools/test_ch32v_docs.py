# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The CH32V support statement matches the family design.

README.md names the CH32V003 and the CH32V002 in its supported-boards
table as compile-only, docs/hardware-validation.md gives each part its own
build-in-CI row, and neither page names a part outside the first-release
tier or claims hardware validation.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# The first-release tier in docs/05-ch32v-family.md section 2: the V003
# and the V002 on the static route. Later and out parts return only
# through a new ticket, so the support statement names no other part.
PARTS = ('CH32V003', 'CH32V002')

PART_TOKEN = re.compile(r'CH32V[A-Z0-9]+|CH5xx')


def _read(rel):
    return (ROOT / rel).read_text(encoding='utf-8')


def test_readme_carries_the_designed_support_sentence():
    lines = _read('README.md').splitlines()
    row = next(line for line in lines if 'CH32V003, CH32V002' in line)
    assert 'Compiles; not yet tried on a board. Early: expect to debug' in row
    assert 'Tested on a real board' not in row


def test_hardware_validation_gives_each_part_its_own_row():
    text = _read('docs/hardware-validation.md')
    for part in PARTS:
        assert f'| {part} | build in CI | The core and port compile for the target |' in text
    assert '| STM32F103, RP2040 | build in CI |' in text
    assert 'CH32V003, STM32F103' not in text


def test_support_pages_name_no_part_outside_the_first_release_tier():
    for rel in ('README.md', 'docs/hardware-validation.md'):
        named = set(PART_TOKEN.findall(_read(rel)))
        assert named <= set(PARTS), f'{rel} names {sorted(named - set(PARTS))}'


def test_no_ch32v_row_claims_hardware_validation():
    rows = [
        line
        for line in _read('docs/hardware-validation.md').splitlines()
        if line.startswith('|') and 'CH32V' in line.split('|')[1]
    ]
    assert rows, 'the coverage table names no CH32V row'
    for row in rows:
        assert row.split('|')[2].strip() == 'build in CI', row


def test_porting_guide_defers_supported_parts_to_the_family_design():
    text = _read('docs/04-porting.md')
    assert 'Which CH32V parts are supported' in ' '.join(text.split())
    assert '[CH32V family design](05-ch32v-family.md)' in text
