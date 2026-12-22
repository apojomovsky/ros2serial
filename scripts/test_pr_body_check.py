# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

import pr_body_check

GOOD = 'Closes #1\n\n## Review\n\nNo findings.\n'


def test_a_good_body_passes_both_modes():
    assert pr_body_check.check(GOOD, full=True) == []
    assert pr_body_check.check(GOOD, full=False) == []


def test_literal_newline_escapes_fail_in_ci_mode():
    assert any('literal' in p for p in pr_body_check.check('one\\ntwo', full=False))
    assert any('literal' in p for p in pr_body_check.check('one\\rtwo', full=False))


def test_escapes_inside_code_are_allowed():
    body = GOOD + '\nNever `--body "a\\nb"`.\n\n```\nprintf("x\\n");\n```\n'
    assert pr_body_check.check(body, full=True) == []


def test_ci_mode_does_not_require_the_ritual_sections():
    assert pr_body_check.check("A maintainer's quick fix.", full=False) == []


def test_full_mode_requires_closes_and_review():
    problems = pr_body_check.check('Just text.', full=True)
    assert any('Closes #N' in p for p in problems)
    assert any('## Review' in p for p in problems)


def test_a_body_needs_no_fenced_block():
    # The ritual asks for the claim and the review, not for a run of the
    # tests: the body says what the change is, not how the tests went.
    body = 'Closes #1\n\nThe thing, and why.\n\n## Review\n\nNo findings.\n'
    assert pr_body_check.check(body, full=True) == []


def test_tilde_fences_and_indented_code_are_code():
    body = GOOD + "\n~~~\necho a\\nb\n~~~\n\n    printf('x\\n')\n"
    assert pr_body_check.check(body, full=True) == []


def test_closes_is_case_insensitive():
    assert pr_body_check.check(GOOD.replace('Closes', 'closes'), full=True) == []


GOLDEN = 'gen/tests/golden/types/float32.h'
VECTOR = 'spec/vectors/crc/basic.yaml'


def test_a_tree_without_golden_or_vector_changes_needs_no_reason():
    assert pr_body_check.evaluate_changed(['core/src/x.c'], GOOD) == []
    assert pr_body_check.evaluate_changed([], GOOD) == []


def test_a_golden_change_without_a_reason_fails():
    found = pr_body_check.evaluate_changed([GOLDEN], GOOD)
    assert len(found) == 1
    assert 'Goldens:' in found[0]


def test_a_vector_change_without_a_reason_fails():
    found = pr_body_check.evaluate_changed([VECTOR], GOOD)
    assert len(found) == 1
    assert 'Vectors:' in found[0]


def test_golden_and_vector_changes_need_both_reasons():
    body = GOOD + '\nGoldens: regenerated for the new bound.\n'
    found = pr_body_check.evaluate_changed([GOLDEN, VECTOR], body)
    assert len(found) == 1
    assert 'Vectors:' in found[0]


def test_a_golden_reason_passes():
    body = GOOD + '\nGoldens: regenerated for the new bound.\n'
    assert pr_body_check.evaluate_changed([GOLDEN], body) == []


def test_a_vector_reason_passes():
    body = GOOD + '\nVectors: new reject case for the framing rule.\n'
    assert pr_body_check.evaluate_changed([VECTOR], body) == []


def test_a_reasonless_marker_fails():
    found = pr_body_check.evaluate_changed([GOLDEN], GOOD + '\nGoldens:\n')
    assert len(found) == 1
    assert 'no reason' in found[0]


def test_a_marker_inside_a_fence_is_no_reason():
    body = GOOD + '\n```\nGoldens: regenerated.\n```\n'
    found = pr_body_check.evaluate_changed([GOLDEN], body)
    assert any('Goldens:' in problem for problem in found)


def test_a_golden_prefix_alone_is_not_a_change():
    assert pr_body_check.evaluate_changed(['gen/tests/golden'], GOOD) == []


def test_a_placeholder_alone_is_no_golden_or_vector_change():
    golden_keep = 'gen/tests/golden/types/.gitkeep'
    assert pr_body_check.evaluate_changed([golden_keep], GOOD) == []
    assert pr_body_check.evaluate_changed(['spec/vectors/crc/.gitkeep'], GOOD) == []
