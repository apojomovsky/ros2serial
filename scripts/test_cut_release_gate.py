# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release gate: no tag without a docs sign-off on the release commit.

The cut-release docs-gate job resolves the audited commit from
docs/release-signoff.md, runs the link check and the example builds on
that commit, and the tag job tags it once the gate passes. This pins that
contract: the triggers, the read-only gate, the checks on the release
commit, and the tag waiting for the gate. The script behavior itself is
pinned by test_docs_signoff_check.py on fixture repositories.
"""

import re
from pathlib import Path

import docs_surface_check
import pr_body_check
from repo_fixtures import load_workflow

ROOT = Path(__file__).resolve().parent.parent
WORKFLOW = ROOT / '.github' / 'workflows' / 'cut-release.yml'


def workflow():
    return load_workflow(WORKFLOW)


def docs_gate_of(doc):
    assert 'docs-gate' in doc['jobs'], 'cut-release.yml has no docs-gate job'
    return doc['jobs']['docs-gate']


def tag_of(doc):
    assert 'tag' in doc['jobs'], 'cut-release.yml has no tag job'
    return doc['jobs']['tag']


def prepare_of(doc):
    assert 'prepare' in doc['jobs'], 'cut-release.yml has no prepare job'
    return doc['jobs']['prepare']


def auto_body_of(doc) -> str:
    runs = '\n'.join(str(step.get('run', '')) for step in prepare_of(doc)['steps'])
    found = re.search(r'--body "(.*?)"', runs, re.DOTALL)
    assert found, 'the release cut names no pull request body'
    return found.group(1)


def test_the_gate_runs_only_on_a_push_after_a_sign_off_change():
    doc = workflow()
    job = docs_gate_of(doc)
    assert 'push' in str(job.get('if', '')), 'the docs gate runs on a dispatch: ' + str(
        job.get('if')
    )
    assert 'workflow_dispatch' not in str(job.get('if', '')), (
        'the docs gate runs on a dispatch: ' + str(job.get('if'))
    )
    triggers = doc.get(True, doc.get('on'))
    assert 'workflow_dispatch' in triggers
    push = triggers['push']
    assert 'master' in push['branches']
    assert 'docs/release-signoff.md' in push['paths']
    assert 'VERSION' not in push['paths']


def test_a_dispatch_ends_green_without_the_gate_or_the_tag():
    doc = workflow()
    assert 'workflow_dispatch' in str(prepare_of(doc).get('if', '')), (
        'the cut runs nothing on a dispatch: ' + str(prepare_of(doc).get('if'))
    )
    assert 'push' in str(tag_of(doc).get('if', '')), 'the tag runs on a dispatch: ' + str(
        tag_of(doc).get('if')
    )


def step_index(steps, marker):
    """The one step mentioning a marker, by position."""
    (index,) = [i for i, step in enumerate(steps) if marker in str(step)]
    return index


def test_the_gate_builds_the_image_after_checking_out_the_signed_commit():
    """The image tag hashes the checked-out tree, so the gate resolves the
    sign-off and checks out the signed commit before building the image:
    building first would tag the push tree while the example build asks for
    the signed tree, which was never built."""
    steps = docs_gate_of(workflow())['steps']
    resolve = step_index(steps, 'scripts/docs_signoff_check.py')
    detach = step_index(steps, 'checkout --detach')
    image = step_index(steps, './.github/actions/dev-image')
    links = step_index(steps, 'tools/site_links.py')
    examples = step_index(steps, 'scripts/build-examples.sh')
    assert resolve < detach < image < examples, (resolve, detach, image, examples)
    assert detach < links, (detach, links)


def test_the_gate_is_read_only_and_holds_no_credential():
    doc = workflow()
    job = docs_gate_of(doc)
    assert (job.get('permissions') or {}).get('contents', 'read') == 'read'
    assert 'environment' not in job
    assert 'secrets.' not in str(job)
    assert 'R2S_RELEASE_TOKEN' not in str(job)


def test_the_gate_resolves_the_signed_commit():
    runs = '\n'.join(str(step.get('run', '')) for step in docs_gate_of(workflow())['steps'])
    assert 'scripts/docs_signoff_check.py' in runs


def test_the_gate_checks_links_and_examples_on_the_release_commit():
    doc = workflow()
    job = docs_gate_of(doc)
    runs = '\n'.join(str(step.get('run', '')) for step in job['steps'])
    assert 'tools/site_build.py' in runs
    assert 'tools/site_links.py' in runs
    assert 'scripts/build-examples.sh' in runs
    checkout = [step for step in job['steps'] if 'checkout' in str(step.get('uses', ''))]
    assert checkout, 'the gate checks out nothing'
    assert (checkout[0].get('with') or {}).get('fetch-depth') == 0
    assert (checkout[0].get('with') or {}).get('persist-credentials') is False
    assert 'steps.signoff.outputs.commit' in str(job)


def test_the_tag_survives_a_skipped_gate():
    """The gate skips every dispatch, so the tag lifts the implicit success
    check the way the release publish does: it names the gate result it
    accepts instead of going out silently with a skipped gate."""
    condition = str(tag_of(workflow()).get('if', ''))
    assert 'always()' in condition, 'a skipped gate skips the tag: ' + condition
    assert "needs.docs-gate.result == 'success'" in condition, (
        'a red gate still tags: ' + condition
    )


def test_the_tag_waits_for_the_gate_and_tags_the_signed_commit():
    doc = workflow()
    job = tag_of(doc)
    needs = job.get('needs', [])
    if isinstance(needs, str):
        needs = [needs]
    assert 'docs-gate' in needs, 'the tag does not wait for the docs gate'
    runs = '\n'.join(str(step.get('run', '')) for step in job['steps'])
    assert 'needs.docs-gate.outputs.commit' in runs


def test_the_tag_keeps_its_release_guards():
    runs = '\n'.join(str(step.get('run', '')) for step in tag_of(workflow())['steps'])
    assert 'release-subject.sh' in runs
    assert 'already tagged' in runs
    assert 'R2S_RELEASE_TOKEN' in runs


def test_the_auto_release_body_waives_docs_with_a_reason():
    body = auto_body_of(workflow())
    assert docs_surface_check.marker_reason(body), (
        'the auto release body carries no docs waiver with a reason'
    )


def test_the_release_file_list_passes_with_the_auto_body():
    files = ROOT / 'scripts' / 'release-files.list'
    listed = [
        line
        for line in files.read_text(encoding='utf-8').splitlines()
        if line and not line.startswith('#')
    ]
    entries = docs_surface_check.read_surface(ROOT / 'ci' / 'docs-surface.txt')
    assert docs_surface_check.surfaced(listed, entries), (
        'the release stages no surfaced file: the waiver test is vacuous'
    )
    body = auto_body_of(workflow())
    assert docs_surface_check.evaluate(listed, body, entries) == []


def test_the_auto_release_body_names_its_golden_reason():
    """The release stages goldens, so its body carries a Goldens: reason."""
    body = auto_body_of(workflow())
    assert pr_body_check.marker_reason(body, pr_body_check.GOLDENS_MARKER), (
        'the auto release body carries no golden reason'
    )


def test_the_release_file_list_passes_the_golden_check_with_the_auto_body():
    files = ROOT / 'scripts' / 'release-files.list'
    listed = [
        line
        for line in files.read_text(encoding='utf-8').splitlines()
        if line and not line.startswith('#')
    ]
    assert pr_body_check.touched(listed, pr_body_check.GOLDEN_PREFIX), (
        'the release stages no golden: the reason test is vacuous'
    )
    body = auto_body_of(workflow())
    assert pr_body_check.evaluate_changed(listed, body) == []
