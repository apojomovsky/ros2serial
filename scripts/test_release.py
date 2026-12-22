# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release cut: VERSION is the single source, and the next version follows the commits."""

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

from repo_fixtures import git
from repo_fixtures import init_repo

ROOT = Path(__file__).resolve().parent.parent

STAMPED = [
    'gen/tests/golden/bundle/library.properties',
    'gen/tests/golden/bundle/r2s_bundled.c',
    'gen/tests/golden/bundle/r2s_bundled.h',
    'gen/tests/golden/bundle/r2s_config.h',
    'gen/tests/golden/bundle/ros2serial.h',
    'gen/tests/golden/bundle/ros2serial.hpp',
    'gen/tests/golden/actions/lookup_transform.hpp',
    'gen/tests/golden/actions/spin.hpp',
    'gen/tests/golden/actions_emit/actions.c',
    'gen/tests/golden/actions_emit/actions.h',
    'gen/tests/golden/services/services.c',
    'gen/tests/golden/services/services.h',
    'gen/tests/golden/custom_firmware/CMakeLists.txt',
    'gen/tests/golden/custom_firmware/r2s_generated.c',
    'gen/tests/golden/custom_firmware/r2s_generated.h',
    'gen/tests/golden/descriptors/float32_twist.c',
    'gen/tests/golden/layouts/library.properties',
    'gen/tests/golden/layouts/library.json',
    'gen/tests/golden/topics/posix.c',
    'gen/tests/golden/topics/posix.h',
    'gen/tests/golden/types/float32.h',
    'gen/tests/golden/types/header.h',
    'gen/tests/golden/types/imu.h',
    'gen/tests/golden/types/joint_state.h',
    'gen/tests/golden/types/range.h',
    'gen/tests/golden/types/tf_message.h',
    'gen/tests/golden/types/transform.h',
    'gen/tests/golden/types/transform_stamped.h',
    'gen/tests/golden/types/twist.h',
    'examples/cmake_minimal/lib/CMakeLists.txt',
    'examples/cmake_minimal/lib/r2s_generated.c',
    'examples/cmake_minimal/lib/r2s_generated.h',
    'ports/posix/src/r2s_generated.c',
    'ports/posix/src/r2s_generated.h',
    'cpp/include/builtin_interfaces/msg/duration.hpp',
    'cpp/include/builtin_interfaces/msg/time.hpp',
    'cpp/include/geometry_msgs/msg/quaternion.hpp',
    'cpp/include/geometry_msgs/msg/transform.hpp',
    'cpp/include/geometry_msgs/msg/transform_stamped.hpp',
    'cpp/include/geometry_msgs/msg/twist.hpp',
    'cpp/include/geometry_msgs/msg/vector3.hpp',
    'cpp/include/r2s_bundled.h',
    'cpp/include/ros2serial.h',
    'cpp/include/ros2serial.hpp',
    'cpp/include/sensor_msgs/msg/imu.hpp',
    'cpp/include/sensor_msgs/msg/joint_state.hpp',
    'cpp/include/sensor_msgs/msg/range.hpp',
    'cpp/include/std_msgs/msg/bool.hpp',
    'cpp/include/std_msgs/msg/float32.hpp',
    'cpp/include/std_msgs/msg/header.hpp',
    'cpp/include/std_msgs/msg/string.hpp',
    'cpp/include/std_srvs/srv/trigger.hpp',
    'cpp/include/std_srvs/srv/trigger_request.hpp',
    'cpp/include/std_srvs/srv/trigger_response.hpp',
    'cpp/include/tf2_msgs/action/lookup_transform.hpp',
    'cpp/include/tf2_msgs/msg/tf2_error.hpp',
    'cpp/include/tf2_msgs/msg/tf_message.hpp',
]


def repo_with(tmp_path: Path, tag: str, subjects: list[str]) -> Path:
    repo = init_repo(tmp_path / 'repo')
    # The cut runs the generator, which writes bytecode caches the real
    # tree's .gitignore hides; the fixture mirrors that ignore.
    (repo / '.gitignore').write_text('__pycache__/\n*.pyc\n')
    version = tag.removeprefix('v')
    (repo / 'VERSION').write_text(version + '\n')
    (repo / 'core').mkdir(parents=True)
    (repo / 'cpp').mkdir(parents=True)
    (repo / 'ports' / 'arduino').mkdir(parents=True)
    (repo / 'gen').mkdir(parents=True)
    (repo / 'bridge' / 'r2s_bridge').mkdir(parents=True)
    (repo / 'bridge' / 'r2s_bridge_tests').mkdir(parents=True)
    (repo / 'ros2serial').mkdir(parents=True)
    for name, directory in (
        ('r2s_core', repo / 'core'),
        ('r2s_cpp', repo / 'cpp'),
        ('r2s_arduino', repo / 'ports' / 'arduino'),
    ):
        (directory / 'package.xml').write_text(
            f'<package format="3">\n  <name>{name}</name>\n  '
            f'<version>{version}</version>\n</package>\n'
        )
    (repo / 'gen' / 'package.xml').write_text(
        f'<package format="3">\n  <name>r2s_gen</name>\n  '
        f'<version>{version}</version>\n</package>\n'
    )
    (repo / 'rosidl' / 'r2s_rosidl').mkdir(parents=True)
    (repo / 'rosidl' / 'r2s_rosidl' / 'package.xml').write_text(
        f'<package format="3">\n  <name>r2s_rosidl</name>\n  '
        f'<version>{version}</version>\n</package>\n'
    )
    (repo / 'bridge' / 'r2s_bridge' / 'package.xml').write_text(
        f'<package format="3">\n  <name>r2s_bridge</name>\n  '
        f'<version>{version}</version>\n</package>\n'
    )
    (repo / 'bridge' / 'r2s_bridge_tests' / 'package.xml').write_text(
        f'<package format="3">\n  <name>r2s_bridge_tests</name>\n  '
        f'<version>{version}</version>\n</package>\n'
    )
    (repo / 'ros2serial' / 'package.xml').write_text(
        f'<package format="3">\n  <name>ros2serial</name>\n  '
        f'<version>{version}</version>\n</package>\n'
    )
    for directory in (
        'gen/tests/golden',
        'examples/cmake_minimal/lib',
        'ports/posix/src',
        'cpp/include',
    ):
        shutil.copytree(ROOT / directory, repo / directory)
    for config in ('ports/posix/r2s.yaml', 'examples/cmake_minimal/r2s.yaml'):
        target = repo / config
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / config, target)
    # The custom-interface example resolves its types from the package beside
    # it, so the release fixture carries the example's sources too.
    shutil.copytree(
        ROOT / 'examples' / 'r2s_examples',
        repo / 'examples' / 'r2s_examples',
        ignore=shutil.ignore_patterns('custom_firmware'),
    )
    (repo / 'examples' / 'r2s_examples' / 'custom_firmware').mkdir()
    shutil.copy(
        ROOT / 'examples' / 'r2s_examples' / 'custom_firmware' / 'r2s.yaml',
        repo / 'examples' / 'r2s_examples' / 'custom_firmware' / 'r2s.yaml',
    )
    shutil.copy(ROOT / 'Makefile', repo / 'Makefile')
    (repo / 'scripts').mkdir()
    shutil.copy(ROOT / 'scripts' / 'release-files.list', repo / 'scripts' / 'release-files.list')
    shutil.copy(ROOT / 'scripts' / 'pass-vars.list', repo / 'scripts' / 'pass-vars.list')
    shutil.copytree(ROOT / 'gen' / 'r2s_gen', repo / 'gen' / 'r2s_gen')
    (repo / 'gen' / 'r2s_gen' / 'version.py').write_text(
        f"__version__ = '{version}'\nPROTOCOL_VERSION = 1\n"
    )
    (repo / 'tools').mkdir()
    shutil.copy(ROOT / 'tools' / 'refresh_generated.py', repo / 'tools' / 'refresh_generated.py')
    # The refresh tool shares the golden case tables with the generator
    # tests, so the staged tree carries that module too.
    (repo / 'gen' / 'tests').mkdir(parents=True, exist_ok=True)
    shutil.copy(
        ROOT / 'gen' / 'tests' / 'golden_cases.py',
        repo / 'gen' / 'tests' / 'golden_cases.py',
    )
    # This fixture predates the capacity measurement, as a 0.1.0 tree did, so
    # it carries no capacity_report.py and the cut skips the digest work. It
    # keeps the measurements file the staged list names.
    shutil.copy(
        ROOT / 'tools' / 'capacity_measurements.json',
        repo / 'tools' / 'capacity_measurements.json',
    )
    shutil.copy(
        ROOT / 'scripts' / 'check-main-clone-build.sh',
        repo / 'scripts' / 'check-main-clone-build.sh',
    )
    git(repo, 'add', '.')
    git(repo, 'commit', '-q', '-m', 'chore: start')
    git(repo, 'tag', tag)
    for i, s in enumerate(subjects):
        (repo / f'f{i}').write_text(s)
        git(repo, 'add', '.')
        git(repo, 'commit', '-q', '-m', s)
    return repo


def release(repo: Path, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(
        ['bash', str(ROOT / 'scripts/release.sh'), *args], cwd=repo, capture_output=True, text=True
    )


def next_version(repo: Path, *args: str) -> str:
    out = release(repo, '--dry-run', *args)
    assert out.returncode == 0, out.stdout + out.stderr
    m = re.search(r'next version: (\S+)', out.stdout)
    assert m, out.stdout
    return m.group(1)


def test_version_file_is_semver():
    assert re.fullmatch(
        r'(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\.(0|[1-9][0-9]*)\n', (ROOT / 'VERSION').read_text()
    )


def test_fix_bumps_patch(tmp_path):
    assert next_version(repo_with(tmp_path, 'v0.3.1', ['fix(core): a'])) == '0.3.2'


def test_feature_bumps_minor(tmp_path):
    assert (
        next_version(repo_with(tmp_path, 'v0.3.1', ['fix(core): a', 'feat(core): b'])) == '0.4.0'
    )


def test_breaking_bumps_minor_before_one_point_zero(tmp_path):
    assert next_version(repo_with(tmp_path, 'v0.3.1', ['feat(spec)!: c'])) == '0.4.0'


def test_breaking_bumps_major_after_one_point_zero(tmp_path):
    assert next_version(repo_with(tmp_path, 'v1.2.0', ['feat(spec)!: c'])) == '2.0.0'


def test_dry_run_changes_nothing(tmp_path):
    repo = repo_with(tmp_path, 'v0.3.1', ['feat(core): b'])
    next_version(repo)
    assert (repo / 'VERSION').read_text() == '0.3.1\n'
    assert not (repo / 'CHANGELOG.md').exists()


def untagged_repo(tmp_path: Path, subjects: list[str]) -> Path:
    repo = repo_with(tmp_path, 'v0.0.0', subjects)
    git(repo, 'tag', '-d', 'v0.0.0')
    return repo


def test_first_release_is_0_1_0(tmp_path):
    assert next_version(untagged_repo(tmp_path, ['feat(core): a'])) == '0.1.0'


def test_fix_with_bang_is_breaking(tmp_path):
    assert next_version(repo_with(tmp_path, 'v1.2.0', ['fix(core)!: a'])) == '2.0.0'


def test_manual_bump_overrides_the_commits(tmp_path):
    repo = repo_with(tmp_path, 'v0.3.1', ['feat(core): b'])
    assert next_version(repo, '--bump', 'patch') == '0.3.2'
    assert next_version(repo, '--bump', 'major') == '1.0.0'


def test_nothing_to_release_fails_loudly(tmp_path):
    result = release(repo_with(tmp_path, 'v0.3.1', []), '--dry-run')
    assert result.returncode == 1 and 'nothing to release' in result.stdout


def test_chore_only_is_nothing_to_release(tmp_path):
    result = release(repo_with(tmp_path, 'v0.3.1', ['chore(ci): tidy']), '--dry-run')
    assert result.returncode == 1 and 'nothing to release' in result.stdout


def subject_ok(version: str, subject: str) -> bool:
    """What the tag job's check says about a subject."""
    result = subprocess.run(
        ['bash', str(ROOT / 'scripts/release-subject.sh'), version, subject],
        capture_output=True,
        text=True,
    )
    return result.returncode == 0


def test_bad_arguments_are_reported(tmp_path):
    repo = repo_with(tmp_path, 'v0.3.1', ['feat(core): b'])
    for args in (['--bump', 'bogus'], ['--bump'], ['--what']):
        result = release(repo, *args)
        assert result.returncode == 2 and 'usage' in result.stdout, (
            args,
            result.stdout + result.stderr,
        )


def test_a_real_run_writes_version_and_changelog_in_one_commit(tmp_path):
    repo = repo_with(tmp_path, 'v0.3.1', ['feat(core): b'])
    (repo / 'sub').mkdir()
    result = subprocess.run(
        ['bash', str(ROOT / 'scripts/release.sh')],
        cwd=repo / 'sub',
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert (repo / 'VERSION').read_text() == '0.4.0\n'
    assert 'B' in (repo / 'CHANGELOG.md').read_text()
    log = subprocess.run(
        ['git', 'log', '-1', '--format=%s'], cwd=repo, capture_output=True, text=True
    ).stdout.strip()
    assert log == 'chore(release): v0.4.0'
    assert 'next version: 0.4.0' in result.stdout


def test_a_real_run_writes_the_version_into_the_generator_package(tmp_path):
    repo = repo_with(tmp_path, 'v0.3.1', ['feat(core): b'])
    result = subprocess.run(
        ['bash', str(ROOT / 'scripts/release.sh')], cwd=repo, capture_output=True, text=True
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "__version__ = '0.4.0'" in (repo / 'gen' / 'r2s_gen' / 'version.py').read_text()
    assert '<version>0.4.0</version>' in (repo / 'core' / 'package.xml').read_text()
    assert '<version>0.4.0</version>' in (repo / 'cpp' / 'package.xml').read_text()
    assert '<version>0.4.0</version>' in (repo / 'ports' / 'arduino' / 'package.xml').read_text()
    assert '<version>0.4.0</version>' in (repo / 'gen' / 'package.xml').read_text()
    assert (
        '<version>0.4.0</version>' in (repo / 'rosidl' / 'r2s_rosidl' / 'package.xml').read_text()
    )
    assert (
        '<version>0.4.0</version>' in (repo / 'bridge' / 'r2s_bridge' / 'package.xml').read_text()
    )
    assert (
        '<version>0.4.0</version>'
        in (repo / 'bridge' / 'r2s_bridge_tests' / 'package.xml').read_text()
    )
    assert '<version>0.4.0</version>' in (repo / 'ros2serial' / 'package.xml').read_text()
    for rel in STAMPED:
        assert '0.4.0' in (repo / rel).read_text(encoding='utf-8'), rel


def test_release_commits_stay_out_of_the_changelog(tmp_path):
    repo = repo_with(tmp_path, 'v0.3.1', ['chore(release): v0.3.1', 'feat(core): b'])
    out = release(repo, '--dry-run').stdout
    assert 'chore(release)' not in out and 'V0.3.1' not in out


def test_the_release_subject_is_recognised_after_a_squash(tmp_path):
    """A squash puts the PR number after the subject, so it is matched by prefix.

    The tag job reads the subject of the commit that last changed VERSION and
    refuses to tag unless it is the release commit. The check is a script, so
    the job and this test cannot drift apart.
    """
    repo = repo_with(tmp_path, 'v0.3.1', ['feat(core): b'])
    (repo / 'VERSION').write_text('0.4.0\n')
    git(repo, 'add', 'VERSION')
    git(repo, 'commit', '-q', '-m', 'chore(release): v0.4.0 (#99)')
    version = (repo / 'VERSION').read_text().strip()
    subject = subprocess.run(
        ['git', 'log', '-1', '--format=%s', '--', 'VERSION'],
        cwd=repo,
        capture_output=True,
        text=True,
    ).stdout.strip()
    assert subject == 'chore(release): v0.4.0 (#99)'
    assert subject_ok(version, subject), subject


def test_a_subject_that_is_not_a_release_commit_is_refused(tmp_path):
    """The check is a prefix match, so a later commit is not a release."""
    assert subject_ok('0.4.0', 'chore(release): v0.4.0 (#99)')
    assert not subject_ok('0.4.0', 'chore(release): v0.3.1 (#99)')
    assert not subject_ok('0.4.0', 'ci: add the ticket selector')
    assert not subject_ok('0.4.0', 'chore(release): v0.4.0x')


GENERATED_ROOTS = (
    'gen/tests/golden',
    'examples/cmake_minimal/lib',
    'ports/posix/src',
    'cpp/include',
)


def test_the_release_stages_every_generated_file_that_states_the_version():
    """`make regen` rewrites the stamped files; the cut must commit each one.

    The staged set is a hand-kept list, so a golden whose banner the regen
    does not reach, or one the list does not name, would leave the release
    commit with a stale stamp and the release PR red.
    """
    listed = {
        line
        for line in (ROOT / 'scripts' / 'release-files.list').read_text(encoding='utf-8').split()
        if line and not line.startswith('#')
    }
    flagged = {
        str(path.relative_to(ROOT))
        for root in GENERATED_ROOTS
        for path in (ROOT / root).rglob('*')
        if path.is_file() and 'Generated by r2s-gen ' in path.read_text(encoding='utf-8')
    }
    assert flagged, 'no generated file states the generator version'
    assert sorted(flagged - listed) == []


VERSIONED_TESTS = [
    'gen/tests/test_version.py',
    'gen/tests/test_actions.py',
    'gen/tests/test_emit_actions.py',
    'gen/tests/test_emit_services.py',
    'gen/tests/test_emit_types.py',
    'gen/tests/test_emit_descriptors.py',
    'gen/tests/test_emit_topics.py',
    'gen/tests/test_bundle.py',
    'gen/tests/test_layouts.py',
    'gen/tests/test_posix_generated.py',
    'gen/tests/test_cpp.py',
]


def cut_fixture_base(tmp_path, version=None):
    """A copy of the tree in a fresh repository, one releasable commit, uncut.

    `version`, when given, stands in for the tree's VERSION, as on a tree
    whose last release is that version.
    """
    cut = tmp_path / 'cut'
    shutil.copytree(ROOT, cut, ignore=shutil.ignore_patterns('.git'))
    if version is not None:
        (cut / 'VERSION').write_text(f'{version}\n', encoding='utf-8')
    init_repo(cut)
    git(cut, 'add', '.')
    git(cut, 'commit', '-q', '-m', 'chore: cut fixture base')
    # The last release is the tree's own VERSION: without its tag, git-cliff
    # starts over at its initial version, which a released tree already has.
    released = (cut / 'VERSION').read_text(encoding='utf-8').strip()
    git(cut, 'tag', f'v{released}')
    git(cut, 'commit', '-q', '--allow-empty', '-m', 'feat(core): cut fixture')
    return cut


def cut_fixture(tmp_path, version=None):
    """A copy of the tree in a fresh repository, cut with release.sh --bump patch."""
    cut = cut_fixture_base(tmp_path, version)
    result = subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'release.sh'), '--bump', 'patch'],
        cwd=cut,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    return cut


def test_a_cut_after_a_release_moves_past_it(tmp_path):
    cut = cut_fixture(tmp_path, version='0.1.0')
    assert (cut / 'VERSION').read_text(encoding='utf-8').strip() == '0.1.1'
    committed = subprocess.run(
        ['git', 'show', '--name-only', '--format=', 'HEAD'],
        cwd=cut,
        capture_output=True,
        text=True,
    ).stdout.split()
    assert 'VERSION' in committed


def test_a_version_bump_alone_leaves_the_capacity_digest_matching(tmp_path):
    """The cut stamps the version into files the capacity digest hashes under cpp/.

    The banners a stamp rewrites move the digest without moving a measured
    byte, so the cut refreshes it the way it regenerates the goldens: a
    release commit carries the digest of its own tree, every measured row
    stays put, and the budgets gate is green with nothing hand-pushed.
    """
    cut = cut_fixture(tmp_path)
    check = subprocess.run(
        [sys.executable, str(cut / 'tools' / 'capacity_report.py'), 'check'],
        cwd=cut,
        capture_output=True,
        text=True,
    )
    assert check.returncode == 0, check.stdout + check.stderr
    status = subprocess.run(
        ['git', 'status', '--porcelain'], cwd=cut, capture_output=True, text=True
    )
    assert status.stdout == '', status.stdout
    committed = json.loads((cut / 'tools' / 'capacity_measurements.json').read_text())
    original = json.loads((ROOT / 'tools' / 'capacity_measurements.json').read_text())
    assert committed['inputs'] != original['inputs']
    for name in ('frames', 'boards', 'topics', 'services', 'ceiling'):
        assert committed[name] == original[name], name


def test_the_cut_refuses_a_tree_that_already_drifted(tmp_path):
    """The digest refresh may only correct the stamp, so a drifted cut stops.

    release.sh checks the tree against its measurements before it stamps: a
    source change nobody remeasured fails there, so the digest the cut writes
    can never stand in for a measurement.
    """
    cut = cut_fixture_base(tmp_path)
    before = (cut / 'VERSION').read_text(encoding='utf-8').strip()
    core = cut / 'core' / 'src' / 'session.c'
    core.write_text(core.read_text(encoding='utf-8') + '\n/* drift */\n', encoding='utf-8')
    git(cut, 'commit', '-q', '-am', 'feat(core): a source move')
    result = subprocess.run(
        ['bash', str(ROOT / 'scripts' / 'release.sh'), '--bump', 'patch'],
        cwd=cut,
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0, result.stdout + result.stderr
    assert 'measured a different tree' in result.stdout + result.stderr
    # The stamp comes after the check, so a refusal leaves the version alone.
    assert (cut / 'VERSION').read_text(encoding='utf-8').strip() == before


def test_a_simulated_cut_leaves_the_versioned_tests_green(tmp_path):
    """A release.sh --bump patch on the real tree regenerates the stamped files.

    The copy carries the checked-in banners, so without the cut-time
    regeneration the versioned golden, layout and packaging tests fail. The
    commit itself must carry every carrier: a hand-kept git add list that
    misses one would leave the tree green and the release red.
    """
    cut = cut_fixture(tmp_path)
    version = (cut / 'VERSION').read_text(encoding='utf-8').strip()
    assert version != '0.0.0', version
    for rel in STAMPED:
        assert version in (cut / rel).read_text(encoding='utf-8'), rel
    committed = subprocess.run(
        ['git', 'show', '--name-only', '--format=', 'HEAD'],
        cwd=cut,
        capture_output=True,
        text=True,
    ).stdout.split()
    for rel in (
        'VERSION',
        'CHANGELOG.md',
        'gen/r2s_gen/version.py',
        'core/package.xml',
        'cpp/package.xml',
        'ports/arduino/package.xml',
        'gen/package.xml',
        'rosidl/r2s_rosidl/package.xml',
        'bridge/r2s_bridge/package.xml',
        'bridge/r2s_bridge_tests/package.xml',
        'examples/r2s_examples/package.xml',
        'ros2serial/package.xml',
        *STAMPED,
    ):
        assert rel in committed, rel
    status = subprocess.run(
        ['git', 'status', '--porcelain'], cwd=cut, capture_output=True, text=True
    )
    assert status.stdout == '', status.stdout
    passed = subprocess.run(
        [sys.executable, '-m', 'pytest', *VERSIONED_TESTS], cwd=cut, capture_output=True, text=True
    )
    assert passed.returncode == 0, passed.stdout + passed.stderr
