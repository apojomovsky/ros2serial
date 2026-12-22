# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The release artifacts: an Arduino library that compiles, and the Python sdist and wheel."""

import json
import re
import shutil
import subprocess
import sys
import tarfile
import time
import zipfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'build-release-artifacts.sh'

sys.path.insert(0, str(ROOT / 'gen'))

from r2s_gen import bundle  # noqa: E402
from r2s_gen import layouts  # noqa: E402


def sdist_from_clean_copy(tmp_path: Path) -> tuple[Path, Path]:
    """An sdist built from a clean copy of the tree, as the ticket reproduces it."""
    work = tmp_path / 'work'
    shutil.copytree(
        ROOT / 'gen',
        work / 'gen',
        ignore=shutil.ignore_patterns(
            '__pycache__', '*.egg-info', 'build', 'dist', 'firmware_stage'
        ),
    )
    shutil.copytree(ROOT / 'cpp', work / 'cpp', ignore=shutil.ignore_patterns('__pycache__'))
    for directory in ('core/include', 'core/src', 'ports/arduino', 'examples'):
        shutil.copytree(ROOT / directory, work / directory)
    dist = tmp_path / 'dist'
    dist.mkdir()
    result = subprocess.run(
        ['python3', 'setup.py', '-q', 'sdist', '--dist-dir', str(dist)],
        cwd=work / 'gen',
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    (tarball,) = sorted(dist.glob('r2s_gen-*.tar.gz'))
    return work, tarball


def build(tmp_path: Path, *args: str) -> tuple[Path, subprocess.CompletedProcess]:
    out = tmp_path / 'dist'
    result = subprocess.run(
        ['bash', str(SCRIPT), '--out', str(out), *args], capture_output=True, text=True
    )
    return out, result


def test_the_arduino_zip_stages_the_bundle_and_the_core(tmp_path):
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (zip_path,) = sorted(out.glob('ros2serial-arduino-*.zip'))
    names = zipfile.ZipFile(zip_path).namelist()
    for name in (
        'ros2serial/library.properties',
        'ros2serial/src/ros2serial.h',
        'ros2serial/src/r2s_bundled.h',
        'ros2serial/src/r2s_bundled.c',
        'ros2serial/src/r2s/r2s_codec.h',
        'ros2serial/src/session.c',
        'ros2serial/src/r2s/runtime.hpp',
        'ros2serial/src/r2s/dispatch.hpp',
        'ros2serial/src/r2s/registry.hpp',
        'ros2serial/src/r2s/service.hpp',
        'ros2serial/src/r2s/action.hpp',
        'ros2serial/src/runtime.cpp',
        'ros2serial/src/service.cpp',
        'ros2serial/src/action.cpp',
        'ros2serial/src/r2s_arduino_port.cpp',
        'ros2serial/src/std_msgs/msg/float32.hpp',
    ):
        assert name in names, name
    assert not [name for name in names if name.endswith('test_reset.c')]
    assert sorted(out.glob('r2s_gen-*.tar.gz')) and sorted(out.glob('r2s_gen-*.whl'))


def test_the_arduino_zip_is_the_platformio_artifact(tmp_path):
    """PlatformIO installs Arduino-format libraries, so the release ships no
    separate PlatformIO package: the Arduino zip carries the manifests, the
    sources under src/ and the flags the PlatformIO layout expects."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (zip_path,) = sorted(out.glob('ros2serial-arduino-*.zip'))
    staged = tmp_path / 'pio'
    with zipfile.ZipFile(zip_path) as archive:
        archive.extractall(staged)
    lib = staged / 'ros2serial'
    props = (lib / 'library.properties').read_text(encoding='utf-8').splitlines()
    version = (ROOT / 'VERSION').read_text(encoding='utf-8').strip()
    assert 'name=ros2serial' in props
    assert f'version={version}' in props
    assert 'architectures=avr,esp32' in props
    files = [path for path in lib.rglob('*') if path.is_file()]
    assert files, 'the zip stages no files'
    # An Arduino library keeps its sketches beside src/, which is what the
    # IDE's File > Examples menu lists. The licence texts ride at the root
    # beside the manifests.
    assert not [
        path
        for path in files
        if path.relative_to(lib).parts[0] not in ('src', 'examples')
        and path.name
        not in ('library.properties', 'r2s_sources.txt', 'LICENSE', 'THIRD_PARTY_NOTICES')
    ], 'every staged file but the manifests and the licence texts sits under src/ or examples/'
    for name in (
        'src/ros2serial.h',
        'src/r2s_bundled.h',
        'src/r2s_bundled.c',
        'src/r2s_arduino_port.cpp',
        'src/r2s_arduino_port.h',
        'src/r2s/r2s_codec.h',
        'src/r2s/service.hpp',
        'src/r2s/action.hpp',
        'src/runtime.cpp',
        'src/service.cpp',
        'src/action.cpp',
    ):
        assert (lib / name).is_file(), name
    defines = layouts.build_defines((lib / 'src/r2s_bundled.h').read_text(encoding='utf-8'))
    assert 'R2S_WITH_CODEC' in defines
    for prefix in ('R2S_MAX_FRAME=', 'R2S_MAX_NEST='):
        matches = [define for define in defines if define.startswith(prefix)]
        assert len(matches) == 1, defines
        assert matches[0].removeprefix(prefix).isdigit(), defines


SHIPPED_EXAMPLES = (
    'hello',
    'blink',
    'button',
    'button_led',
    'minimal',
    'range',
    'servo',
    'static',
    'tutorial',
    'xmacro',
    'xmacro_c',
)


def test_the_tutorial_page_opens_only_shipped_examples():
    """The tutorial page opens sketches from the IDE menu, which lists the shipped library.

    A menu entry the ZIP lacks sends a Library Manager reader nowhere, so
    every sketch the page opens through File > Examples > ros2serial must ship.
    """
    entries = re.findall(
        r'File > Examples > ros2serial > (\w+)',
        (ROOT / 'docs' / 'tutorial.md').read_text(encoding='utf-8'),
    )
    assert entries, 'the tutorial page names no IDE menu entry'
    for entry in entries:
        assert entry in SHIPPED_EXAMPLES, (
            f'docs/tutorial.md opens {entry}, which the ZIP never ships'
        )


def test_the_arduino_zip_ships_the_examples_a_first_run_opens(tmp_path):
    """An Arduino library lists examples/ at the IDE's File > Examples menu."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (zip_path,) = sorted(out.glob('ros2serial-arduino-*.zip'))
    names = zipfile.ZipFile(zip_path).namelist()

    for name in SHIPPED_EXAMPLES:
        assert f'ros2serial/examples/{name}/{name}.ino' in names, name
    # The channel examples need a feature flag and a frame limit, so the
    # shipped library does not configure them and they stay out.
    for name in ('action', 'service', 'xmacro_custom', 'pio_hello'):
        assert not [entry for entry in names if f'/examples/{name}/' in entry], name
    assert 'ros2serial/src/r2s_config.h' in names


def readme_ide_section() -> str:
    """The README's Arduino IDE route: Path A plus the tutorial it defers to."""
    lines = (ROOT / 'README.md').read_text(encoding='utf-8').splitlines()
    start = lines.index('### Path A: Arduino IDE, step by step')
    end = next(
        (number for number in range(start + 1, len(lines)) if lines[number].startswith('#')),
        len(lines),
    )
    route = '\n'.join(lines[start:end])
    tutorial = (ROOT / 'docs' / 'tutorial.md').read_text(encoding='utf-8')
    begin = tutorial.index('## 1. Install the library')
    finish = tutorial.index('## 3. Select the board and port, then upload')
    return route + '\n' + tutorial[begin:finish]


SENTENCE = re.compile(r'(?<=[.!?])\s+')
# A sentence that denies the archive a thing, or sends the reader elsewhere for
# it, is the drift this gate exists to stop; a phrase list would only catch the
# wording the last reread already removed.
SECOND_SOURCE = re.compile(
    r'\b(?:no|not|without|never|lacks?|unless|generat\w*|r2s-arduino)\b', re.IGNORECASE
)


def claims_absent(section: str, thing: str) -> list[str]:
    """Every sentence of the IDE block that puts ``thing`` out of the archive's reach."""
    return [
        sentence
        for sentence in SENTENCE.split(section)
        if re.search(thing, sentence, re.IGNORECASE) and SECOND_SOURCE.search(sentence)
    ]


def test_the_readme_ide_route_states_what_the_zip_holds(tmp_path):
    """The README's IDE block and the archive agree, in both directions.

    A reader adds the ZIP and expects the menu it describes. Promising examples
    the archive lacks sends them to a second route, and so does offering one the
    archive ships. The frame limit follows the same rule: the archive either
    carries `src/r2s_config.h` or the block hands the reader a property to type.
    """
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (zip_path,) = sorted(out.glob('ros2serial-arduino-*.zip'))
    names = zipfile.ZipFile(zip_path).namelist()
    section = readme_ide_section()

    ships_examples = any(name.endswith('.ino') and '/examples/' in name for name in names)
    assert ships_examples, 'the release ZIP stages no sketch'
    assert ('File > Examples > ros2serial' in section) is ships_examples
    assert claims_absent(section, r'examples?') == [], (
        'the README puts the shipped examples out of the archive reach'
    )

    # #675 made the archive configure its own build, so the block may only tell
    # a reader nothing needs configuring while the file is really in it.
    carries_limit = 'ros2serial/src/r2s_config.h' in names
    assert carries_limit, 'the release ZIP stages no r2s_config.h'
    assert claims_absent(section, r'frame[ -]limit') == [], (
        'the README asks the IDE build for a limit the archive already carries'
    )
    for property_name in ('platform.local.txt', 'compiler.c.extra_flags'):
        assert property_name not in section, (
            f'the README asks for {property_name} though the archive carries src/r2s_config.h'
        )


def _plain_compile(library, sketch, board, work):
    return subprocess.run(
        [
            'arduino-cli',
            'compile',
            '--fqbn',
            f'arduino:avr:{board}',
            '--library',
            str(library),
            '--output-dir',
            str(work / f'{sketch}-{board}'),
            str(library / 'examples' / sketch),
        ],
        capture_output=True,
        text=True,
        timeout=600,
    )


@pytest.mark.skipif(shutil.which('arduino-cli') is None, reason='arduino-cli is not installed')
def test_the_shipped_examples_compile_with_no_build_properties(tmp_path):
    """The IDE route: the library alone configures the build (#670)."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (zip_path,) = sorted(out.glob('ros2serial-arduino-*.zip'))
    staged = tmp_path / 'staged'
    with zipfile.ZipFile(zip_path) as archive:
        archive.extractall(staged)
    library = staged / 'ros2serial'
    work = tmp_path / 'work'
    work.mkdir()

    for sketch in ('hello', 'button_led', 'tutorial'):
        for board in ('uno', 'mega'):
            compiled = _plain_compile(library, sketch, board, work)
            assert compiled.returncode == 0, compiled.stdout + compiled.stderr


def test_an_unknown_distro_fails_loudly(tmp_path):
    out, result = build(tmp_path, '--distro', 'humble')
    assert result.returncode == 1
    assert 'unknown distro' in result.stdout + result.stderr


def test_a_missing_option_value_is_usage(tmp_path):
    result = subprocess.run(['bash', str(SCRIPT), '--out'], capture_output=True, text=True)
    assert result.returncode == 2 and 'usage' in result.stdout


def test_a_suffixed_version_is_refused_before_any_artifact(tmp_path):
    """Pre-releases ship nowhere: the artifact build and set_version both
    take major.minor.patch only, the same plain versions the publish
    attaches with its fixed Latest flag."""
    stage = tmp_path / 'tree'
    (stage / 'scripts').mkdir(parents=True)
    shutil.copy2(SCRIPT, stage / 'scripts' / 'build-release-artifacts.sh')
    (stage / 'VERSION').write_text('0.2.0-rc.1\n', encoding='utf-8')
    build = subprocess.run(
        ['bash', 'scripts/build-release-artifacts.sh', '--out', 'dist'],
        cwd=stage,
        capture_output=True,
        text=True,
    )
    assert build.returncode == 1, build.stdout + build.stderr
    assert 'major.minor.patch' in build.stderr, build.stdout + build.stderr
    assert not (stage / 'dist').exists(), 'a refused version still staged artifacts'
    version = subprocess.run(
        ['python3', str(ROOT / 'scripts' / 'set_version.py'), '0.2.0-rc.1', str(stage)],
        capture_output=True,
        text=True,
    )
    assert version.returncode == 2, version.stdout + version.stderr
    assert 'not a version' in version.stderr, version.stdout + version.stderr


def test_the_python_build_leaves_the_tree_alone(tmp_path):
    """The sdist and wheel build from a throwaway copy, so no staging lands in gen/."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    assert sorted(out.glob('r2s_gen-*.tar.gz')) and sorted(out.glob('r2s_gen-*.whl'))
    assert not (ROOT / 'gen' / 'cpp').exists()


def test_the_sdist_builds_from_gen_alone(tmp_path):
    """The sdist needs no sibling tree: the generator package builds from its own directory."""
    work = tmp_path / 'work'
    shutil.copytree(
        ROOT / 'gen',
        work / 'gen',
        ignore=shutil.ignore_patterns('__pycache__', '*.egg-info', 'build', 'dist'),
    )
    dist = tmp_path / 'dist'
    dist.mkdir()
    result = subprocess.run(
        ['python3', 'setup.py', '-q', 'sdist', '--dist-dir', str(dist)],
        cwd=work / 'gen',
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    (tarball,) = sorted(dist.glob('r2s_gen-*.tar.gz'))
    with tarfile.open(tarball) as archive:
        names = archive.getnames()
    assert not any('..' in entry for entry in names)
    assert not any('/cpp/' in entry or '/firmware/' in entry for entry in names)


def test_installing_the_sdist_ships_no_firmware_trees(tmp_path):
    """An install from the sdist carries the generator but no firmware: the
    trees arrive through the installed ROS shares, and the library command
    fails naming the package instead of shipping an incomplete library."""
    _, tarball = sdist_from_clean_copy(tmp_path)
    venv = tmp_path / 'venv'
    created = subprocess.run(
        [sys.executable, '-m', 'venv', '--system-site-packages', str(venv)],
        capture_output=True,
        text=True,
    )
    assert created.returncode == 0, created.stderr
    installed = subprocess.run(
        [
            str(venv / 'bin' / 'pip'),
            'install',
            '--no-index',
            '--no-build-isolation',
            # The venv hides the image's pip packages, so an offline install
            # takes no dependencies: the image already provides them.
            '--no-deps',
            '--disable-pip-version-check',
            str(tarball),
        ],
        capture_output=True,
        text=True,
    )
    assert installed.returncode == 0, installed.stdout + installed.stderr
    site_packages = next((venv / 'lib').glob('python*/site-packages'))
    assert not (site_packages / 'r2s_gen' / 'cpp').exists()
    assert not (site_packages / 'r2s_gen' / 'firmware').exists()
    staged = subprocess.run(
        [str(venv / 'bin' / 'r2s-arduino'), 'library', '--out', str(tmp_path / 'library')],
        cwd=tmp_path,
        capture_output=True,
        text=True,
    )
    assert staged.returncode != 0
    assert 'r2s_core' in staged.stderr
    assert not (tmp_path / 'library').exists()


def test_release_wheel_contains_no_firmware_assets(tmp_path):
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (wheel,) = sorted(out.glob('r2s_gen-*.whl'))
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
    assert not [name for name in names if '/firmware/' in name or '/cpp/' in name]


def snapshot_packages() -> dict[str, set[str]]:
    """Every message package the snapshots carry, per distro, from the tree itself."""
    return {
        distro: {
            path.name
            for path in (ROOT / 'gen' / 'r2s_gen' / 'snapshots' / distro).iterdir()
            if path.is_dir()
        }
        for distro in bundle.DISTROS
    }


COMMIT = re.compile(r'[0-9a-f]{40}')


def readme_snapshot_commits() -> dict[str, list[str]]:
    """Every pinned upstream commit per distro, from the snapshots README table."""
    text = (ROOT / 'gen' / 'r2s_gen' / 'snapshots' / 'README.md').read_text(encoding='utf-8')
    rows = {}
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped.startswith('|'):
            continue
        cells = [cell.strip().strip('`') for cell in stripped.strip('|').split('|')]
        if (
            len(cells) == 4
            and cells[0] in bundle.DISTROS
            and all(COMMIT.fullmatch(cell) for cell in cells[1:])
        ):
            rows[cells[0]] = cells[1:]
    assert set(rows) == set(bundle.DISTROS), 'the snapshots README pins no commit table'
    return rows


def notices_text() -> str:
    """The checked-in third-party notices the artifacts must carry byte-identical."""
    return (ROOT / 'THIRD_PARTY_NOTICES').read_text(encoding='utf-8')


def notices_table() -> dict[str, tuple[str, str]]:
    """Every message package row of the notices table, mapped to licence and repo."""
    rows = {}
    for line in notices_text().splitlines():
        stripped = line.strip()
        if not stripped.startswith('|'):
            continue
        cells = [cell.strip() for cell in stripped.strip('|').split('|')]
        if len(cells) == 3 and cells[0] in PACKAGE_REPOS:
            rows[cells[0]] = (cells[1], cells[2])
    return rows


def test_the_notices_cover_every_bundled_message_package():
    """The notices name every snapshotted message package with its pins."""
    text = notices_text()
    packages = snapshot_packages()
    first, *rest = (packages[distro] for distro in sorted(packages))
    assert all(other == first for other in rest), 'distros snapshot different package sets'
    for name in sorted(first):
        assert name in text, name
    assert 'Apache-2.0' in text and 'BSD-3-Clause' in text
    # A swapped licence cell would still pass the substring checks above, so
    # each table row must carry its own package's licence and repository.
    table = notices_table()
    assert set(table) == set(first), 'the notices table and the snapshots name different packages'
    for package, (repo, licence) in sorted(PACKAGE_REPOS.items()):
        assert table[package] == (licence, repo), package
    for distro, hashes in sorted(readme_snapshot_commits().items()):
        for commit in hashes:
            assert commit in text, (distro, commit)


def test_the_zip_contains_the_licence_texts(tmp_path):
    """The Arduino zip carries the MIT licence and the third-party notices."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (zip_path,) = sorted(out.glob('ros2serial-arduino-*.zip'))
    archive = zipfile.ZipFile(zip_path)
    assert 'ros2serial/LICENSE' in archive.namelist()
    assert 'ros2serial/THIRD_PARTY_NOTICES' in archive.namelist()
    assert archive.read('ros2serial/LICENSE') == (ROOT / 'LICENSE').read_bytes()
    assert (
        archive.read('ros2serial/THIRD_PARTY_NOTICES')
        == (ROOT / 'THIRD_PARTY_NOTICES').read_bytes()
    )


def licensed_names(names: list[str], leaf: str) -> list[str]:
    """Every archive member carrying one licence leaf, whatever its directory."""
    return [name for name in names if name == leaf or name.endswith('/' + leaf)]


def test_the_sdist_contains_the_licence_texts(tmp_path):
    """The sdist carries the MIT licence and the third-party notices on top."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (tarball,) = sorted(out.glob('r2s_gen-*.tar.gz'))
    with tarfile.open(tarball) as archive:
        names = archive.getnames()
        for leaf in ('LICENSE', 'THIRD_PARTY_NOTICES'):
            (member,) = licensed_names(names, leaf)
            assert archive.extractfile(member).read() == (ROOT / leaf).read_bytes()


def test_the_wheel_contains_the_licence_texts(tmp_path):
    """The wheel carries the MIT licence and the third-party notices."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (wheel,) = sorted(out.glob('r2s_gen-*.whl'))
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        for leaf in ('LICENSE', 'THIRD_PARTY_NOTICES'):
            (member,) = licensed_names(names, leaf)
            assert archive.read(member) == (ROOT / leaf).read_bytes()


# The upstream repository and the SPDX licence id of every message package the
# release bundles, pinned against the snapshot tree and the notices by the
# tests below. The column selects the repo's commit in the README table.
PACKAGE_REPOS = {
    'builtin_interfaces': ('https://github.com/ros2/rcl_interfaces', 'Apache-2.0'),
    'geometry_msgs': ('https://github.com/ros2/common_interfaces', 'Apache-2.0'),
    'rcl_interfaces': ('https://github.com/ros2/rcl_interfaces', 'Apache-2.0'),
    'sensor_msgs': ('https://github.com/ros2/common_interfaces', 'Apache-2.0'),
    'std_msgs': ('https://github.com/ros2/common_interfaces', 'Apache-2.0'),
    'std_srvs': ('https://github.com/ros2/common_interfaces', 'Apache-2.0'),
    'tf2_msgs': ('https://github.com/ros2/geometry2', 'BSD-3-Clause'),
}
REPO_COLUMN = {
    'https://github.com/ros2/common_interfaces': 0,
    'https://github.com/ros2/rcl_interfaces': 1,
    'https://github.com/ros2/geometry2': 2,
}


def test_the_build_emits_an_spdx_sbom_next_to_the_artifacts(tmp_path):
    """The release directory carries an SPDX SBOM naming every bundled package."""
    out, result = build(tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    (sbom_path,) = sorted(out.glob('sbom.spdx.json'))
    doc = json.loads(sbom_path.read_text(encoding='utf-8'))
    assert doc['spdxVersion'] == 'SPDX-2.3'
    assert doc['dataLicense'] == 'CC0-1.0'
    assert doc['name'] == 'ros2serial'
    version = (ROOT / 'VERSION').read_text(encoding='utf-8').strip()
    assert version in doc['documentNamespace']
    by_name = {package['name']: package for package in doc['packages']}
    assert set(snapshot_packages()['jazzy']) <= set(by_name)
    commits = readme_snapshot_commits()['jazzy']
    for package, (repo, licence) in sorted(PACKAGE_REPOS.items()):
        assert package in by_name, package
        entry = by_name[package]
        assert entry['licenseDeclared'] == licence, package
        assert entry['downloadLocation'] == repo, package
        assert commits[REPO_COLUMN[repo]] in entry['versionInfo'], package


def test_two_builds_of_one_tree_agree_byte_for_byte(tmp_path):
    """The zip, sdist and wheel carry no build-time timestamps, so a user
    who rebuilds a release from its tag gets the very bytes it attached."""
    first, result = build(tmp_path / 'first')
    assert result.returncode == 0, result.stdout + result.stderr
    # The clock moves on between the builds, so any file or archive header
    # stamped with the wall clock differs.
    time.sleep(2)
    second, result = build(tmp_path / 'second')
    assert result.returncode == 0, result.stdout + result.stderr
    names = sorted(path.name for path in first.iterdir())
    assert names == sorted(path.name for path in second.iterdir())
    for pattern in ('ros2serial-arduino-*.zip', 'r2s_gen-*.tar.gz', 'r2s_gen-*.whl'):
        assert sorted(first.glob(pattern)), pattern
    differ = [
        name for name in names if (first / name).read_bytes() != (second / name).read_bytes()
    ]
    assert not differ, 'artifacts differ between two builds: ' + ', '.join(differ)
