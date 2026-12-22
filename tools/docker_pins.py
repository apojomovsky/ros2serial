#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Every base image is digest-pinned and every download is hash-verified.

A tag-only base lets an upstream rebuild change the toolchain with no commit
here, and an unverified download lets a mirror swap bytes the same way. This
gate is the single place that says what verified means: each Dockerfile FROM
names a digest (literally or through a ci/versions.env pin), no pin carries a
Dockerfile default beside versions.env, every curl uses -f and never pipes
into a shell, every file a curl writes is checked against a pinned sha256,
and every pip install carries --require-hashes from a checked-in lock file.
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VERSIONS = ROOT / 'ci' / 'versions.env'

DOCKERFILES = (
    'Dockerfile',
    'docker/mutation/Dockerfile',
    'docker/bigendian/Dockerfile',
    'docker/esp32-qemu/Dockerfile',
)

DIGEST = re.compile(r'^[^@\s]+@sha256:[0-9a-f]{64}$')
HASH = re.compile(r'--hash=sha256:[0-9a-f]{64}')

BASE_VARS = ('ROS_IMAGE', 'UBUNTU_IMAGE')

# FROMs that name no registry image: stages defined in the same file need no
# pin, and the QEMU image layers onto the content-addressed dev image the
# check passes in, which is a build output rather than a floating tag.
FROM_VAR = re.compile(r'^\$\{([A-Za-z0-9_]+)\}$')
STAGE = re.compile(r'^FROM\s+(?:--\S+\s+)?\S+(?:\s+AS\s+([A-Za-z0-9_.-]+))?', re.IGNORECASE)
ARG_DEFAULT = re.compile(r'^\s*ARG\s+([A-Za-z0-9_]+)\s*=\s*(.*?)\s*$')
PIN_SUFFIXES = ('_IMAGE', '_VERSION', '_SHA256', '_COMMIT')


def read_pins(root: Path = ROOT) -> dict[str, str]:
    """The ci/versions.env pins, later assignments winning as in a shell."""
    found: dict[str, str] = {}
    for line in (root / 'ci' / 'versions.env').read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#') or '=' not in line:
            continue
        key, value = line.split('=', 1)
        found[key.strip()] = value.strip()
    return found


def logical_lines(text: str) -> list[str]:
    """Dockerfile lines with backslash continuations joined, one per RUN."""
    out = []
    for line in text.splitlines():
        if out and out[-1].endswith('\\'):
            out[-1] = out[-1][:-1] + line.strip()
        else:
            out.append(line.strip())
    return out


def check_base_pins(pins: dict[str, str]) -> list[str]:
    """ROS_IMAGE and the Ubuntu bases carry a digest, not a bare tag."""
    errors = []
    for var in BASE_VARS:
        if var not in pins:
            errors.append(f'ci/versions.env names no {var}')
        elif not DIGEST.match(pins[var]):
            errors.append(f'ci/versions.env: {var} is not digest-pinned: {pins[var]!r}')
    return errors


def check_froms(path: str, text: str, pins: dict[str, str]) -> list[str]:
    """Every FROM resolves to a digest pin, a local stage or the dev image."""
    errors = []
    stages = {
        match.group(1)
        for line in text.splitlines()
        if (match := STAGE.match(line.strip())) and match.group(1)
    }
    for line in text.splitlines():
        match = re.match(r'^FROM\s+(?:--\S+\s+)?(\S+)', line.strip(), re.IGNORECASE)
        if not match:
            continue
        ref = match.group(1)
        var = FROM_VAR.match(ref)
        if var:
            name = var.group(1)
            if name == 'DEV_IMAGE' or (name in pins and DIGEST.match(pins[name])):
                continue
            errors.append(f'{path}: FROM ${{{name}}} is not a digest pin in ci/versions.env')
        elif ref in stages:
            continue
        elif not DIGEST.match(ref):
            errors.append(f'{path}: tag-only FROM line: {line.strip()!r}')
    return errors


def check_arg_defaults(path: str, text: str) -> list[str]:
    """No version or image pin carries a Dockerfile default beside versions.env."""
    errors = []
    for line in text.splitlines():
        match = ARG_DEFAULT.match(line)
        if match and match.group(1).endswith(PIN_SUFFIXES):
            errors.append(f'{path} pins {match.group(1)} outside ci/versions.env')
    return errors


def segments(line: str) -> list[str]:
    """The && / || / ; separated commands of one logical Dockerfile line."""
    return [part for part in re.split(r'&&|\|\||(?<!\|);', line)]


CURL_RUN = re.compile(r'(?:^|&&|\|\||;)\s*(?:RUN\s+)?curl(\s|$)')


def check_curl(path: str, text: str) -> list[str]:
    """Every curl fails loudly on HTTP errors and never pipes into a shell."""
    errors = []
    for line in logical_lines(text):
        if line.strip().startswith('#') or not CURL_RUN.search(line):
            continue
        for part in segments(line):
            if not CURL_RUN.search('&&' + part):
                continue
            if not re.search(r'curl\s+-[A-Za-z]*f', part):
                errors.append(f'{path}: curl without -f: {line!r}')
            if '|' in part:
                errors.append(f'{path}: curl piped instead of verified: {line!r}')
    return errors


def check_download_hashes(path: str, text: str, pins: dict[str, str]) -> list[str]:
    """Every file curl writes is checked against a pinned sha256 first."""
    errors = []
    joined = '\n'.join(logical_lines(text))
    fetched = re.findall(r'curl\s+\S*-[A-Za-z]*f\S*\s+-o\s+(\S+)', joined)
    fetched += re.findall(r'-o\s+(\S+)\s+"?https?://', joined)
    checks = [
        part for line in joined.splitlines() for part in segments(line) if 'sha256sum' in part
    ]
    for target in dict.fromkeys(fetched):
        name = target.rsplit('/', 1)[-1]
        if not any(name in part or target in part for part in checks):
            errors.append(f'{path}: {target} is fetched without a sha256 check')
    for part in checks:
        for var in re.findall(r'\$\{?([A-Za-z0-9_]+)\}?', part):
            if var not in pins:
                errors.append(f'{path}: sha256 check names no pinned {var}')
            elif not re.fullmatch(r'[0-9a-f]{64}', pins[var]):
                errors.append(f'{path}: {var} is not a sha256 pin: {pins[var]!r}')
    return errors


def lock_for(text: str, root: Path) -> list[str]:
    """The checked-in lock files a Dockerfile installs its pip packages from."""
    copied = []
    for match in re.finditer(r'^COPY\s+(.*?)\s+(\S+)\s*$', text, re.MULTILINE):
        dest = match.group(2)
        for src in match.group(1).split():
            if src.startswith('--'):
                continue
            if dest.endswith('/'):
                target = dest + src.rsplit('/', 1)[-1]
            else:
                target = dest
            copied.append((src, target))
    found = []
    for line in logical_lines(text):
        if 'pip install' not in line:
            continue
        for ref in re.findall(r'-r\s+(\S+)', line):
            match = [src for src, dst in copied if dst == ref]
            if not match or not (root / match[0]).is_file():
                found.append('')
            else:
                found.append(match[0])
    return found


def check_pip(path: str, text: str, root: Path) -> list[str]:
    """Every pip install carries --require-hashes from a lock file."""
    errors = []
    for line in logical_lines(text):
        if 'pip install' not in line:
            continue
        if '--require-hashes' not in line:
            errors.append(f'{path}: pip install without --require-hashes: {line!r}')
        elif '==' in line and '-r' not in line and '--hash=' not in line:
            errors.append(f'{path}: pinned package without a hash: {line!r}')
    for lock in lock_for(text, root):
        if not lock:
            errors.append(f'{path}: pip -r names no file the Dockerfile copies in')
    return errors


def check_lock(lock: Path, pins: dict[str, str]) -> list[str]:
    """Each lock record carries a hash and tracks its versions.env version."""
    errors = []
    record: list[str] = []
    records = []
    for line in lock.read_text().splitlines():
        if record and not record[-1].endswith('\\'):
            records.append(' '.join(record))
            record = []
        stripped = line.strip()
        if not stripped or stripped.startswith('#'):
            continue
        record.append(stripped)
    if record:
        records.append(' '.join(record))
    if not records:
        errors.append(f'{lock}: the lock file holds no packages')
    for entry in records:
        match = re.match(r'^([A-Za-z0-9_.\-]+)==([^\s;]+)(.*)$', entry)
        if not match:
            errors.append(f'{lock}: not a pinned record: {entry!r}')
            continue
        name, version, rest = match.groups()
        if not HASH.search(rest):
            errors.append(f'{lock}: {name} carries no --hash')
        key = name.upper().replace('-', '_').replace('.', '_') + '_VERSION'
        if key in pins and pins[key] != version:
            errors.append(f'{lock}: {name}=={version} drifts from {key}={pins[key]}')
    return errors


def bare_args(text: str) -> list[str]:
    """ARG names a Dockerfile declares without a default."""
    names = []
    for line in text.splitlines():
        match = re.match(r'^\s*ARG\s+([A-Za-z0-9_]+)\s*$', line)
        if match:
            names.append(match.group(1))
    return names


def check_forwarding(root: Path) -> list[str]:
    """The nightly drivers forward every bare ARG from versions.env."""
    errors = []
    driver = (root / 'scripts' / 'run-bigendian.sh').read_text()
    image = (root / 'docker' / 'bigendian' / 'Dockerfile').read_text()
    for name in bare_args(image):
        if not re.search(r'--build-arg\s+"?' + name + r'=\$\(pin ' + name + r'\)"?', driver):
            errors.append(f'scripts/run-bigendian.sh forwards no {name}')
    workflow = (root / '.github' / 'workflows' / 'nightly-jobs.yml').read_text()
    image = (root / 'docker' / 'mutation' / 'Dockerfile').read_text()
    for name in bare_args(image):
        if not re.search(name + r'=\$\{\{\s*env\.' + name + r'\s*\}\}', workflow):
            errors.append(f'.github/workflows/nightly-jobs.yml forwards no {name}')
    return errors


def check_tree(root: Path = ROOT) -> list[str]:
    """Every digest, default, download and lock error in the tree."""
    errors = []
    try:
        pins = read_pins(root)
    except OSError as err:
        return [f'ci/versions.env: cannot read pins: {err}']
    errors += check_base_pins(pins)
    locks = set()
    for path in DOCKERFILES:
        text = (root / path).read_text()
        errors += check_froms(path, text, pins)
        errors += check_arg_defaults(path, text)
        errors += check_curl(path, text)
        errors += check_download_hashes(path, text, pins)
        errors += check_pip(path, text, root)
        locks.update(lock_for(text, root))
    for lock in sorted(locks):
        if lock:
            errors += check_lock(root / lock, pins)
    errors += check_forwarding(root)
    return errors


def main() -> int:
    """Fail with one line per unverified download or unpinned base."""
    errors = check_tree(ROOT)
    for error in errors:
        print(f'docker-pins: {error}')
    if errors:
        return 1
    print(f'docker-pins: {len(DOCKERFILES)} Dockerfiles verified against ci/versions.env')
    return 0


if __name__ == '__main__':
    sys.exit(main())
