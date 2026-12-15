# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""The vendored ch32fun base and the gate that pins its bytes.

`ports/ch32v/ch32fun/` carries the upstream ch32fun sources at the commit
`CH32FUN_COMMIT` names in `ci/versions.env`, plus the upstream `LICENSE`
kept verbatim. `scripts/ch32fun-drift.sh` diffs that copy against the
upstream tree at the pinned commit and fails on any difference, so an
edit to a vendored source is always a deliberate pin bump, never silent
bit rot. The gate tests below drive the script with fixture tarballs,
and pin the real tree's commit, file set and licence bytes.
"""

import hashlib
import http.server
import re
import subprocess
import tarfile
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'ch32fun-drift.sh'
VERSIONS = ROOT / 'ci' / 'versions.env'
VENDORED = ROOT / 'ports' / 'ch32v' / 'ch32fun'

UPSTREAM_FILES = (
    'README.md',
    'ch32fun.c',
    'ch32fun.h',
    'ch32fun.ld',
    'ch32fun.mk',
    'ch32h41xhw.h',
    'ch32l103hw.h',
    'ch32v003fun-bootloader.ld',
    'ch32v003hw.h',
    'ch32v10xhw.h',
    'ch32v20xhw.h',
    'ch32v30xhw.h',
    'ch32x00xhw.h',
    'ch32x03xhw.h',
    'ch5xxhw.h',
    'ch641hw.h',
)
LICENSE_SHA256 = '06a117b8054b4a68b7151ae21346922afcdb28b31698b5f7f2a3ab93c1911d50'


def pin(text: str) -> str:
    """The commit the versions text pins, or an empty string."""
    for line in text.splitlines():
        if line.startswith('CH32FUN_COMMIT='):
            return line.partition('=')[2].strip()
    return ''


def test_the_pin_is_a_full_commit_hash():
    found = pin(VERSIONS.read_text(encoding='utf-8'))
    assert re.fullmatch(r'[0-9a-f]{40}', found), found


def test_the_vendored_tree_holds_the_upstream_sources():
    names = sorted(path.name for path in VENDORED.iterdir() if path.is_file())
    assert names == sorted((*UPSTREAM_FILES, 'LICENSE')), names


def test_the_vendored_licence_matches_upstream():
    digest = hashlib.sha256((VENDORED / 'LICENSE').read_bytes()).hexdigest()
    assert digest == LICENSE_SHA256, digest


def write_fixture_tree(top: Path, commit: str) -> tuple[Path, Path, Path]:
    """A versions file, a vendored mirror and an upstream tarball in tmp."""
    upstream = top / f'ch32fun-{commit}'
    sources = upstream / 'ch32fun'
    sources.mkdir(parents=True)
    (sources / 'fw.c').write_text('int fw = 0;\n', encoding='utf-8')
    (sources / 'fw.h').write_text('extern int fw;\n', encoding='utf-8')
    (upstream / 'LICENSE').write_text('MIT License\n', encoding='utf-8')
    tarball = top / 'upstream.tar.gz'
    with tarfile.open(tarball, 'w:gz') as archive:
        archive.add(upstream, arcname=upstream.name)
    versions = top / 'versions.env'
    versions.write_text(f'CH32FUN_COMMIT={commit}\n', encoding='utf-8')
    vendored = top / 'vendored'
    vendored.mkdir()
    (vendored / 'fw.c').write_text('int fw = 0;\n', encoding='utf-8')
    (vendored / 'fw.h').write_text('extern int fw;\n', encoding='utf-8')
    (vendored / 'LICENSE').write_text('MIT License\n', encoding='utf-8')
    return versions, vendored, tarball


def run_gate(tmp_path: Path, versions: Path, vendored: Path, tarball: Path):
    """The drift script against fixture paths, never the network."""
    env = {
        'PATH': '/usr/bin:/bin:/usr/local/bin',
        'HOME': str(tmp_path),
        'R2S_CACHE_DIR': str(tmp_path / 'cache'),
        'R2S_VERSIONS_ENV': str(versions),
        'R2S_CH32FUN_DIR': str(vendored),
        'R2S_CH32FUN_TARBALL': str(tarball),
    }
    return subprocess.run(
        ['bash', str(SCRIPT)],
        cwd=ROOT,
        env=env,
        capture_output=True,
        text=True,
    )


def test_a_clean_mirror_passes_the_gate(tmp_path):
    versions, vendored, tarball = write_fixture_tree(tmp_path, 'a' * 40)
    done = run_gate(tmp_path, versions, vendored, tarball)
    assert done.returncode == 0, done.stdout + done.stderr


def test_a_one_byte_edit_fails_naming_the_file(tmp_path):
    versions, vendored, tarball = write_fixture_tree(tmp_path, 'b' * 40)
    assert run_gate(tmp_path, versions, vendored, tarball).returncode == 0
    (vendored / 'fw.c').write_text('int fx = 0;\n', encoding='utf-8')
    done = run_gate(tmp_path, versions, vendored, tarball)
    out = done.stdout + done.stderr
    assert done.returncode == 1, out
    assert 'fw.c' in out, out


def test_a_missing_vendored_file_fails_the_gate(tmp_path):
    versions, vendored, tarball = write_fixture_tree(tmp_path, 'c' * 40)
    (vendored / 'fw.h').unlink()
    done = run_gate(tmp_path, versions, vendored, tarball)
    out = done.stdout + done.stderr
    assert done.returncode == 1, out
    assert 'fw.h' in out, out


def test_an_extra_vendored_file_fails_the_gate(tmp_path):
    versions, vendored, tarball = write_fixture_tree(tmp_path, 'd' * 40)
    (vendored / 'local.h').write_text('/* ours */\n', encoding='utf-8')
    done = run_gate(tmp_path, versions, vendored, tarball)
    out = done.stdout + done.stderr
    assert done.returncode == 1, out
    assert 'local.h' in out, out


def test_a_missing_pin_fails_naming_it(tmp_path):
    versions, vendored, tarball = write_fixture_tree(tmp_path, 'e' * 40)
    versions.write_text('PYTHON_VERSION=3.12\n', encoding='utf-8')
    done = run_gate(tmp_path, versions, vendored, tarball)
    out = done.stdout + done.stderr
    assert done.returncode == 1, out
    assert 'CH32FUN_COMMIT' in out, out


def test_a_short_pin_fails_the_gate(tmp_path):
    versions, vendored, tarball = write_fixture_tree(tmp_path, 'f' * 40)
    versions.write_text('CH32FUN_COMMIT=7aa092b\n', encoding='utf-8')
    done = run_gate(tmp_path, versions, vendored, tarball)
    out = done.stdout + done.stderr
    assert done.returncode == 1, out
    assert 'CH32FUN_COMMIT' in out, out


def test_a_failed_fetch_leaves_no_partial_tarball(tmp_path):
    """A cut connection must not poison the cache: the next run retries."""
    commit = '0' * 40

    class CutHandler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            body = b'x' * 65536
            self.send_response(200)
            self.send_header('Content-Length', str(len(body) * 4))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = http.server.HTTPServer(('127.0.0.1', 0), CutHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        port = server.server_address[1]
        versions = tmp_path / 'versions.env'
        versions.write_text(f'CH32FUN_COMMIT={commit}\n', encoding='utf-8')
        (tmp_path / 'vendored').mkdir()
        env = {
            'PATH': '/usr/bin:/bin:/usr/local/bin',
            'HOME': str(tmp_path),
            'R2S_CACHE_DIR': str(tmp_path / 'cache'),
            'R2S_VERSIONS_ENV': str(versions),
            'R2S_CH32FUN_DIR': str(tmp_path / 'vendored'),
            'R2S_CH32FUN_URL_BASE': f'http://127.0.0.1:{port}',
        }
        done = subprocess.run(
            ['bash', str(SCRIPT)],
            cwd=ROOT,
            env=env,
            capture_output=True,
            text=True,
        )
    finally:
        server.shutdown()
        thread.join()
        server.server_close()
    out = done.stdout + done.stderr
    assert done.returncode == 1, out
    assert 'cannot fetch' in out, out
    partial = tmp_path / 'cache' / 'ch32fun' / f'ch32fun-{commit}.tar.gz'
    assert not partial.exists()
