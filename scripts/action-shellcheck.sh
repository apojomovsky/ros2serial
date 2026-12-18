#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Shellcheck the composite actions' run blocks at warning severity.
# actionlint only reads workflows: handed a composite action it fails on
# the missing jobs section, so each run block is extracted to its own
# file and checked with the same severity as the repository scripts.
# Usage: action-shellcheck.sh [FILE...]: defaults to the composite actions.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2

command -v shellcheck >/dev/null 2>&1 || {
  echo "shellcheck not found: run it in the dev image" >&2
  exit 1
}
actions=("$@")
[ "$#" -gt 0 ] || actions=(.github/actions/*/action.yml)
picked=()
for candidate in "${actions[@]}"; do
  [ -f "$candidate" ] && picked+=("$candidate")
done
[ "${#picked[@]}" -gt 0 ] || exit 0

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 - "$tmp" "${picked[@]}" <<'EOF'
"""Extract every run block of the given composite actions to .bash files."""
import sys
from pathlib import Path

import yaml

outdir = Path(sys.argv[1])
for name in sys.argv[2:]:
    path = Path(name)
    doc = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
    steps = (doc.get('runs') or {}).get('steps') or []
    if not isinstance(steps, list):
        continue
    for index, step in enumerate(steps):
        body = step.get('run') if isinstance(step, dict) else None
        if not body:
            continue
        stem = path.parent.name if path.name == 'action.yml' else path.stem
        text = str(body)
        (outdir / f'{stem}-{index}.bash').write_text(
            text if text.endswith('\n') else text + '\n', encoding='utf-8'
        )
EOF
shopt -s nullglob
blocks=("$tmp"/*.bash)
[ "${#blocks[@]}" -gt 0 ] || exit 0
shellcheck -S warning -x "${blocks[@]}"
