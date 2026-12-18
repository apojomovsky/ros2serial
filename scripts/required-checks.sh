#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Does the master protection ruleset require exactly the gates the
# workflows run? The farm matrix stays advisory by decision on #900, so
# only its pins setup job is required, beside the ci.yml gates and the
# title and body gates.
# Usage: required-checks.sh [owner/name]
#   exit 0  the settings match the workflow gates
#   exit 1  they drift, or the tree cannot be read
#   exit 75  gh is not available, or the settings cannot be read
set -uo pipefail
if ! command -v gh >/dev/null 2>&1; then
  echo "required-checks: gh is not installed, so the settings cannot be read" >&2
  exit 75
fi
if ! command -v python3 >/dev/null 2>&1; then
  echo "required-checks: python3 is not installed" >&2
  exit 1
fi
repo=${1:-$(gh repo view --json nameWithOwner --jq .nameWithOwner 2>/dev/null)}
if [ -z "$repo" ]; then
  echo "required-checks: no repository given and gh cannot find one" >&2
  exit 75
fi
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# The list endpoint omits each ruleset's conditions, so every ruleset
# is fetched and the branch one guarding master is kept.
if ! ids=$(gh api "repos/$repo/rulesets" --jq '.[].id' 2>/dev/null); then
  # gh refuses to run without a token, and a fork's pull request has no
  # release token. That is an unreadable setting, not a wrong one.
  echo "required-checks: the rulesets of $repo cannot be read" >&2
  exit 75
fi
settings=$(mktemp) || {
  echo "required-checks: no temporary file for the settings" >&2
  exit 1
}
trap 'rm -f "$settings"' EXIT
ruleset=""
for id in $ids; do
  if ! gh api "repos/$repo/rulesets/$id" >"$settings" 2>/dev/null; then
    continue
  fi
  if python3 -c 'import json, sys
data = json.load(open(sys.argv[1], encoding="utf-8"))
includes = ((data.get("conditions") or {}).get("ref_name") or {}).get("include", [])
sys.exit(0 if data.get("target") == "branch" and "refs/heads/master" in includes else 1)' \
    "$settings" 2>/dev/null; then
    ruleset=$id
    break
  fi
done
if [ -z "$ruleset" ]; then
  # The API hides the rulesets from a token without scope, and reports
  # them as empty or unreadable. That is not a wrong setting, it is an
  # unreadable one, so it says so rather than claiming no check is
  # required.
  echo "required-checks: the master protection ruleset is not visible to this token" >&2
  exit 75
fi
python3 "$root/scripts/required_checks.py" --root "$root" --settings "$settings"
