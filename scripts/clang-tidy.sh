#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Advisory clang-tidy run over bridge/ and cpp/. Part of the LINT section
# of the suite: it runs the bugprone, cert and clang-analyzer checks over
# the hand-written bridge and C++ sources, prints the recorded baseline
# from ci/clang-tidy-baseline.txt, and warns on drift without failing, so
# the gate stays non-blocking until the cleanup tickets land. Only a run
# that analyses nothing fails: a silent pass over missing files would
# look like a clean tree.
#
# The run is per file with the repository's own include dirs and no
# compilation database, so findings the database would refine stay a
# follow-up: what these checks report today is what the baseline records.
# R2S_CLANG_TIDY_BIN points at another clang-tidy (the tests stub it),
# R2S_CLANG_TIDY_BASELINE at another baseline file, and extra arguments
# replace the default file discovery.
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2

ver=$(grep '^CLANG_TIDY_VERSION=' "$root/ci/versions.env" | cut -d= -f2)
[ -n "$ver" ] || {
  echo "clang-tidy: ci/versions.env names no CLANG_TIDY_VERSION" >&2
  exit 1
}
tidy=${R2S_CLANG_TIDY_BIN:-clang-tidy}
if [ -n "${R2S_CLANG_TIDY_BIN:-}" ]; then
  [ -x "$tidy" ] || {
    echo "clang-tidy: R2S_CLANG_TIDY_BIN names no executable ($tidy)" >&2
    exit 1
  }
else
  command -v "$tidy" >/dev/null 2>&1 || {
    echo "clang-tidy not found: install the versions pinned in ci/versions.env"
    exit 1
  }
fi
version_text=$("$tidy" --version 2>&1)
case "$version_text" in
  *"version ${ver}."*) ;;
  *)
    echo "clang-tidy: version drift: want ${ver}.x, got $(printf '%s' "$version_text" | head -n 1)" >&2
    exit 1
    ;;
esac

if [ "$#" -gt 0 ]; then
  files=("$@")
else
  mapfile -t files < <(find "$root/bridge/r2s_bridge/src" "$root/cpp/src" -name '*.cpp' | sort)
fi
[ "${#files[@]}" -gt 0 ] || {
  echo "clang-tidy: no translation units found under bridge/ and cpp/" >&2
  exit 1
}

checks='bugprone-*,cert-*,clang-analyzer-*'
baseline=${R2S_CLANG_TIDY_BASELINE:-"$root/ci/clang-tidy-baseline.txt"}
[ -f "$baseline" ] || {
  echo "clang-tidy: no baseline ($baseline)" >&2
  exit 1
}
out=$(mktemp) || exit 1
trap 'rm -f "$out"' EXIT
"$tidy" --checks="$checks" --header-filter='.*' "${files[@]}" -- \
  -std=c++17 -I "$root/core/include" -I "$root/cpp/include" \
  -I "$root/bridge/r2s_bridge/include" -I "$root/bridge/r2s_bridge/src" >"$out" 2>&1 || true

# One line per finding: path | check | message, locations stripped, sorted
# for a stable baseline. Absolute paths lose the repository root, so the
# entries stay relative and portable; locations go so line shifts never
# match silently. Only the three recorded check groups count, so a missing
# third-party header stays an error in the log, never a finding.
norm=$(mktemp) || exit 1
trap 'rm -f "$out" "$norm"' EXIT
grep -E 'warning: .*\[((bugprone|cert|clang-analyzer)-[^]]*)\]' "$out" |
  sed -E -e "s#^${root}/##" -e 's#^([^:]+):[0-9]+:[0-9]+: warning: (.*) \[([^]]+)\]$#\1 | \3 | \2#' |
  sort -u >"$norm"
# A run that never reaches a translation unit fails instead of reporting
# an empty baseline: only lines carrying a diagnostic location count, so
# a prose mention of a file never passes as analysis.
diagnosed=$(grep -E -c ':[0-9]+:[0-9]+: (warning|error):' "$out" || true)
if [ "$diagnosed" -eq 0 ]; then
  echo "clang-tidy: analysed no translation unit; the tool never reached the files" >&2
  cat "$out" >&2
  exit 1
fi

recorded=$(mktemp) || exit 1
trap 'rm -f "$out" "$norm" "$recorded"' EXIT
grep -v -E '^[[:space:]]*(#|$)' "$baseline" | sed -E 's/[[:space:]]+/ /g;s/^ //;s/ $//' | sort -u >"$recorded"
count=$(wc -l <"$norm" | tr -d ' ')
echo "== clang-tidy baseline (advisory, #876; $count findings)"
echo '# path | check | message'
cat "$recorded"
while IFS= read -r line; do
  [ -n "$line" ] || continue
  grep -q -F -x "$line" "$recorded" || {
    echo "::warning::clang-tidy: new finding since baseline: $line"
  }
done <"$norm"
while IFS= read -r line; do
  [ -n "$line" ] || continue
  grep -q -F -x "$line" "$norm" || {
    echo "::warning::clang-tidy: baseline entry no longer reproduces: $line"
  }
done <"$recorded"
exit 0
