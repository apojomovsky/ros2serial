#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Report one weekly release rehearsal run on a single issue. A red
# scheduled run opens the issue or comments on the open one, and the next
# green run closes it. The title stays fixed so every week lands on the
# same thread instead of opening a new one. Each failure names the weekly
# job that failed and links its page, beside the dispatched run the job
# watched when the job log names one.
# Usage: report-release-rehearsal.sh [--close] <run-id>
set -uo pipefail
close=0
if [ "${1:-}" = --close ]; then close=1; shift; fi
[ $# -eq 1 ] || { echo "usage: report-release-rehearsal.sh [--close] <run-id>" >&2; exit 2; }
[ -n "${GH_REPO:-}" ] || { echo "GH_REPO is not set" >&2; exit 2; }
run=$1
server=${GITHUB_SERVER_URL:-https://github.com}
title="Release rehearsal failed"
# gh takes no --arg: the filter reads the title from the environment, so
# no character in it can change the filter.
open=$(title="$title" gh issue list --state open --limit 1000 --json number,title --jq 'env.title as $title | .[] | select(.title == $title) | .number') || exit 1
if [ "$close" = 1 ]; then
  if [ -n "$open" ]; then
    tmp=$(mktemp) || exit 1
    {
      echo "The scheduled release rehearsal is green again:"
      echo "$server/$GH_REPO/actions/runs/$run"
    } >"$tmp"
    gh issue comment "$open" --body-file "$tmp" || { rm -f "$tmp"; exit 1; }
    rm -f "$tmp"
    gh issue close "$open" --comment "Closed by the green scheduled run $run." || exit 1
  else
    echo "no open rehearsal issue in $GH_REPO"
  fi
  exit 0
fi
failed=$(gh run view "$run" --json jobs --jq '.jobs[] | select(.conclusion == "failure" or .conclusion == "cancelled") | "\(.databaseId) \(.name) \(.conclusion)"') || exit 1
[ -n "$failed" ] || { echo "no failed jobs in run $run"; exit 0; }
tmp=$(mktemp) || exit 1
{
  echo "The scheduled release rehearsal concluded with a failure:"
  echo
  while IFS= read -r row; do
    id=${row%% *}
    rest=${row#* }
    conclusion=${rest##* }
    name=${rest% *}
    echo "- $name $conclusion: $server/$GH_REPO/actions/runs/$run/job/$id"
    watched=$(gh run view --job "$id" --log 2>/dev/null | grep -o "$server/[^ ]*/actions/runs/[0-9]*" | head -1) || watched=""
    if [ -n "$watched" ]; then
      echo "  watched: $watched"
    fi
  done <<<"$failed"
} >"$tmp"
if [ -n "$open" ]; then
  gh issue comment "$open" --body-file "$tmp" || { rm -f "$tmp"; exit 1; }
else
  gh issue create --title "$title" --label bug --label priority:high --body-file "$tmp" || { rm -f "$tmp"; exit 1; }
fi
rm -f "$tmp"
