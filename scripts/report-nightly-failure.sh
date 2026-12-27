#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# File one issue per failed or cancelled job of a scheduled nightly run,
# so distinct failures stay apart instead of sharing one thread. A job the
# timeout cancels reads cancelled, not failed, and files its ticket the
# same way. Each issue carries its job in the title and quotes that job's
# failure lines beside the run link. An issue already open under the same
# title gets a comment.
# Usage: report-nightly-failure.sh <run-id>
set -uo pipefail
[ $# -eq 1 ] || { echo "usage: report-nightly-failure.sh <run-id>" >&2; exit 2; }
[ -n "${GH_REPO:-}" ] || { echo "GH_REPO is not set" >&2; exit 2; }
run=$1
server=${GITHUB_SERVER_URL:-https://github.com}
failed=$(gh run view "$run" --json jobs --jq '.jobs[] | select(.conclusion == "failure" or .conclusion == "cancelled") | "\(.databaseId) \(.name) \(.conclusion)"') || exit 1
[ -n "$failed" ] || { echo "no failed jobs in run $run"; exit 0; }
while IFS= read -r row; do
  id=${row%% *}
  rest=${row#* }
  conclusion=${rest##* }
  name=${rest% *}
  if [ "$conclusion" = cancelled ]; then
    title="Nightly $name cancelled"
  else
    title="Nightly $name failed"
  fi
  lines=$(gh run view --job "$id" --log-failed 2>/dev/null | grep -E "e2e-failure:|^(FAIL|ERROR): |Processes under test stopped before tests completed|Process '.+' exited with [0-9]+" | head -30) || lines=""
  tmp=$(mktemp) || exit 1
  {
    echo "The scheduled nightly run concluded with $conclusion in job $name:"
    echo "$server/$GH_REPO/actions/runs/$run/job/$id"
    echo
    if [ -n "$lines" ]; then
      echo "Failure lines:"
      echo '```'
      printf '%s\n' "$lines"
      echo '```'
    elif [ "$conclusion" = cancelled ]; then
      echo "The job was cancelled before it finished, usually past its timeout-minutes."
    else
      echo "No failure lines matched in the failed log."
    fi
  } >"$tmp"
  # gh takes no --arg: the filter reads the title from the environment, so
  # no character in it can change the filter.
  existing=$(title="$title" gh issue list --state open --limit 1000 --json number,title --jq 'env.title as $title | .[] | select(.title == $title) | .number') || { rm -f "$tmp"; exit 1; }
  if [ -n "$existing" ]; then
    gh issue comment "$existing" --body-file "$tmp" || { rm -f "$tmp"; exit 1; }
  else
    gh issue create --title "$title" --label needs-triage --body-file "$tmp" || { rm -f "$tmp"; exit 1; }
  fi
  rm -f "$tmp"
done <<<"$failed"
