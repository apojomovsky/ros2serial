#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Print the dev image tag: a hash of everything the image is built from, so
# `make image` is a no-op when nothing changed and a new tag when anything did.
# The Python locks ride beside versions.env: without them a lock refresh would
# keep the old tag and `make image` would call the stale image up to date.
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
hash=$(cat "$root/Dockerfile" "$root/ci/versions.env" "$root/ci/requirements-dev.lock" "$root/ci/requirements-dev-build.lock" | sha256sum | cut -c1-12)
echo "ros2serial-dev:$hash"
