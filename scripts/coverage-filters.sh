#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# gcovr filter sets for scripts/coverage-gate.sh, one array per component.
# The gate judges both sides with the base commit's copy of this file, so a
# PR that narrows these still measures its head with the old set and a new
# uncovered file lowers the head figure instead of vanishing.
# shellcheck disable=SC2034 # coverage-gate.sh sources this file for the filters.
CORE_FILTER=(--filter 'core/src/')
# shellcheck disable=SC2034 # coverage-gate.sh sources this file for the filters.
BRIDGE_FILTER=(
  --filter 'bridge/r2s_bridge/(src|include)/'
  --exclude '.*/src/main\.cpp'
  --exclude '.*/CMakeFiles/.*'
)
# shellcheck disable=SC2034 # coverage-gate.sh sources this file for the filters.
CPP_FILTER=(
  --filter 'cpp/src/'
  --filter 'cpp/include/'
  --exclude '.*/CMakeFiles/.*'
)
