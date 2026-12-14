#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Builds libr2s_host.so for the Python model-based session tests (T3): the
# core plus the fake port and the handwritten test firmware, compiled with
# R2S_TESTING as the host unit builds are. The actions and time builds ride
# along, since the session model drives GOAL, CANCEL, PING and CORRECTION
# against them. A second library builds the same sources with
# R2S_TEST_INJECT_READY_ZERO_TOKEN, which accepts a READY token of 0, and a
# third with R2S_TEST_INJECT_KEEP_RXREL, which keeps the last applied
# rel_seq past a re-handshake; the injected-bug tests show the model catches
# both breaches, and CI rebuilds the libraries from source on every run, so
# the demonstration is not a one-off local edit.
# Usage: build-host-lib.sh [out-dir] (default: $R2S_BUILD_DIR/host)
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root" || exit 2
out=${1:-${R2S_BUILD_DIR:-$HOME/.cache/ros2serial/build$(echo "$root" | tr / -)}/host}
mkdir -p "$out" || exit 1

flags=(-std=c99 -shared -fPIC -O2 -pedantic -Wall -Wextra -Werror -Wconversion -Wshadow)
flags+=(-Wstrict-prototypes -Wmissing-prototypes -Wundef)
defines=(-DR2S_TESTING -DR2S_MAX_FRAME=512 -DR2S_WITH_CODEC -DR2S_MAX_NEST=2 -DR2S_WITH_LOG -DR2S_WITH_PARAMS
    -DR2S_WITH_SERVICES -DR2S_WITH_ACTIONS -DR2S_WITH_TIME)
includes=(-I core/include -I core/tests/support -I core/host)
sources=(core/src/*.c core/tests/support/fake_port.c core/tests/support/bytes.c
    core/tests/support/handwritten.c core/tests/support/handwritten_firmware.c core/host/host_shim.c)

cc=${CC:-cc}
"$cc" "${flags[@]}" "${defines[@]}" "${includes[@]}" "${sources[@]}" -o "$out/libr2s_host.so" || exit 1
"$cc" "${flags[@]}" "${defines[@]}" -DR2S_TEST_INJECT_READY_ZERO_TOKEN=1 "${includes[@]}" "${sources[@]}" \
    -o "$out/libr2s_host_injected.so" || exit 1
"$cc" "${flags[@]}" "${defines[@]}" -DR2S_TEST_INJECT_KEEP_RXREL=1 "${includes[@]}" "${sources[@]}" \
    -o "$out/libr2s_host_retry.so" || exit 1
echo "libr2s_host.so, libr2s_host_injected.so and libr2s_host_retry.so in $out"
