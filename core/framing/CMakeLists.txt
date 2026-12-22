# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The framing library the bridge links: the core's framer, rCOBS, CRC and
# varint codec compiled for the host, so the bridge and the MCU share one
# framing implementation. This directory clears the host test build's
# definitions first: the bridge compiles these sources with only the host
# frame and link counts, so the library matches that build exactly.
set_property(DIRECTORY PROPERTY COMPILE_DEFINITIONS "")

# The host's maximum decoded frame is 65277 and is not announced (FRM-10).
# One bridge process serves up to 16 serial links (#122); the MCU keeps the
# default of one link.
set(R2S_HOST_MAX_FRAME 65277)
set(R2S_HOST_MAX_LINKS 16)
add_library(r2s_core_framing STATIC
  ../src/crc.c
  ../src/framer.c
  ../src/rcobs.c
  ../src/varint.c)
target_include_directories(r2s_core_framing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(r2s_core_framing PROPERTIES
  C_STANDARD 99
  C_STANDARD_REQUIRED ON
  C_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON)
target_compile_definitions(r2s_core_framing PUBLIC
  R2S_MAX_FRAME=${R2S_HOST_MAX_FRAME} R2S_MAX_LINKS=${R2S_HOST_MAX_LINKS}
  # The host takes 65277 by rule (FRM-10), past the CRC-16 envelope of 4094
  # (spec/protocol.md, section 3), so it owns the weaker cover on purpose.
  R2S_ACK_LARGE_FRAME)
# The option lives in the core build above; this directory only follows it.
target_compile_options(r2s_core_framing PRIVATE -Wall -Wextra -Wpedantic ${R2S_WERROR_FLAG})
