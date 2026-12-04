// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Must fail: calling the time helpers without R2S_WITH_TIME is a compile
 * error naming the flag, so a topics-only build never pays for the time
 * channel. avr-syntax.sh compiles this file without the flag and pins the
 * message below. */
#include "r2s/runtime.hpp"

void r2s_stamp_noflag_pins_the_message(void)
{
  r2s::Node node("noflag");

  (void)node.stamp();
  (void)node.time_synced();
}
