// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* dispatch: the depth of user callbacks running on this link. A spin from
 * inside a callback returns at once, since the framer still holds the
 * frame being dispatched. */
#include "r2s/r2s.h"

static uint8_t depth;

void r2s_dispatch_enter(void)
{
  /* A wrapped depth would read idle, so the counter saturates. */
  if (depth < 255u) {
    depth++;
  }
}

void r2s_dispatch_exit(void)
{
  if (depth != 0u) {
    depth--;
  }
}

uint8_t r2s_in_dispatch(void)
{
  return (uint8_t)(depth != 0u);
}

#ifdef R2S_TESTING
void r2s_dispatch_test_reset(void)
{
  depth = 0u;
}
#endif
