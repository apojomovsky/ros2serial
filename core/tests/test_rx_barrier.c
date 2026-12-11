// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The ring's default barrier: a compiler barrier on GCC and Clang, empty
 * elsewhere. The slot store must not move past the head store that
 * publishes it, so the default stops the compiler reordering them; a core
 * that also reorders at runtime defines its own barrier instead. The test
 * stringifies the default expansion and proves it is not the empty
 * fallback. */
#define R2S_WITH_RX_RING

#include <string.h>

#include "r2s/r2s_rx.h"

#include "unity.h"

#define BARRIER_TEXT_(x) #x
#define BARRIER_TEXT(x) BARRIER_TEXT_(x)

void test_rx_barrier_default_keeps_the_compiler_from_reordering(void)
{
  static const char text[] = BARRIER_TEXT(R2S_MEMORY_BARRIER());

#if defined(__GNUC__) || defined(__clang__)
  TEST_ASSERT_TRUE(strcmp(text, "((void)0)") != 0);
#else
  TEST_ASSERT_EQUAL_STRING("((void)0)", text);
#endif
}
