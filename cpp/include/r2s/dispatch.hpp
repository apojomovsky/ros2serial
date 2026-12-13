// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* dispatch: the flag the dispatch sets around every user callback, so a
 * spin or a blocking call from inside one refuses instead of re-entering
 * the core. Header-only, so a channel registry links it without the
 * runtime registry. The guard also sets the core depth, so a raw
 * r2s_spin_some from inside a callback refuses too. */
#ifndef R2S_DISPATCH_HPP
#define R2S_DISPATCH_HPP

#include <stdint.h>

#include "r2s/r2s.h"

namespace r2s
{
namespace detail
{
/// The depth of user callbacks running on this link.
/**
 * Function-local so every translation unit shares one counter without
 * linking the runtime registry. A static slice links the action
 * registry alone, and the runtime registry links it the same way.
 *
 * \return The dispatch depth, nonzero inside a handler.
 */
inline uint8_t & dispatch_depth(void)
{
  /* GCOVR_EXCL_START: function-local statics zero-initialize before main,
   * so no runtime code runs here. The dispatch tests prove the counter. */
  static uint8_t depth = 0u;
  /* GCOVR_EXCL_STOP */

  return depth;
}
/// True while a user callback runs on this link.
/**
 * Either layer's dispatch sets it: the C++ flag covers the runtime
 * callbacks, the core depth the static ones. A spin or a blocking call
 * from inside any callback refuses instead of re-entering the core.
 *
 * \return True inside a subscription, service, action or lost-goal
 * handler, or inside a static dispatch.
 */
inline bool in_dispatch(void)
{
  return (dispatch_depth() != 0u) || (r2s_in_dispatch() != 0u);
}
/// Holds the dispatch flag for one handler call.
/**
 * The constructor sets it, the destructor clears it, so an early return
 * still leaves the depth exact.
 */
class dispatch_guard
{
public:
  /// Sets the flag for the handler call starting here.
  dispatch_guard()
  {
    dispatch_depth()++;
    r2s_dispatch_enter();
  }
  /// Clears the flag the constructor set.
  ~dispatch_guard()
  {
    r2s_dispatch_exit();
    dispatch_depth()--;
  }

private:
  dispatch_guard(const dispatch_guard &) = delete;
  dispatch_guard & operator=(const dispatch_guard &) = delete;
};
#ifdef R2S_TESTING
/// Host test builds only: empties the depth, so one binary runs many
/// tests from the same power-up state.
inline void dispatch_test_reset(void)
{
  dispatch_depth() = 0u;
}
#endif
} // namespace detail
} // namespace r2s

#endif
