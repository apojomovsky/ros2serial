// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* dispatch: the flag the dispatch sets around every user callback, so a
 * spin or a blocking call from inside one refuses instead of re-entering
 * the core. It stands alone, so a channel header reaches it without the
 * runtime header's message helpers. */
#ifndef R2S_DISPATCH_HPP
#define R2S_DISPATCH_HPP

namespace r2s
{
namespace detail
{
/// True while a user callback runs on this link.
/**
 * The dispatch sets it around every handler it calls, so a spin or a
 * blocking call from inside a callback refuses instead of re-entering
 * the core.
 *
 * \return True inside a subscription, service or action handler.
 */
bool in_dispatch(void);
/// Holds the dispatch flag for one handler call.
/**
 * The constructor sets it, the destructor clears it, so an early return
 * still leaves the depth exact.
 */
class dispatch_guard
{
public:
  /// Sets the flag for the handler call starting here.
  dispatch_guard();
  /// Clears the flag the constructor set.
  ~dispatch_guard();

private:
  dispatch_guard(const dispatch_guard &);
  dispatch_guard & operator=(const dispatch_guard &);
};
} // namespace detail
} // namespace r2s

#endif
