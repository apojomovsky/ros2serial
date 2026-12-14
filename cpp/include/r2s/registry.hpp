// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* registry: the rules every declaration registry shares, so the bound, the
 * claim and the refusal read the same in each channel. Header-only, so a
 * channel registry links it without the runtime registry. */
#ifndef R2S_REGISTRY_HPP
#define R2S_REGISTRY_HPP

#include <stdint.h>

namespace r2s
{
namespace detail
{
/// The session-wide registry state every channel shares.
/**
 * One instance per binary, held by the function below. It names the node
 * that claimed the session and whether the first spin closed
 * registration. The per-channel counts and errors stay in their own
 * registries, so one channel's refusal never spills into another's flag.
 */
struct shared_registry
{
  /// The node that claimed the session, null while none claimed it.
  const void *owner;
  /// Nonzero once the first spin closed registration.
  uint8_t bound;
};

/// The one shared registry state.
/**
 * Function-local so every translation unit shares one state without
 * linking the runtime registry. A static slice links the action
 * registry alone, and the runtime registry links it the same way.
 *
 * \return The shared bound and claim.
 */
inline shared_registry & shared_registry_state(void)
{
  /* GCOVR_EXCL_START: function-local statics zero-initialize before main,
   * so no runtime code runs here. The registration tests prove the state. */
  static shared_registry state = {nullptr, 0u};
  /* GCOVR_EXCL_STOP */

  return state;
}

/// Claims the session for node.
/**
 * The first claim wins, so a second node reports false instead of taking
 * the session away. The address alone decides, so the check reads no
 * unconstructed node.
 *
 * \param[in] node the claiming node, compared by address only.
 * \return True when node owns the session after the call.
 */
inline bool registry_claim(const void *node)
{
  shared_registry & state = shared_registry_state();

  if (state.owner == nullptr) {
    state.owner = node;
  }
  return state.owner == node;
}

/// True when node may register against the session.
/**
 * Registration before any node claimed the session still proceeds, since
 * construction order across source files never matters, and so does a
 * registration against the owning node. Only a node that is not the
 * session's owner is refused.
 *
 * \param[in] node the registering declaration's owner, or null outside a node.
 * \return True when no node claimed the session yet or node claimed it.
 */
inline bool registry_is_owner(const void *node)
{
  const void *claimed = shared_registry_state().owner;

  return claimed == nullptr || claimed == node;
}

/// Closes registration with the first spin, as the topic table does.
/**
 * A registration after this is refused instead of announced.
 */
inline void registry_note_bound(void)
{
  shared_registry_state().bound = 1u;
}

/// True once the first spin closed registration.
/**
 * \return Nonzero after the first spin bound the tables.
 */
inline bool registry_is_bound(void)
{
  return shared_registry_state().bound != 0u;
}

/// Refuses a foreign or post-bind registration, noting the channel error.
/**
 * The one admission check every channel runs: a declaration against a
 * node that does not own the session, or any registration past the first
 * spin, sets the channel's error flag and refuses. An unclaimed session
 * admits a null owner, so the seam tests still reach their null checks.
 *
 * \param[in] node the registering declaration's owner, or null outside a node.
 * \param[out] channel_error the channel's error flag to set on refusal.
 * \return True when the registration may proceed.
 */
inline bool registry_admit(const void *node, uint8_t & channel_error)
{
  if (!registry_is_owner(node) || registry_is_bound()) {
    channel_error = 1u;
    return false;
  }
  return true;
}
#ifdef R2S_TESTING
/// Host test builds only: empties the shared state, so one binary runs
/// many tests from the same power-up state.
inline void registry_test_reset(void)
{
  shared_registry_state().owner = nullptr;
  shared_registry_state().bound = 0u;
}
#endif
} // namespace detail
} // namespace r2s

#endif
