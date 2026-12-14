// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// The core's port seam for the bridge: one slot per live link, each reading
// its own transport and clock through the indexed port functions. A
// FrameReader owns the slot its constructor attaches and returns it in its
// destructor, so several readers frame in one process, each on its link.
#ifndef CORE_PORT_HPP_
#define CORE_PORT_HPP_

#include <cstdint>

#include "r2s_bridge/clock.hpp"
#include "r2s_bridge/transport.hpp"

namespace r2s_bridge
{

/// Installs the pair the indexed port functions read through.
/**
 * Returns its link id.
 *
 * \param[in] transport the link to read through.
 * \param[in] clock the time source for the port ticks.
 * \return The slot the pair was installed in.
 * \throws std::logic_error when every slot is taken, naming the link limit.
 */
std::uint8_t attach_core_port(Transport & transport, const Clock & clock);

/// Removes the installed pair, so its slot serves the next link.
/**
 * \param[in] link whose slot to free.
 */
void detach_core_port(std::uint8_t link);

/// A read through the slot's transport reported kClosed or kError.
/**
 * True since the last clear_link_fault(). The core framer cannot tell an
 * empty link from a dead one, so the session asks here after polling it.
 *
 * \param[in] link whose fault to report.
 * \return True when the slot faulted.
 */
bool link_faulted(std::uint8_t link);

/// Forgets the slot's fault, which the session does when it opens a link.
/**
 * \param[in] link whose fault to forget.
 */
void clear_link_fault(std::uint8_t link);

/// How many slots a live link holds.
/**
 * Tests assert this is zero once every session, router and bridge is gone,
 * so a leaked slot fails the fixture instead of a later test.
 *
 * \return The count of attached slots.
 */
std::size_t core_port_live_slots();

}  // namespace r2s_bridge

#endif  // CORE_PORT_HPP_
