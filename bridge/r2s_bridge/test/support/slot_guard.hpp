// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

// A leaked core-port slot breaks later tests instead of the one that leaked
// it, because the table is process-global. Every bridge fixture holds one of
// these, so the leak fails where it happened. Several links may live at once,
// so the guard compares against its own construction count, not zero.
#ifndef SUPPORT__SLOT_GUARD_HPP_
#define SUPPORT__SLOT_GUARD_HPP_

#include <cstddef>

#include <gtest/gtest.h>

namespace r2s_bridge
{

// How many slots a live link holds; defined in src/core_port.cpp.
std::size_t core_port_live_slots();

namespace test
{

class SlotLeakGuard
{
public:
  SlotLeakGuard()
  : live_(core_port_live_slots())
  {
  }
  ~SlotLeakGuard()
  {
    EXPECT_EQ(core_port_live_slots(), live_)
      << "a core-port slot leaked: the table is process-global";
  }

  SlotLeakGuard(const SlotLeakGuard &) = delete;
  SlotLeakGuard & operator=(const SlotLeakGuard &) = delete;

private:
  std::size_t live_;
};

}  // namespace test
}  // namespace r2s_bridge

#endif  // SUPPORT__SLOT_GUARD_HPP_
