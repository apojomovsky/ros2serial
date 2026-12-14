// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Must fail: an unchecked publish discards its result, so a sketch that
 * ignores a send is refused at compile time. avr-syntax.sh compiles this
 * file with -Werror and pins the nodiscard failure below, so a publish
 * that becomes discardable again fails the suite. */
#include <stdint.h>

#include "r2s/r2s_codec.h"
#include "r2s/runtime.hpp"

struct Ping
{
  uint8_t data;
};

namespace r2s
{
template<>
struct msg_traits<Ping>
{
  static const r2s_codec_table_t * table()
  {
    return nullptr;
  }
  static uint16_t type_index()
  {
    return 0u;
  }
  static const char * type_name()
  {
    return "std_msgs/msg/Bool";
  }
  static const uint8_t * type_hash()
  {
    static const uint8_t hash[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};

    return hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 1u;
  }
};
} // namespace r2s

void unchecked_publish(r2s::Publisher<Ping> & pub, const Ping & msg)
{
  pub.publish(msg);
}
