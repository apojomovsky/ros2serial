// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Must fail: the declarations are neither copyable nor movable, so a
 * sketch that copies one is refused at compile time. avr-syntax.sh
 * compiles this file and pins the deleted-function error below, so a
 * declaration that becomes copyable again fails the suite. */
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
    return "std_msgs/msg/UInt8";
  }
  static const uint8_t * type_hash()
  {
    static const uint8_t hash[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u};

    return hash;
  }
};
} // namespace r2s

static void on_ping(const Ping & msg)
{
  (void)msg;
}

void r2s_copy_deleted_pins_the_error(void)
{
  r2s::Node node("copy");
  r2s::Subscription<Ping> first(node, "ping", &on_ping);
  r2s::Subscription<Ping> second(first);
  r2s::Subscription<Ping> third(node, "pong", &on_ping);
  r2s::Publisher<Ping> pub_first(node, "ping_pub");
  r2s::Publisher<Ping> pub_second(pub_first);

  third = first;
  pub_second = pub_first;
}
