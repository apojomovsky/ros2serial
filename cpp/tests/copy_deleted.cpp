// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Must fail: the declarations are neither copyable nor movable, so a
 * sketch that copies or moves one is refused at compile time.
 * avr-syntax.sh compiles this file with the services and actions
 * channels on and pins the deleted-function error below, so a
 * declaration that becomes copyable again fails the suite. */
#include "r2s/action.hpp"
#include "r2s/runtime.hpp"
#include "r2s/service.hpp"

struct Ping
{
  uint8_t data;
};

struct PingSvc
{
  using Request = Ping;
  using Response = Ping;

  static const char * service_name()
  {
    return "std_srvs/srv/Trigger";
  }
  static const uint8_t * type_hash()
  {
    static const uint8_t hash[8] = {0xeeu, 0xffu, 0x2cu, 0xd6u, 0xfau, 0x5au, 0xd9u, 0xd2u};

    return hash;
  }
};

struct PingAction
{
  using Goal = Ping;
  using Result = Ping;
  using Feedback = Ping;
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
  static constexpr uint16_t max_payload()
  {
    return 1u;
  }
};

template<>
struct srv_traits<Ping>
{
  static constexpr uint16_t max_payload()
  {
    return 1u;
  }
};

namespace action
{
template<>
struct traits<PingAction>
{
  static const char * type_name()
  {
    return "test_msgs/action/Fibonacci";
  }
  static const uint8_t * type_hash()
  {
    static const uint8_t hash[8] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u};

    return hash;
  }
  static constexpr uint16_t max_payload()
  {
    return 1u;
  }
};
} // namespace action
} // namespace r2s

static void on_ping(const Ping & msg)
{
  (void)msg;
}

static void on_ping_svc(const Ping & req, Ping & res)
{
  (void)req;
  (void)res;
}

static r2s::action::GoalResponse on_ping_goal(const Ping & goal)
{
  (void)goal;
  return r2s::action::GoalResponse::ACCEPT_AND_EXECUTE;
}

static r2s::action::CancelResponse on_ping_cancel(const Ping & goal)
{
  (void)goal;
  return r2s::action::CancelResponse::ACCEPT;
}

static void on_ping_accepted(r2s::action::ServerGoalHandle<PingAction> & handle)
{
  (void)handle;
}

void r2s_copy_deleted_pins_the_error(void)
{
  r2s::Node node("copy");
  r2s::Subscription<Ping> first(node, "ping", &on_ping);
  r2s::Subscription<Ping> second(first);
  r2s::Subscription<Ping> third(node, "pong", &on_ping);
  r2s::Subscription<Ping> fourth(static_cast<r2s::Subscription<Ping>&&>(first));
  r2s::Publisher<Ping> pub_first(node, "ping_pub");
  r2s::Publisher<Ping> pub_second(pub_first);
  r2s::Publisher<Ping> pub_third(node, "pong_pub");
  r2s::Publisher<Ping> pub_fourth(static_cast<r2s::Publisher<Ping>&&>(pub_first));
  r2s::Service<PingSvc> svc_first(node, "ping_svc", &on_ping_svc);
  r2s::Service<PingSvc> svc_second(svc_first);
  r2s::Service<PingSvc> svc_third(node, "pong_svc", &on_ping_svc);
  r2s::Service<PingSvc> svc_fourth(static_cast<r2s::Service<PingSvc>&&>(svc_first));
  r2s::Client<PingSvc> cli_first(node, "ping_cli");
  r2s::Client<PingSvc> cli_second(cli_first);
  r2s::Client<PingSvc> cli_third(node, "pong_cli");
  r2s::Client<PingSvc> cli_fourth(static_cast<r2s::Client<PingSvc>&&>(cli_first));
  r2s::action::Server<PingAction> act_first(
    node, "ping_act", &on_ping_goal, &on_ping_cancel, &on_ping_accepted);
  r2s::action::Server<PingAction> act_second(act_first);
  r2s::action::Server<PingAction> act_third(
    node, "pong_act", &on_ping_goal, &on_ping_cancel, &on_ping_accepted);
  r2s::action::Server<PingAction> act_fourth(
    static_cast<r2s::action::Server<PingAction>&&>(act_first));

  third = first;
  third = static_cast<r2s::Subscription<Ping>&&>(first);
  pub_second = pub_first;
  pub_third = static_cast<r2s::Publisher<Ping>&&>(pub_first);
  svc_third = svc_first;
  svc_third = static_cast<r2s::Service<PingSvc>&&>(svc_first);
  cli_third = cli_first;
  cli_third = static_cast<r2s::Client<PingSvc>&&>(cli_first);
  act_third = act_first;
  act_third = static_cast<r2s::action::Server<PingAction>&&>(act_first);
}
