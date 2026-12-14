// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* action: the registry behind the ROS 2-named action server API. It holds
 * the RAM action table the core announces and the records the goal exchange
 * dispatches through. The core itself keeps no function pointer; the
 * callbacks live here. Without R2S_WITH_ACTIONS the core carries no actions
 * channel, so this stays an empty translation unit and the sketches that
 * need none are untouched. */
/* A staged library enables this channel in its r2s_config.h, which the IDE
 * route compiles with and no flag reaches, so the guard below reads the
 * config before anything else. */
#include "r2s/r2s_arch.h"

#ifdef R2S_WITH_ACTIONS

/* The registry defines its own records and only needs the dispatch
 * guard: reaching the server header would pull the runtime registry
 * into translation units that stage no runtime header. */
#include "r2s/dispatch.hpp"
#include "r2s/registry.hpp"

#include "r2s/r2s_actions.h"

/* The RAM the actions cost, named so a size report can find it: the table
 * the core announces, and the records beside it. */
extern "C" {
r2s_action_t r2s_action_table[R2S_ACTION_MAX_COUNT];
}

/* One server's dispatch, kept beside the entry it announces. */
struct action_record
{
  void *server;
  void (*dispatch_goal)(void *, uint8_t, uint8_t, const uint8_t *, uint16_t);
  void (*dispatch_cancel)(void *, uint8_t, uint8_t);
};

extern "C" {
action_record r2s_action_servers[R2S_ACTION_MAX_COUNT];
}

namespace
{
/* The registry: the count, the flag the firmware asks about, and one
 * lost-goal watch per server: whether the pump watches a goal, which seq
 * it watches, and the thunk reaching the server that owns the handle.
 * The bound lives in the shared helper, so every channel refuses
 * post-bind registration through the same flag. */
struct registry
{
  uint8_t count;
  uint8_t error;
  uint8_t watching[R2S_ACTION_MAX_COUNT];
  uint8_t watched_seq[R2S_ACTION_MAX_COUNT];
  void *lost_record[R2S_ACTION_MAX_COUNT];
  void (*lost_thunk[R2S_ACTION_MAX_COUNT])(void *);
};

registry reg;
/* One frame-sized scratch buffer for the channel: every server encodes
 * its feedback and results here, so the channel carries one buffer no
 * matter how many servers the firmware serves. */
uint8_t scratch[R2S_MAX_FRAME];
} // namespace

namespace r2s
{
namespace action
{
namespace detail
{
uint8_t register_server(
  const void *owner, const char *action_name, const char *type_name,
  const uint8_t *type_hash, void *record,
  void (*dispatch_goal)(void *, uint8_t, uint8_t, const uint8_t *, uint16_t),
  void (*dispatch_cancel)(void *, uint8_t, uint8_t))
{
  uint8_t i;
  r2s_action_t entry;

  if (!r2s::detail::registry_admit(owner, reg.error)) {
    return 0xFFu;
  }
  if (reg.count >= R2S_ACTION_MAX_COUNT) {
    reg.error = 1u;
    return 0xFFu;
  }
  if (action_name == nullptr || type_name == nullptr || type_hash == nullptr || record == nullptr ||
    dispatch_goal == nullptr || dispatch_cancel == nullptr)
  {
    reg.error = 1u;
    return 0xFFu;
  }
  for (i = 0u; i < 8u; i++) {
    entry.type_hash[i] = type_hash[i];
  }
  entry.type_name = type_name;
  entry.action_name = action_name;
  r2s_action_table[reg.count] = entry;
  if (r2s_actions_configure_ram(r2s_action_table, (uint8_t)(reg.count + 1u)) != R2S_OK) {
    reg.error = 1u;
    return 0xFFu;
  }
  r2s_action_servers[reg.count].server = record;
  r2s_action_servers[reg.count].dispatch_goal = dispatch_goal;
  r2s_action_servers[reg.count].dispatch_cancel = dispatch_cancel;
  return reg.count++;
}

void unregister_server(uint8_t index)
{
  if (index >= reg.count) {
    return;
  }
  r2s_action_servers[index].server = nullptr;
  r2s_action_servers[index].dispatch_goal = nullptr;
  r2s_action_servers[index].dispatch_cancel = nullptr;
  reg.watching[index] = 0u;
  reg.lost_record[index] = nullptr;
  reg.lost_thunk[index] = nullptr;
  if (r2s::detail::registry_is_bound()) {
    reg.error = 1u;
  }
}

bool registration_error(void)
{
  return reg.error != 0u;
}

uint8_t * scratch_buffer(void)
{
  return scratch;
}

void set_lost_callback(uint8_t index, void *record, void (*on_lost)(void *))
{
  if (index >= R2S_ACTION_MAX_COUNT) {
    return;
  }
  reg.lost_record[index] = record;
  reg.lost_thunk[index] = on_lost;
}

void note_accepted(uint8_t index, uint8_t goal_seq)
{
  if (index >= R2S_ACTION_MAX_COUNT) {
    return;
  }
  reg.watching[index] = 1u;
  reg.watched_seq[index] = goal_seq;
}

void note_terminal(uint8_t index, uint8_t goal_seq)
{
  if (index >= R2S_ACTION_MAX_COUNT) {
    return;
  }
  if (reg.watching[index] != 0u && reg.watched_seq[index] == goal_seq) {
    reg.watching[index] = 0u;
  }
}

void pump_lost_goals(void)
{
  uint8_t i = 0u;

  for (i = 0u; i < reg.count; i++) {
    void (*thunk)(void *) = nullptr;
    void *record = nullptr;

    if (reg.watching[i] == 0u) {
      continue;
    }
    /* GCOVR_EXCL_START: unregister_server clears the watch in the same
     * call that clears the slot, so a watched dead server is unreachable
     * through the API. The check stays so a future split of the two
     * clears reads quiet instead of firing a lost callback. */
    if (r2s_action_servers[i].server == nullptr) {
      reg.watching[i] = 0u;
      continue;
    }
    /* GCOVR_EXCL_STOP */
    /* The core drops every goal to IDLE on a link loss or a reset, so
     * a watched goal the core no longer runs was dropped outside any
     * terminal call. */
    if (r2s_actions_state(i) != R2S_ACT_IDLE && r2s_actions_goal_seq(i) == reg.watched_seq[i]) {
      continue;
    }
    reg.watching[i] = 0u;
    thunk = reg.lost_thunk[i];
    record = reg.lost_record[i];
    if (thunk != nullptr && record != nullptr) {
      /* The thunk ends in the server's lost callback, so the flag covers
       * it: a spin or a blocking call from inside refuses. */
      r2s::detail::dispatch_guard guard;
      thunk(record);
    }
  }
}
} // namespace detail
} // namespace action
} // namespace r2s

/* The hooks the core calls for the goal exchange. The dispatch keeps the
 * server's index, so a goal for an unknown registration is refused instead
 * of running none. */
extern "C" void r2s_action_on_goal(
  uint8_t index, uint8_t goal_seq, const uint8_t *payload,
  uint16_t len)
{
  if (index >= reg.count || r2s_action_servers[index].dispatch_goal == nullptr) {
    /* A goal for an unknown registration is refused instead of
     * running none, and so is one for a server that died: its
     * destructor cleared the slot. */
    (void)r2s_actions_answer_goal(index, goal_seq, R2S_ACT_REJECTED);
    return;
  }
  r2s_action_servers[index].dispatch_goal(r2s_action_servers[index].server, index, goal_seq,
    payload, len);
}

extern "C" void r2s_action_on_cancel(uint8_t index, uint8_t goal_seq)
{
  if (index >= reg.count || r2s_action_servers[index].dispatch_cancel == nullptr) {
    (void)r2s_actions_answer_cancel(index, goal_seq, R2S_ACT_CANCEL_REJECTED);
    return;
  }
  r2s_action_servers[index].dispatch_cancel(r2s_action_servers[index].server, index, goal_seq);
}

#ifdef R2S_TESTING
extern "C" void r2s_action_test_reset(void)
{
  uint8_t i;

  for (i = 0u; i < R2S_ACTION_MAX_COUNT; i++) {
    r2s_action_table[i].type_hash[0] = 0u;
    r2s_action_table[i].type_name = nullptr;
    r2s_action_table[i].action_name = nullptr;
    r2s_action_servers[i].server = nullptr;
    r2s_action_servers[i].dispatch_goal = nullptr;
    r2s_action_servers[i].dispatch_cancel = nullptr;
    reg.watching[i] = 0u;
    reg.watched_seq[i] = 0u;
    reg.lost_record[i] = nullptr;
    reg.lost_thunk[i] = nullptr;
  }
  reg.count = 0u;
  reg.error = 0u;
  r2s::detail::registry_test_reset();
}
#endif
#else
/* ISO C++ needs at least one declaration in a translation unit. */
typedef int r2s_action_unused;
#endif
