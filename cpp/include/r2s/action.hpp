// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* action: the ROS 2-named action server API. Servers are registered while the
 * firmware runs, into the core's RAM action table, so a sketch needs no
 * generated action list. The core reaches the goal exchange through two
 * upcalls this layer implements, and the core itself keeps no function
 * pointer. A sketch with an R2S_ACTIONS list declares its servers as rows
 * instead, one row per runtime declaration. */
#ifndef R2S_ACTION_HPP
#define R2S_ACTION_HPP

/* A staged library enables this channel in its r2s_config.h, which the IDE
 * route compiles with and no flag reaches, so the header reads the config
 * before it refuses a channel the build left out. */
#include "r2s/r2s_arch.h"

#ifndef R2S_WITH_ACTIONS
#error "The action server needs R2S_WITH_ACTIONS: the core gates the actions channel on it."
#endif

#include <float.h>
#include <stddef.h>
#include <stdint.h>

#include "r2s/r2s.h"
#include "r2s/r2s_actions.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/dispatch.hpp"

/* A static sketch stages this header without the runtime one, behind
 * its own node header: the constructor below then binds the static
 * node, and the runtime node elsewhere. Both node headers never mix,
 * so exactly one Node is visible here. */
#ifndef R2S_STATIC_HPP
#include "r2s/runtime.hpp"
#endif

/* An AVR board cannot carry the bundle's frames beside the channel's own
 * buffers: the action sketch caps the frame at 128, and a bigger frame
 * fails here instead of leaving the Uno no room beside them. */
#if defined(__AVR__) && R2S_MAX_FRAME > 128u
#error "R2S_MAX_FRAME above 128 does not fit an AVR board with actions: lower it to 128 or less"
#endif

/// Set when the build's double is 32 bits, so every action travels narrow.
/**
 * A build whose double is 32 bits encodes float64 fields as binary32.
 * Actions announce no flags, so the width is the build's own (ENC-12).
 */
#if DBL_MANT_DIG == FLT_MANT_DIG
#define R2S_ACTION_NARROW 1u
#else
/// Clear when the build's double is 64 bits; actions travel full width.
#define R2S_ACTION_NARROW 0u
#endif

namespace r2s
{
template<typename T>
/// What every message type must provide.
/**
 * The descriptor table that encodes and decodes it, its index in that
 * table, its type name and the first eight bytes of its type hash. The
 * message headers specialize this template, so an action names types
 * and never tables.
 *
 * \tparam T the message type being described.
 */
struct msg_traits;

namespace action
{
template<typename T>
/// What every action type must provide.
/**
 * The action's announced type name and the first eight bytes of its type
 * hash. The generated action header specializes this on the action struct,
 * which already names its goal, result and feedback as nested types, so a
 * sketch names an action and never writes a trait of its own. The action's
 * own name stays the sketch's: one type can be served under two names.
 *
 * \tparam T the action type being described.
 */
struct traits;

/// The goal decision the handle_goal callback returns.
/**
 * Run the goal or refuse it. There is no deferral: one active goal per
 * action leaves no queue, so a second goal is answered busy without
 * reaching the callback.
 */
enum class GoalResponse : uint8_t { REJECT = 1u, ACCEPT_AND_EXECUTE = 2u };

/// The cancel decision the handle_cancel callback returns.
/**
 * Stop the goal or let it run.
 */
enum class CancelResponse : uint8_t { REJECT = 1u, ACCEPT = 2u };

namespace detail
{
template<typename T>
/// One server's typed storage and callbacks.
/**
 * The registry keeps the record, so the upcalls stay typed while the
 * core sees only plain functions.
 *
 * \tparam T the action type this record serves.
 */
struct server_record
{
  T goal;
};
} // namespace detail

namespace detail
{
/// Registers one server's action and callbacks, binding the core table.
/**
 * Hands back the server's index, or 0xFF when the registry refuses it:
 * past the first spin, a full table, or a name, type or hash the
 * DECLARE frame cannot carry.
 *
 * The name is kept by reference and re-read at every announce; the
 * Server constructors enforce the lifetime.
 *
 * \param[in] action_name what to announce, kept by reference.
 * \param[in] type_name the announced type name.
 * \param[in] type_hash the first eight bytes of the type hash.
 * \param[in] record the typed server record the dispatches receive.
 * \param[in] dispatch_goal the typed goal upcall.
 * \param[in] dispatch_cancel the typed cancel upcall.
 * \return The server's index, or 0xFF on refusal.
 */
uint8_t register_server(
  const char *action_name, const char *type_name, const uint8_t *type_hash,
  void *record,
  void (*dispatch_goal)(void *, uint8_t, uint8_t, const uint8_t *, uint16_t),
  void (*dispatch_cancel)(void *, uint8_t, uint8_t));
/// Clears one server's record.
/**
 * Runs from the server's destructor, so a destroyed server never
 * leaves a stale record behind. Always clears the record; sets the
 * registration error when the table already closed with the first
 * spin.
 *
 * \param[in] index the server's registry index to clear.
 */
void unregister_server(uint8_t index);
/// Closes the table with the first spin, as the topic table does.
/**
 * A registration after this is refused instead of announced.
 */
void note_bound(void);
/// One frame-sized scratch buffer shared by every server of the channel.
/**
 * Feedback and results encode here, so the channel carries one
 * frame-sized buffer no matter how many servers the firmware serves.
 *
 * \return The channel's scratch buffer, R2S_MAX_FRAME bytes.
 */
uint8_t * scratch_buffer(void);
/// Remembers one server's lost-goal callback for the pump below.
/**
 * The server's constructor calls it, so a goal the link drops finds
 * the callback that reports it. An index the registry never handed
 * out is ignored.
 *
 * \param[in] index the server's registry index.
 * \param[in] record the server reaching its own handle.
 * \param[in] on_lost the thunk running the server's lost callback.
 */
void set_lost_callback(uint8_t index, void *record, void (*on_lost)(void *));
/// Marks the goal at index accepted, so the pump watches it.
/**
 * The dispatch calls it once the core starts EXECUTING, so a later
 * return to IDLE without a terminal call reads as a lost goal.
 *
 * \param[in] index the server's registry index.
 * \param[in] goal_seq the goal the core started.
 */
void note_accepted(uint8_t index, uint8_t goal_seq);
/// Marks the goal at index finished through a terminal call.
/**
 * The handle calls it when the core takes the result, so the pump
 * never reports a goal the sketch itself finished. A seq the record
 * does not hold is ignored.
 *
 * \param[in] index the server's registry index.
 * \param[in] goal_seq the goal the result answered.
 */
void note_terminal(uint8_t index, uint8_t goal_seq);
/// Runs each lost goal's callback once.
/**
 * Runs inside the node's spin, after the core served the link: a
 * watched goal the core no longer runs was dropped by a link loss or
 * a reset, so its callback runs and the watch clears. A goal the
 * sketch finished through a terminal call never reaches the
 * callback.
 */
void pump_lost_goals(void);
} // namespace detail

template<typename T>
/// The handle to the running goal, owned by its server.
/**
 * One goal per action, so one handle per server. The application answers
 * the goal through it, from the accepted callback or later.
 *
 * \tparam T the action type this handle answers.
 */
class Server;

/* IWYU: the handle names the server that owns it. */
template<typename T>
/// The running goal this server owns, answered through its server.
/**
 * \tparam T the action type this handle answers.
 */
class ServerGoalHandle
{
public:
  /// The accepted goal, as the upcall decoded it.
  /**
   * Valid while the goal runs; the server owns the storage.
   *
   * \return The running goal message.
   */
  const typename T::Goal & get_goal() const
  {
    return *m_goal;
  }

  /// Sends this feedback for the running goal best effort.
  /**
   * Encodes into the channel's shared scratch buffer. Fails while the
   * goal is not running, sending nothing.
   *
   * \param[in] msg the feedback to send.
   * \return R2S_OK, or R2S_ERR_BOUNDS when the message does not encode,
   * or the core feedback errors.
   */
  R2S_NODISCARD r2s_status_t publish_feedback(const typename T::Feedback & msg)
  {
    uint8_t *scratch = detail::scratch_buffer();
    r2s_codec_out_t out = {scratch, R2S_MAX_FRAME, 0u, 0u};
    uint8_t field = 0xFFu;

    /* GCOVR_EXCL_START: fixed-size feedback always encodes; only a counted
     * overflow is BOUNDS, impossible without a counted field. A future
     * variable-size feedback must cover this arm. */
    if (r2s_codec_encode(msg_traits<typename T::Feedback>::table(),
                             msg_traits<typename T::Feedback>::type_index(), &msg,
          R2S_ACTION_NARROW, &out,
                             &field) != R2S_OK)
    {
      return R2S_ERR_BOUNDS;
    }
    /* GCOVR_EXCL_STOP */
    return r2s_actions_feedback(m_index, m_seq, scratch, out.len);
  }

  /// True once an accepted cancel arrived for the running goal.
  /**
   * \return Whether the running goal is canceling.
   */
  bool is_canceling() const
  {
    return m_canceling;
  }

  /// True while the core still runs this handle's goal.
  /**
   * False before the first accept, after each terminal call, and
   * after a link loss or a reset dropped the goal, so a sketch that
   * drives an actuator stops it instead of running past the host.
   * The handle tracks the accepted goal seq, so a new goal after a
   * reconnect reads active again. The core holds a finished goal busy
   * until its RESULT is acked; the handle reads quiet from the
   * terminal call itself, not from that ack.
   *
   * \return Whether the core runs this handle's goal.
   */
  bool is_active() const
  {
    /* GCOVR_EXCL_START: handles reach user code only through the accepted
     * callback, which implies a live registration. The check stays so a
     * detached handle reads quiet. */
    if (m_index == 0xFFu) {
      return false;
    }
    /* GCOVR_EXCL_STOP */
    if (m_done) {
      return false;
    }
    if (r2s_actions_state(m_index) == R2S_ACT_IDLE) {
      return false;
    }
    return r2s_actions_goal_seq(m_index) == m_seq;
  }

  /// Ends the running goal as succeeded.
  /**
   * Fails while the goal is not running, sending nothing.
   *
   * \param[in] msg the result to send.
   * \return R2S_OK, or R2S_ERR_BOUNDS when the message does not encode,
   * or the core result errors.
   */
  R2S_NODISCARD r2s_status_t succeed(const typename T::Result & msg)
  {
    return send_result(msg, R2S_ACT_SUCCEEDED);
  }
  /// Ends the running goal as aborted.
  /**
   * Fails while the goal is not running, sending nothing.
   *
   * \param[in] msg the result to send.
   * \return R2S_OK, or R2S_ERR_BOUNDS when the message does not encode,
   * or the core result errors.
   */
  R2S_NODISCARD r2s_status_t abort(const typename T::Result & msg)
  {
    return send_result(msg, R2S_ACT_ABORTED);
  }
  /// Ends the running goal as canceled after an accepted cancel.
  /**
   * Fails while the goal is not running, sending nothing.
   *
   * \param[in] msg the result to send.
   * \return R2S_OK, or R2S_ERR_BOUNDS when the message does not encode,
   * or the core result errors.
   */
  R2S_NODISCARD r2s_status_t canceled(const typename T::Result & msg)
  {
    return send_result(msg, R2S_ACT_CANCELED);
  }

private:
  friend class Server<T>;

  ServerGoalHandle()
  : m_goal(NULL), m_index(0xFFu), m_seq(0u), m_canceling(false), m_done(false)
  {
  }

  r2s_status_t send_result(const typename T::Result & msg, uint8_t outcome)
  {
    uint8_t *scratch = detail::scratch_buffer();
    r2s_codec_out_t out = {scratch, R2S_MAX_FRAME, 0u, 0u};
    uint8_t field = 0xFFu;
    r2s_status_t rc;

    /* GCOVR_EXCL_START: fixed-size results always encode, as above. A future
     * variable-size result must cover this arm. */
    if (r2s_codec_encode(msg_traits<typename T::Result>::table(),
                             msg_traits<typename T::Result>::type_index(), &msg, R2S_ACTION_NARROW,
          &out,
                             &field) != R2S_OK)
    {
      return R2S_ERR_BOUNDS;
    }
    /* GCOVR_EXCL_STOP */
    rc = r2s_actions_result(m_index, m_seq, outcome, scratch, out.len);
    if (rc == R2S_OK) {
      m_done = true;
      detail::note_terminal(m_index, m_seq);
    }
    return rc;
  }

  const typename T::Goal *m_goal;
  uint8_t m_index;
  uint8_t m_seq;
  bool m_canceling;
  bool m_done;
};

template<typename T>
/// The MCU side of one action: a minimal action server with one active goal.
/**
 * Mirrors rclcpp_action::Server. The constructor registers the action
 * against the node; the handle_goal callback answers each new goal,
 * handle_cancel answers each cancel, and handle_accepted receives the
 * running goal. The optional lost callback reports a goal the link
 * dropped, so the sketch stops the work the handle no longer tracks.
 * Capture-less lambdas convert to the function pointers the
 * callbacks take. Every server shares the channel's one scratch buffer,
 * which feedback and results encode into. One object owns one registry
 * record, so copies and moves would share it: both are deleted.
 * Destroying it clears its record; after the first spin that also sets
 * the registration error. Sketches declare it at file scope. The
 * callbacks must not spin the node or make a blocking call: the dispatch
 * releases the frame only after the handler returns, so a nested spin
 * would redeliver the same goal, and a blocking call never returns. A
 * spin_some from inside one returns at once, and a blocking service
 * call refuses.
 *
 * \tparam T the action type this server serves.
 */
class Server
{
public:
  /// Registers the action against the node.
  /**
   * The registry is zero-initialized, so a server constructed before
   * its node still announces: construction order across source files
   * never matters. A registration past the first spin is refused, like
   * a topic: the index reads 0xFF then. The node is the sketch's own:
   * the static node in a static sketch, the runtime node elsewhere.
   * The parameter is not named node, since a sketch names its own node
   * that way and the warning would fire on every such sketch. A literal
   * or a static array binds directly; any other pointer needs an
   * r2s::static_name, so a name built in a shorter-lived buffer is
   * refused instead of dangling across reconnects.
   *
   * \param[in,out] owner the node to announce against.
   * \param[in] N the size of the name array, including its terminator.
   * \param[in] action_name what to announce, kept by reference.
   * \param[in] goal_cb the callback answering each new goal.
   * \param[in] cancel_cb the callback answering each cancel.
   * \param[in] accepted_cb the callback receiving the running goal.
   * \param[in] lost_cb the callback reporting a goal the link dropped, or null to skip it.
   */
  template<size_t N>
  Server(
    Node & owner, const char (& action_name)[N],
    GoalResponse (*goal_cb)(const typename T::Goal & msg),
    CancelResponse (*cancel_cb)(const typename T::Goal & msg),
    void (*accepted_cb)(ServerGoalHandle<T> & handle),
    void (*lost_cb)(ServerGoalHandle<T> & handle) = nullptr)
  : Server(owner, static_name(action_name), goal_cb, cancel_cb, accepted_cb, lost_cb)
  {
  }
  /// Registers the action against the node from a static pointer.
  /**
   * The escape hatch for a name the caller keeps alive another way,
   * such as a static pointer: the wrapper records that promise at the
   * call site.
   *
   * \param[in,out] owner the node to announce against.
   * \param[in] action_name what to announce, kept by reference.
   * \param[in] goal_cb the callback answering each new goal.
   * \param[in] cancel_cb the callback answering each cancel.
   * \param[in] accepted_cb the callback receiving the running goal.
   * \param[in] lost_cb the callback reporting a goal the link dropped, or null to skip it.
   */
  Server(
    Node & owner, static_name action_name,
    GoalResponse (*goal_cb)(const typename T::Goal & msg),
    CancelResponse (*cancel_cb)(const typename T::Goal & msg),
    void (*accepted_cb)(ServerGoalHandle<T> & handle),
    void (*lost_cb)(ServerGoalHandle<T> & handle) = nullptr)
  : m_index(0xFFu), m_goal_cb(goal_cb), m_cancel_cb(cancel_cb), m_accepted_cb(accepted_cb),
    m_lost_cb(lost_cb)
  {
    (void)owner;
    init(action_name.value);
  }
  /// Any other name form serves no goal with a node: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam U the rejected name type.
   * \param[in,out] owner the node to announce against.
   * \param[in] action_name the rejected name.
   * \param[in] goal_cb the callback answering each new goal.
   * \param[in] cancel_cb the callback answering each cancel.
   * \param[in] accepted_cb the callback receiving the running goal.
   * \param[in] lost_cb the callback reporting a goal the link dropped, or null to skip it.
   */
  template<typename U>
  Server(
    Node & owner, U action_name,
    GoalResponse (*goal_cb)(const typename T::Goal & msg),
    CancelResponse (*cancel_cb)(const typename T::Goal & msg),
    void (*accepted_cb)(ServerGoalHandle<T> & handle),
    void (*lost_cb)(ServerGoalHandle<T> & handle) = nullptr) = delete;
  /// Any other name form serves no goal: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam U the rejected name type.
   * \param[in] action_name the rejected name.
   * \param[in] goal_cb the callback answering each new goal.
   * \param[in] cancel_cb the callback answering each cancel.
   * \param[in] accepted_cb the callback receiving the running goal.
   * \param[in] lost_cb the callback reporting a goal the link dropped, or null to skip it.
   */
  template<typename U>
  Server(
    U action_name, GoalResponse (*goal_cb)(const typename T::Goal & msg),
    CancelResponse (*cancel_cb)(const typename T::Goal & msg),
    void (*accepted_cb)(ServerGoalHandle<T> & handle),
    void (*lost_cb)(ServerGoalHandle<T> & handle) = nullptr) = delete;

  /// Registers the action without a node.
  /**
   * Deprecated: pass the node first instead, like every other
   * declaration. This spelling stays for one release, then it is
   * removed. A literal or a static array binds directly; any other
   * pointer needs an r2s::static_name.
   *
   * \param[in] N the size of the name array, including its terminator.
   * \param[in] action_name what to announce, kept by reference.
   * \param[in] goal_cb the callback answering each new goal.
   * \param[in] cancel_cb the callback answering each cancel.
   * \param[in] accepted_cb the callback receiving the running goal.
   * \param[in] lost_cb the callback reporting a goal the link dropped, or null to skip it.
   */
  template<size_t N>
  Server(
    const char (& action_name)[N],
    GoalResponse (*goal_cb)(const typename T::Goal & msg),
    CancelResponse (*cancel_cb)(const typename T::Goal & msg),
    void (*accepted_cb)(ServerGoalHandle<T> & handle),
    void (*lost_cb)(ServerGoalHandle<T> & handle) = nullptr)
  : Server(static_name(action_name), goal_cb, cancel_cb, accepted_cb, lost_cb)
  {
  }
  /// Registers the action without a node from a static pointer.
  /**
   * Deprecated: pass the node first instead, like every other
   * declaration. This spelling stays for one release, then it is
   * removed. The escape hatch for a name the caller keeps alive
   * another way, such as a static pointer: the wrapper records that
   * promise at the call site.
   *
   * \param[in] action_name what to announce, kept by reference.
   * \param[in] goal_cb the callback answering each new goal.
   * \param[in] cancel_cb the callback answering each cancel.
   * \param[in] accepted_cb the callback receiving the running goal.
   * \param[in] lost_cb the callback reporting a goal the link dropped, or null to skip it.
   */
  Server(
    static_name action_name,
    GoalResponse (*goal_cb)(const typename T::Goal & msg),
    CancelResponse (*cancel_cb)(const typename T::Goal & msg),
    void (*accepted_cb)(ServerGoalHandle<T> & handle),
    void (*lost_cb)(ServerGoalHandle<T> & handle) = nullptr)
  __attribute__((deprecated("pass the node first: Server(node, name, ...)")))
  : m_index(0xFFu), m_goal_cb(goal_cb), m_cancel_cb(cancel_cb), m_accepted_cb(accepted_cb),
    m_lost_cb(lost_cb)
  {
    init(action_name.value);
  }

  /// No copies: one server answers one action.
  Server(const Server &) = delete;
  /// No copies: one server answers one action.
  Server & operator=(const Server &) = delete;
  /// No moves: one server answers one action.
  Server(Server &&) = delete;
  /// No moves: one server answers one action.
  Server & operator=(Server &&) = delete;

  /// Clears the server's registry record.
  /**
   * The record always clears, so no goal reaches the dead server;
   * destroying after the first spin also sets the registration error,
   * since the announced action outlives its server.
   */
  ~Server()
  {
    if (m_index != 0xFFu) {
      detail::unregister_server(m_index);
    }
  }

  /// The registry index of this server, or 0xFF when registration failed.
  /**
   * \return The server's registry index.
   */
  uint8_t index() const
  {
    return m_index;
  }

  /// Reports a dropped goal through this callback instead.
  /**
   * The static rows cannot name the constructor's lost callback, so
   * they call this from setup instead. A null callback skips the
   * report; the watch still clears. The callback must not spin the
   * node or make a blocking call: it runs inside the node's spin, so
   * a nested spin would dispatch further frames re-entrantly, and a
   * blocking call never returns.
   *
   * \param[in] lost_cb the callback reporting the dropped goal, or null to skip it.
   */
  void on_lost(void (*lost_cb)(ServerGoalHandle<T> & handle))
  {
    m_lost_cb = lost_cb;
  }

private:
  void init(const char *action_name)
  {
    /* An exchange the frame cannot hold fails here instead of dropping
     * every goal at run time. A goal or result frame is the payload with
     * its four header bytes and four framing bytes; feedback carries
     * three header bytes, so the worst part plus eight covers every
     * exchange with one byte of margin on feedback (FRM-2). */
    static_assert(traits<T>::max_payload() + 8u <= R2S_MAX_FRAME,
      "r2s::action::Server payload exceeds R2S_MAX_FRAME: raise the frame or shrink the type");
    m_index = detail::register_server(action_name, traits<T>::type_name(),
          traits<T>::type_hash(), this,
                                          &dispatch_goal, &dispatch_cancel);
    m_handle.m_goal = &m_goal;
    m_handle.m_index = m_index;
    detail::set_lost_callback(m_index, this, &dispatch_lost);
  }
  static void dispatch_goal(
    void *record, uint8_t index, uint8_t goal_seq, const uint8_t *payload,
    uint16_t len)
  {
    Server<T> *self = static_cast<Server<T> *>(record);
    uint8_t field = 0xFFu;

    /* Each goal starts from a fresh slot: the same object serves every
     * goal, so bytes a shorter goal leaves alone would otherwise carry
     * the previous one. */
    self->m_goal = typename T::Goal();
    switch (r2s_codec_decode(msg_traits<typename T::Goal>::table(),
                                 msg_traits<typename T::Goal>::type_index(), payload, len,
          R2S_ACTION_NARROW,
                                 &self->m_goal, &field))
    {
      case R2S_OK:
        break;
        /* GCOVR_EXCL_START: fixed-size goals fail decode only as DECODE; only
         * a counted overflow is BOUNDS, impossible without a counted field.
         * A future variable-size goal must cover this arm. */
      case R2S_ERR_BOUNDS:
        r2s_error_note(R2S_ERROR_BOUND, 8u, index, 1u);
        r2s_framer_count_refused();
        (void)r2s_actions_answer_goal(index, goal_seq, R2S_ACT_REJECTED);
        return;
        /* GCOVR_EXCL_STOP */
      default:
        r2s_framer_count_refused();
        (void)r2s_actions_answer_goal(index, goal_seq, R2S_ACT_REJECTED);
        return;
    }
    /* The enumerators ride along by name, not value: the wire decision
     * for accepted is 0, while the enum reads like rclcpp. */
    GoalResponse decision;

    /* The flag covers the callbacks alone: the decode above reaches no
     * user code, so a spin or a blocking call they make refuses. */
    {
      r2s::detail::dispatch_guard guard;
      decision = self->m_goal_cb(self->m_goal);
    }
    uint8_t wire = (decision ==
      GoalResponse::ACCEPT_AND_EXECUTE) ? R2S_ACT_ACCEPTED : R2S_ACT_REJECTED;
    /* GCOVR_EXCL_START: the core refuses frames while both response slots
     * are full before the layer runs, and dispatch is synchronous, so the
     * slot cannot fill between that check and this answer. */
    if (r2s_actions_answer_goal(index, goal_seq, wire) != R2S_OK) {
      return;
    }
    /* GCOVR_EXCL_STOP */
    if (decision == GoalResponse::ACCEPT_AND_EXECUTE) {
      self->m_handle.m_seq = goal_seq;
      self->m_handle.m_canceling = false;
      self->m_handle.m_done = false;
      detail::note_accepted(index, goal_seq);
      {
        r2s::detail::dispatch_guard guard;
        self->m_accepted_cb(self->m_handle);
      }
    }
  }

  static void dispatch_cancel(void *record, uint8_t index, uint8_t goal_seq)
  {
    Server<T> *self = static_cast<Server<T> *>(record);
    CancelResponse decision;

    {
      r2s::detail::dispatch_guard guard;
      decision = self->m_cancel_cb(self->m_goal);
    }
    uint8_t wire =
      (decision == CancelResponse::ACCEPT) ? R2S_ACT_CANCEL_ACCEPTED : R2S_ACT_CANCEL_REJECTED;

    /* GCOVR_EXCL_START: same pre-check as the goal answer above. */
    if (r2s_actions_answer_cancel(index, goal_seq, wire) != R2S_OK) {
      return;
    }
    /* GCOVR_EXCL_STOP */
    if (decision == CancelResponse::ACCEPT) {
      self->m_handle.m_canceling = true;
    }
  }

  static void dispatch_lost(void *record)
  {
    Server<T> *self = static_cast<Server<T> *>(record);

    /* A dropped goal is neither running nor canceling: the cancel flag
     * clears with the watch, so the handle reads quiet on every field. */
    self->m_handle.m_canceling = false;
    if (self->m_lost_cb != nullptr) {
      self->m_lost_cb(self->m_handle);
    }
  }

  uint8_t m_index;
  GoalResponse (*m_goal_cb)(const typename T::Goal & msg);
  CancelResponse (*m_cancel_cb)(const typename T::Goal & msg);
  void (*m_accepted_cb)(ServerGoalHandle<T> & handle);
  void (*m_lost_cb)(ServerGoalHandle<T> & handle);
  typename T::Goal m_goal;
  ServerGoalHandle<T> m_handle;
};

namespace detail
{
/// True when the firmware asked for something the registry refused.
/**
 * A table the session would not bind, more actions than the core
 * holds, or a registration past the first spin.
 *
 * \return Whether a registration failed.
 */
bool registration_error(void);
} // namespace detail

/// True when the firmware asked for something the registry refused.
/**
 * \return Whether a registration failed.
 */
inline bool registration_error()
{
  return detail::registration_error();
}

} // namespace action
} // namespace r2s

/// One static row: the server object the row declares.
/**
 * Registers like the runtime one. A sketch lists its actions as
 * R2S_ACTIONS rows, then expands them once at file scope, after the
 * node, the traits specializations and the callbacks the rows name:
 * the expansion instantiates each server, so it needs the whole row.
 * Beside the runtime declaration `Server<Type> obj(node, name, ...)`
 * the row reads `X(Type, obj, node, name, ...)`, with the static
 * node in a static sketch.
 *
 * \param[in] Type the action type this row declares.
 * \param[in] obj the server object this row defines.
 * \param[in] node the node to announce against.
 * \param[in] name what to announce.
 * \param[in] goal_cb the callback answering each new goal.
 * \param[in] cancel_cb the callback answering each cancel.
 * \param[in] accepted_cb the callback receiving the running goal.
 */
#define R2S_ACTION_X_SERVER(Type, obj, node, name, goal_cb, cancel_cb, accepted_cb) \
  ::r2s::action::Server<Type> obj{node, name, goal_cb, cancel_cb, accepted_cb};

#ifdef R2S_TESTING
/// Host test builds only: empties the registry.
/**
 * One binary runs many tests from the same power-up state.
 */
extern "C" void r2s_action_test_reset(void);
#endif

#endif
