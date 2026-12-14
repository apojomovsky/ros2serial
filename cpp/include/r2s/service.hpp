// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* service: the ROS 2-named service API. Servers and clients are registered
 * while the firmware runs, into the core's RAM service table, so a sketch
 * needs no generated service list. The pump serves taken requests through
 * the servers and the blocking call takes its own answer, and the core
 * itself keeps no function pointer. */
#ifndef R2S_SERVICE_HPP
#define R2S_SERVICE_HPP

/* A staged library enables this channel in its r2s_config.h, which the IDE
 * route compiles with and no flag reaches, so the header reads the config
 * before it refuses a channel the build left out. */
#include "r2s/r2s_arch.h"

#ifndef R2S_WITH_SERVICES
#error "Services need R2S_WITH_SERVICES: the core gates the services channel on it."
#endif

#include <float.h>
#include <stddef.h>
#include <stdint.h>

#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_services.h"
#include "r2s/runtime.hpp"

/* An AVR board cannot carry the bundle's frames beside the channel's own
 * buffers: the service sketch caps the frame at 64, and a bigger frame
 * fails here instead of crashing the Uno on its first QUERY. */
#if defined(__AVR__) && R2S_MAX_FRAME > 64u
#error "R2S_MAX_FRAME above 64 does not fit an AVR board with services: lower it to 64 or less"
#endif

/// Set when the build's double is 32 bits, so every service travels narrow.
/**
 * A build whose double is 32 bits encodes float64 fields as binary32.
 * Services announce no flags, so the width is the build's own (ENC-12).
 */
#if DBL_MANT_DIG == FLT_MANT_DIG
#define R2S_SERVICE_NARROW 1u
#else
/// Clear when the build's double is 64 bits; services travel full width.
#define R2S_SERVICE_NARROW 0u
#endif

namespace r2s
{
template<typename T>
/// What every service type must provide.
/**
 * The request and response message types the sketch's service struct
 * names, and the announced service name with the first eight bytes of
 * its type hash. The generated service headers name them as nested types
 * and static functions, so a sketch names a service and never a part.
 *
 * \tparam T the service type being described.
 */
struct srv_traits
{
  /// The request message type this service answers.
  using Request = typename T::Request;
  /// The response message type this service sends.
  using Response = typename T::Response;

  /// The announced service type name.
  /**
   * \return The canonical service type name.
   */
  static const char * service_name()
  {
    return T::service_name();
  }

  /// The first eight bytes of the service type hash.
  /**
   * \return The hash the DECLARE frame carries.
   */
  static const uint8_t * type_hash()
  {
    return T::type_hash();
  }
};

namespace service
{
namespace detail
{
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
/// Registers one server, binding the core table.
/**
 * Hands back the server's index, or 0xFF when the registry refuses it:
 * a foreign owner, past the first spin, a full table, or a name, type
 * or hash the DECLARE frame cannot carry. The name is kept by reference
 * and re-read at every announce; the Service constructors enforce the
 * lifetime.
 *
 * \param[in] owner the declaring node's address, compared by address only.
 * \param[in] service_name what to serve, kept by reference.
 * \param[in] type_name the announced service type name.
 * \param[in] type_hash the first eight bytes of the service type hash.
 * \param[in] record the typed server record the dispatches receive.
 * \param[in] dispatch_request the typed request upcall.
 * \param[in] dispatch_flush the typed pending-answer flush.
 * \return The server's index, or 0xFF on refusal.
 */
uint8_t register_server(
  const void *owner, const char *service_name, const char *type_name,
  const uint8_t *type_hash, void *record,
  void (*dispatch_request)(void *, uint8_t, uint8_t, const uint8_t *, uint16_t),
  void (*dispatch_flush)(void *));
/// Registers one client, binding the core table.
/**
 * Hands back the client's index, or 0xFF under the same refusals as the
 * server registration. The name is kept by reference and re-read at
 * every announce; the Client constructors enforce the lifetime.
 *
 * \param[in] owner the declaring node's address, compared by address only.
 * \param[in] service_name what to call, kept by reference.
 * \param[in] type_name the announced service type name.
 * \param[in] type_hash the first eight bytes of the service type hash.
 * \return The client's index, or 0xFF on refusal.
 */
uint8_t register_client(
  const void *owner, const char *service_name, const char *type_name,
  const uint8_t *type_hash);
/// True when the firmware asked for something the registry refused.
/**
 * A table the session would not bind, more services than the core holds,
 * or a registration past the first spin.
 *
 * \return Whether a registration failed.
 */
bool registration_error(void);
/// One frame-sized scratch buffer shared by every server and the pump.
/**
 * The pending answer is kept as its value type and encoded into this
 * buffer at flush time, so the channel carries one frame-sized buffer no
 * matter how many servers the firmware serves.
 *
 * \return The channel's scratch buffer, R2S_MAX_FRAME bytes.
 */
uint8_t * scratch_buffer(void);
/// Serves the services once: flushes pending answers, then takes requests.
/**
 * Runs inside the node's spin, so sketches keep serving while they call.
 */
void pump_services(void);
} // namespace detail

/// True when the firmware asked for something the registry refused.
/**
 * \return Whether a registration failed.
 */
inline bool registration_error()
{
  return detail::registration_error();
}
} // namespace service

template<typename Svc>
/// The MCU side of one service: answers each request through its callback.
/**
 * Mirrors rclcpp::Service. The constructor registers the service against
 * the core table; the callback answers each request the pump takes.
 * Capture-less lambdas convert to the function pointer the callback takes.
 * Every server shares the channel's one scratch buffer: the pending
 * answer is kept as its value and encoded at flush time. One object owns
 * one registry record, so copies and moves would share it: both are
 * deleted. Destroying it clears its record; after the first spin that
 * also sets the registration error. Sketches declare it at file scope.
 * The callback must not spin the node or make a blocking call: the pump
 * runs inside the node's spin, so a nested spin would dispatch further
 * frames re-entrantly, and a blocking call never returns. A spin_some
 * from inside one returns at once, and a blocking service call refuses.
 *
 * \tparam Svc the service type this server serves.
 */
class Service
{
public:
  /// The request message type this server answers.
  using Request = typename Svc::Request;
  /// The response message type this server sends.
  using Response = typename Svc::Response;

  /// Registers the service against the core table.
  /**
   * A literal or a static array binds directly; any other pointer needs
   * an r2s::static_name, so a name built in a shorter-lived buffer is
   * refused instead of dangling across reconnects. A registration past
   * the first spin is refused, like a topic, as is one against a node
   * that does not own the session: ok() reads false then.
   *
   * \param[in] N the size of the name array, including its terminator.
   * \param[in] owner the node whose session the declaration belongs to.
   * \param[in] name what to serve, kept by reference.
   * \param[in] cb the callback answering each request.
   */
  template<size_t N>
  Service(Node & owner, const char (& name)[N], void (*cb)(const Request &, Response &))
  : Service(owner, static_name(name), cb)
  {
  }
  /// Registers the service against the core table from a static pointer.
  /**
   * The escape hatch for a name the caller keeps alive another way,
   * such as a static pointer: the wrapper records that promise at the
   * call site. A registration past the first spin is refused, like a
   * topic, as is one against a node that does not own the session:
   * ok() reads false then.
   *
   * \param[in] owner the node whose session the declaration belongs to.
   * \param[in] name what to serve, kept by reference.
   * \param[in] cb the callback answering each request.
   */
  Service(Node & owner, static_name name, void (*cb)(const Request &, Response &))
  : m_callback(cb), m_index(0xFFu), m_pending(false), m_pending_status(R2S_SVC_OK),
    m_pending_req(0xFFu)
  {
    /* A call the frame cannot hold fails here instead of dropping every
     * request at run time. A call frame is the payload with its four
     * header bytes and four framing bytes (FRM-2, SVR-1). */
    static_assert(srv_traits<Request>::max_payload() + 8u <= R2S_MAX_FRAME,
      "r2s::Service payload exceeds R2S_MAX_FRAME: raise the frame or shrink the type");
    m_index = service::detail::register_server(&owner, name.value,
        srv_traits<Svc>::service_name(), srv_traits<Svc>::type_hash(), this,
        &dispatch_request, &dispatch_flush);
  }
  /// Any other name form serves nothing: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam U the rejected name type.
   * \param[in] owner the node whose session the declaration belongs to.
   * \param[in] name the rejected name.
   * \param[in] cb the callback answering each request.
   */
  template<typename U>
  Service(Node & owner, U name, void (*cb)(const Request &, Response &)) = delete;

  /// No copies: one server answers one service.
  Service(const Service &) = delete;
  /// No copies: one server answers one service.
  Service & operator=(const Service &) = delete;
  /// No moves: one server answers one service.
  Service(Service &&) = delete;
  /// No moves: one server answers one service.
  Service & operator=(Service &&) = delete;

  /// Clears the server's registry record.
  /**
   * The record always clears, so no request reaches the dead server;
   * destroying after the first spin also sets the registration error,
   * since the announced service outlives its server.
   */
  ~Service()
  {
    if (m_index != 0xFFu) {
      service::detail::unregister_server(m_index);
    }
  }

  /// True when the registry accepted the service.
  /**
   * A post-bind or foreign-owner registration refuses, and so does a
   * full table or a name the frame cannot carry: ok() then reads false,
   * and the node carries the registration error.
   *
   * \return True when the service registered.
   */
  bool ok() const
  {
    return m_index != 0xFFu;
  }

private:
  static void dispatch_request(
    void *record, uint8_t index, uint8_t req_id, const uint8_t *payload,
    uint16_t len)
  {
    Service<Svc> *self = static_cast<Service<Svc> *>(record);
    uint8_t field = 0xFFu;

    /* An answer the link has not taken stays: the new request answers busy
     * instead of replacing it, and a wedged link counts the loss. */
    if (self->m_pending) {
      if (r2s_service_send_response(req_id, R2S_SVC_BUSY, NULL, 0u) != R2S_OK) {
        r2s_error_note(R2S_ERROR_TX_BUSY, 7u, index, 1u);
      }
      return;
    }

    /* Each request starts from a fresh slot: the same object serves every
     * callback, so bytes a shorter request leaves alone would otherwise
     * carry the previous one. */
    self->m_req = Request();
    switch (r2s_codec_decode(msg_traits<Request>::table(), msg_traits<Request>::type_index(),
        payload, len, R2S_SERVICE_NARROW, &self->m_req, &field))
    {
      case R2S_OK:
        break;
        /* GCOVR_EXCL_START: Trigger and SetBool requests are fixed size; a
         * bad bool fails as DECODE, and only a counted overflow is BOUNDS.
         * A future counted request must cover this arm. */
      case R2S_ERR_BOUNDS:
        r2s_error_note(R2S_ERROR_BOUND, 7u, index, 1u);
        r2s_framer_count_refused();
        self->stage_answer(req_id, R2S_SVC_BAD_PAYLOAD);
        return;
        /* GCOVR_EXCL_STOP */
      default:
        r2s_framer_count_refused();
        self->stage_answer(req_id, R2S_SVC_BAD_PAYLOAD);
        return;
    }
    /* Each request starts from a fresh answer: the same object serves
     * every callback, so fields the callback leaves alone would carry
     * the previous answer. */
    self->m_res = Response{};
    /* The flag covers the callback alone: the decode above reaches no
     * user code, so a spin or a blocking call it makes refuses. */
    {
      r2s::detail::dispatch_guard guard;
      self->m_callback(self->m_req, self->m_res);
    }
    self->stage_answer(req_id, R2S_SVC_OK);
  }

  static void dispatch_flush(void *record)
  {
    static_cast<Service<Svc> *>(record)->try_flush();
  }

  void stage_answer(uint8_t req_id, uint8_t status)
  {
    m_pending_req = req_id;
    m_pending_status = status;
    m_pending = true;
    try_flush();
  }

  void try_flush()
  {
    const uint8_t *payload = NULL;
    uint16_t len = 0u;
    uint8_t status;
    r2s_status_t rc;

    if (!m_pending) {
      return;
    }
    if (r2s_connected() == 0u) {
      m_pending = false;
      return;
    }
    /* The pending answer stayed a value, so it encodes here, into the
     * shared buffer the send below copies from before it returns. */
    status = m_pending_status;
    if (status == R2S_SVC_OK) {
      uint8_t *scratch = service::detail::scratch_buffer();
      r2s_codec_out_t out = {scratch, R2S_MAX_FRAME, 0u, 0u};
      uint8_t out_field = 0xFFu;

      if (r2s_codec_encode(msg_traits<Response>::table(), msg_traits<Response>::type_index(),
          &m_res, R2S_SERVICE_NARROW, &out, &out_field) != R2S_OK)
      {
        r2s_error_note(R2S_ERROR_BOUND, 7u, m_index, 1u);
        status = R2S_SVC_BAD_PAYLOAD;
      } else {
        payload = scratch;
        len = out.len;
      }
    }
    if (status != R2S_SVC_OK) {
      payload = NULL;
      len = 0u;
    }
    rc = r2s_service_send_response(m_pending_req, status, payload, len);
    if (rc == R2S_OK || rc == R2S_ERR_NOT_CONNECTED || rc == R2S_ERR_BOUNDS) {
      m_pending = false;
    } else if (rc == R2S_ERR_TX_BUSY) {
      /* The wedge is counted, so the host sees why the answer waits. */
      r2s_error_note(R2S_ERROR_TX_BUSY, 7u, m_index, 1u);
    }
  }

  void (*m_callback)(const Request &, Response &);
  uint8_t m_index;
  Request m_req;
  Response m_res;
  bool m_pending;
  uint8_t m_pending_status;
  uint8_t m_pending_req;
};

template<typename Svc>
/// The MCU side of one service call: calls the service and waits.
/**
 * Mirrors rclcpp::Client. The constructor registers the call against the
 * core table; call() sends one request and spins until its answer, a
 * refusal, the timeout or the disconnect. One object owns one registry
 * entry, so copies and moves would share it: both are deleted. Keep the
 * client alive while the node spins and across its calls.
 *
 * \tparam Svc the service type this client calls.
 */
class Client
{
public:
  /// The request message type this client sends.
  using Request = typename Svc::Request;
  /// The response message type this client waits for.
  using Response = typename Svc::Response;

  /// Registers the call against the core table.
  /**
   * A literal or a static array binds directly; any other pointer needs
   * an r2s::static_name, so a name built in a shorter-lived buffer is
   * refused instead of dangling across reconnects. A registration past
   * the first spin is refused, like a topic, as is one against a node
   * that does not own the session: ok() reads false then.
   *
   * \param[in] N the size of the name array, including its terminator.
   * \param[in,out] owner the node to spin while the call waits.
   * \param[in] name what to call, kept by reference.
   */
  template<size_t N>
  Client(Node & owner, const char (& name)[N])
  : Client(owner, static_name(name))
  {
  }
  /// Registers the call against the core table from a static pointer.
  /**
   * The escape hatch for a name the caller keeps alive another way,
   * such as a static pointer: the wrapper records that promise at the
   * call site. A registration past the first spin is refused, like a
   * topic, as is one against a node that does not own the session:
   * ok() reads false then.
   *
   * \param[in,out] owner the node to spin while the call waits.
   * \param[in] name what to call, kept by reference.
   */
  Client(Node & owner, static_name name)
  : m_owner(&owner), m_index(0xFFu)
  {
    /* A call the frame cannot hold fails here instead of dropping every
     * call at run time. A call frame is the payload with its four
     * header bytes and four framing bytes (FRM-2, SVR-1). */
    static_assert(srv_traits<Request>::max_payload() + 8u <= R2S_MAX_FRAME,
      "r2s::Client payload exceeds R2S_MAX_FRAME: raise the frame or shrink the type");
    m_index = service::detail::register_client(&owner, name.value,
        srv_traits<Svc>::service_name(), srv_traits<Svc>::type_hash());
  }
  /// Any other name form calls nothing: wrap it before announcing.
  /**
   * This overload refuses the call, so only a literal, a static array
   * or an r2s::static_name reaches the constructors above. It is a
   * template because a plain pointer overload would also catch literals.
   *
   * \tparam U the rejected name type.
   * \param[in,out] owner the node to spin while the call waits.
   * \param[in] name the rejected name.
   */
  template<typename U>
  Client(Node & owner, U name) = delete;

  /// No copies: one client owns one registry entry.
  Client(const Client &) = delete;
  /// No copies: one client owns one registry entry.
  Client & operator=(const Client &) = delete;
  /// No moves: one client owns one registry entry.
  Client(Client &&) = delete;
  /// No moves: one client owns one registry entry.
  Client & operator=(Client &&) = delete;

  /// True when the registry accepted the call.
  /**
   * A post-bind or foreign-owner registration refuses, and so does a
   * full table or a name the frame cannot carry: ok() then reads false,
   * and the node carries the registration error.
   *
   * \return True when the call registered.
   */
  bool ok() const
  {
    return m_index != 0xFFu;
  }

  /// Calls the service once, waiting for its answer.
  /**
   * Spins the node while it waits, so the sketch keeps serving its own
   * services meanwhile. Never call it from inside a callback: the
   * dispatch releases its frame only after the handler returns, so a
   * blocking call there would spin on the same frame. Such a call
   * refuses without sending and reports the busy service on the error
   * channel. Otherwise fails without sending when the message does not
   * encode, the link is down, or another call is still outstanding.
   *
   * \param[in] req the request to send.
   * \param[out] res the answer, valid only when the call returns true.
   * \return True with the host's ok answer, false on refusal, timeout,
   * disconnect, or a call from inside a callback.
   */
  R2S_NODISCARD bool call(const Request & req, Response & res)
  {
    uint8_t payload[R2S_MAX_FRAME];
    r2s_codec_out_t out = {payload, R2S_MAX_FRAME, 0u, 0u};
    uint8_t field = 0xFFu;
    uint8_t req_id = 0xFFu;
    uint8_t take_req = 0xFFu;
    uint8_t status = 0xFFu;
    uint16_t len = 0u;

    if (detail::in_dispatch()) {
      /* A blocking call from inside a callback would spin on the frame
       * being dispatched, redelivering it: refuse without sending and
       * report the busy service, the way the core reports a call the
       * channel cannot take. */
      r2s_error_note(R2S_ERROR_TX_BUSY, 7u, m_index, 1u);
      return false;
    }
    /* GCOVR_EXCL_START: Trigger requests are empty and always encode. */
    if (r2s_codec_encode(msg_traits<Request>::table(), msg_traits<Request>::type_index(), &req,
                            R2S_SERVICE_NARROW, &out, &field) != R2S_OK)
    {
      return false;
    }
    /* GCOVR_EXCL_STOP */
    if (r2s_service_call(m_index, payload, out.len, &req_id) != R2S_OK) {
      return false;
    }
    for (;; ) {
      r2s_status_t rc;

      if (m_owner->connected() == 0u) {
        return false;
      }
      m_owner->spin_some();
      rc = r2s_service_take_response(&take_req, &status, payload, (uint16_t)sizeof payload,
        &len);
      if (rc == R2S_SVC_EMPTY) {
        continue;
      }
      /* GCOVR_EXCL_START: the core stages a RESPONSE only under the
       * outstanding call's req id and the timeout path reports that same
       * id, so a staged mismatch is unreachable through the API. The check
       * stays so a future core change surfaces here instead of decoding
       * another call's answer. */
      if (take_req != req_id) {
        continue;
      }
      /* GCOVR_EXCL_STOP */
      if (status != R2S_SVC_OK) {
        return false;
      }
      /* The answer decodes into the caller's object, so it starts fresh:
       * bytes a shorter answer leaves alone would otherwise carry older
       * stack contents. The object is valid only on a true return. */
      res = Response();
      return r2s_codec_decode(msg_traits<Response>::table(), msg_traits<Response>::type_index(),
                 payload, len, R2S_SERVICE_NARROW, &res, &field) == R2S_OK;
    }
  }

private:
  Node *m_owner;
  uint8_t m_index;
};

} // namespace r2s

#ifdef R2S_TESTING
/// Host test builds only: empties the registry, so one binary runs many
/// tests from the same power-up state.
extern "C" void r2s_service_test_reset(void);
#endif

#endif
