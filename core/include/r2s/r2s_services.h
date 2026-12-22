// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors
/* services: the MCU side of the services channel (spec/protocol.md, section
 * 7.8). The table lives wherever the caller keeps it, flash or RAM, and the
 * binding names which; the session calls in for channel 7 frames. Compiled
 * only with R2S_WITH_SERVICES. */
#ifndef R2S_SERVICES_H
#define R2S_SERVICES_H

#include <stdint.h>

#include "r2s/r2s.h"
#include "r2s/r2s_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

/// SVC_QUERY: the host asks for the service table [SVR-7].
#define R2S_SVC_OP_QUERY 0x01u
/// SVC_DECLARE: one MCU service announcement.
#define R2S_SVC_OP_DECLARE 0x02u
/// SVC_STATUS: the host's verdict on one DECLARE.
#define R2S_SVC_OP_STATUS 0x03u
/// SVC_REQUEST: one call, either direction.
#define R2S_SVC_OP_REQUEST 0x04u
/// SVC_RESPONSE: one answer, either direction.
#define R2S_SVC_OP_RESPONSE 0x05u

/// The serving role a DECLARE names [SVR-2]: the MCU serves the service.
#define R2S_SVC_SERVER 0u
/// The calling role a DECLARE names: the MCU calls the service.
#define R2S_SVC_CLIENT 1u

/// The walk accepted the DECLARE [SVR-7], mirroring the topic verdicts.
#define R2S_SVC_STATUS_OK 0u
/// The walk refused an unknown service type.
#define R2S_SVC_STATUS_UNKNOWN_TYPE 1u
/// The walk refused a type hash mismatch.
#define R2S_SVC_STATUS_HASH_MISMATCH 2u
/// The walk refused a name the table already holds.
#define R2S_SVC_STATUS_NAME_CONFLICT 3u

/// The call succeeded [SVR-6].
#define R2S_SVC_OK 0u
/// The RESPONSE names no known service.
#define R2S_SVC_UNKNOWN_SERVICE 1u
/// The RESPONSE carries a payload that does not unpack.
#define R2S_SVC_BAD_PAYLOAD 2u
/// The server was busy and took nothing.
#define R2S_SVC_BUSY 3u

/// How many verdicts the table may hold.
/**
 * The session stores the host's walk verdict per entry, so the count stops
 * here. The generated configuration raises it together with the table when
 * the firmware needs more.
 */
#ifndef R2S_SERVICE_MAX_COUNT
#define R2S_SERVICE_MAX_COUNT 8u
#endif

/// What the take calls return with nothing waiting, so the application polls them every spin.
/**
 * Not an error.
 */
#define R2S_SVC_EMPTY 1

/// What take_response reports for a call the timeout retired [SVR-8].
/**
 * A local report, never a wire status, so it shares no value with [SVR-6].
 */
#define R2S_SVC_TIMEOUT 4u

/// Milliseconds without a RESPONSE before a call reports its timeout [SVR-8].
#ifndef R2S_SVC_CALL_TIMEOUT_MS
#define R2S_SVC_CALL_TIMEOUT_MS 5000u
#endif

/// The frame payload a REQUEST or RESPONSE may carry [SVR-1].
/**
 * The four leading bytes travel as the frame's own, so the caller's bytes
 * stop here. The generator sizes R2S_MAX_FRAME past it, and a sketch fails
 * here naming the service when a build flag shrinks the frame below it.
 */
#define SVC_MAX_CALL_PAYLOAD (R2S_MAX_FRAME - R2S_TX_OVERHEAD - 4u)

/// One service: the ROS type and service names, the role the MCU plays.
/**
 * Plus the first 8 bytes of the type's RIHS01 hash.
 */
typedef struct
{
  const char *type_name;  ///< The ROS type name, e.g. "std_srvs/srv/Trigger".
  const char *service_name;  ///< The service name the MCU serves or calls.
  uint8_t role;  ///< R2S_SVC_SERVER or R2S_SVC_CLIENT.
  uint8_t type_hash[8];  ///< The first 8 bytes of the type's RIHS01 hash.
} r2s_service_t;

#ifdef R2S_WITH_SERVICES
/// Binds the table the walk answers from.
/**
 * The table outlives the call: the static path passes its constant table
 * in flash. The bind is the single gate: it refuses a missing table, a
 * count above R2S_SERVICE_MAX_COUNT, a missing name, a name beyond the
 * varint range, an unknown role, or an entry that does not fit the
 * DECLARE frame, leaving the previous binding unchanged. Every entry is
 * read through R2S_FLASH_READ_BYTE, so a table the generator places with
 * R2S_FLASH binds on AVR. A table the firmware wrote at run time binds
 * through r2s_services_configure_ram() instead: flash and RAM addresses
 * overlap on AVR, so the readers cannot tell them apart and the caller
 * names the table's home.
 *
 * \param[in] services the table to install.
 * \param[in] count how many entries services holds.
 * \return R2S_OK on success, R2S_ERR_BOUNDS on a bad table.
 * \pre The caller keeps services alive past the call.
 */
r2s_status_t r2s_services_configure(const r2s_service_t *services, uint8_t count);

/// Binds a RAM table, as the runtime registration path fills one.
/**
 * The same gate as r2s_services_configure(), with plain reads.
 *
 * \param[in] services the table to install.
 * \param[in] count how many entries services holds.
 * \return R2S_OK on success, R2S_ERR_BOUNDS on a bad table.
 * \pre The caller keeps services alive past the call.
 */
r2s_status_t r2s_services_configure_ram(const r2s_service_t *services, uint8_t count);

/// How many services the table holds, 0 before any configuration.
/**
 * \return The configured service count.
 */
uint8_t r2s_services_count(void);

/// The table entry at index, or NULL past the count.
/**
 * Only dereference it for a table bound through r2s_services_configure_ram():
 * a flash entry's bytes live in the flash address space on AVR. Copy a flash
 * entry out with r2s_services_copy() first.
 *
 * \param[in] index the entry to read.
 * \return The entry, or NULL past the count.
 */
const r2s_service_t * r2s_services_get(uint8_t index);

/// A RAM copy of the entry at index, read through the bound table's readers.
/**
 * \param[in] index the entry to copy.
 * \param[out] out where the copy goes.
 * \return R2S_OK, or R2S_ERR_BOUNDS past the count or for a NULL out.
 */
r2s_status_t r2s_services_copy(uint8_t index, r2s_service_t *out);

/// The role byte of the entry at index, from flash or RAM, or 0xFF past the
/// count [SVR-2].
/**
 * One byte's read, so the dispatch and the session check a role without
 * copying a whole entry.
 *
 * \param[in] index the entry to read.
 * \return R2S_SVC_SERVER, R2S_SVC_CLIENT, or 0xFF past the count.
 */
uint8_t r2s_services_role(uint8_t index);

/// The host's walk verdict for the entry at index, or 0xFF when the host
/// answered nothing yet or the index is past the count.
/**
 * \param[in] index the entry to read.
 * \return The last STATUS verdict, or 0xFF when unknown.
 */
uint8_t r2s_services_status(uint8_t index);

/// The DECLARE payload length for the entry at index, or 0 when the entry
/// is missing. The session reserves the frame from this before streaming
/// it, so no buffer holds a frame.
/**
 * \param[in] index the entry to size.
 * \return The DECLARE payload length, or 0 past the count.
 */
uint16_t r2s_services_declare_len(uint8_t index);

/// Calls the service at index: streams a REQUEST on the reliable channel
/// with a fresh req_id.
/**
 * The payload travels as the packed encoding of the request message. Fails
 * with R2S_ERR_NOT_CONNECTED while not connected, with R2S_ERR_TX_BUSY
 * while a call or a reliable frame is still outstanding, and with
 * R2S_ERR_BOUNDS for an unknown index, a non-client entry, or a payload
 * the frame cannot carry; every failure sends nothing. The not-connected
 * failure is reported once per connection like a publish (SVR-9, ERR-3).
 * The answer arrives through r2s_service_take_response().
 *
 * \param[in] index the called service, a client-role entry.
 * \param[in] payload the packed request, or NULL for an empty request.
 * \param[in] len how many bytes payload holds.
 * \param[out] req_id the req_id the call travels under.
 * \return R2S_OK on success, R2S_ERR_NOT_CONNECTED, R2S_ERR_TX_BUSY or
 * R2S_ERR_BOUNDS as above.
 * \pre The caller keeps payload alive only for the call.
 */
r2s_status_t r2s_service_call(uint8_t index, const uint8_t *payload, uint16_t len, uint8_t *req_id);

/// Takes one waiting server REQUEST into the caller's buffer.
/**
 * Returns R2S_OK with the service index, the req_id and the packed request,
 * or R2S_SVC_EMPTY when nothing waits. The slot frees on a take, so the
 * next REQUEST has room.
 *
 * \param[out] index the served service the REQUEST names.
 * \param[out] req_id the req_id the RESPONSE must echo.
 * \param[out] payload the packed request bytes.
 * \param[in] cap how many bytes payload holds.
 * \param[out] len how many bytes the REQUEST carried.
 * \return R2S_OK with a request, R2S_SVC_EMPTY when nothing waits.
 */
r2s_status_t r2s_service_take_request(
  uint8_t *index, uint8_t *req_id, uint8_t *payload, uint16_t cap,
  uint16_t *len);

/// Answers the taken REQUEST: streams a RESPONSE echoing req_id on the
/// reliable channel.
/**
 * A nonzero status carries no response payload [SVR-6]. Fails with
 * R2S_ERR_NOT_CONNECTED while not connected, with R2S_ERR_TX_BUSY while a
 * reliable frame is still outstanding, and with R2S_ERR_BOUNDS for a
 * reserved status or a payload the frame cannot carry; every failure sends
 * nothing.
 *
 * \param[in] req_id the req_id the take call reported.
 * \param[in] status one of the R2S_SVC_* RESPONSE codes.
 * \param[in] payload the packed response, or NULL for an empty one.
 * \param[in] len how many bytes payload holds.
 * \return R2S_OK on success, R2S_ERR_NOT_CONNECTED, R2S_ERR_TX_BUSY or
 * R2S_ERR_BOUNDS as above.
 * \pre req_id came from r2s_service_take_request() and is still unanswered,
 * or names a REQUEST the full slot answers busy itself [REL-9].
 */
r2s_status_t r2s_service_send_response(
  uint8_t req_id, uint8_t status, const uint8_t *payload,
  uint16_t len);

/// Takes one call outcome into the caller's buffer.
/**
 * Returns R2S_OK with the req_id, the outcome status and the packed
 * response: the wire status for a RESPONSE, R2S_SVC_TIMEOUT for a call the
 * timeout retired [SVR-8]. A timeout carries no payload. Returns
 * R2S_SVC_EMPTY when no outcome waits.
 *
 * \param[out] req_id the call the outcome answers.
 * \param[out] status the RESPONSE status, or R2S_SVC_TIMEOUT.
 * \param[out] payload the packed response bytes.
 * \param[in] cap how many bytes payload holds.
 * \param[out] len how many bytes the outcome carried.
 * \return R2S_OK with an outcome, R2S_SVC_EMPTY when nothing waits.
 */
r2s_status_t r2s_service_take_response(
  uint8_t *req_id, uint8_t *status, uint8_t *payload, uint16_t cap,
  uint16_t *len);

/// Records the host's walk verdict for one entry. The session calls this
/// for every STATUS that answers a DECLARE.
/**
 * Verdicts past the table or past R2S_SVC_STATUS_NAME_CONFLICT change
 * nothing; the session refuses those frames before calling.
 *
 * \param[in] index the entry the verdict names.
 * \param[in] status one of the R2S_SVC_STATUS_* verdicts.
 */
void r2s_services_note_status(uint8_t index, uint8_t status);

/// Answers one QUERY: a DECLARE for an announced index, a plain STATUS 1
/// past the table [SVR-7]. The session calls this in ANNOUNCING.
/**
 * \param[in] index the entry the QUERY names.
 */
void r2s_services_answer_query(uint8_t index);

/// Applies one incoming REQUEST the session already acked.
/**
 * Only a rel_seq past the last applied one applies; a repeat of the last
 * applied is reported duplicate [REL-8]. A REQUEST with a new rel_seq that
 * arrives while the slot is full is reported full without stamping it: the
 * caller acks it and answers busy, and a later retry still differs from
 * the last applied one [REL-9].
 *
 * \param[in] rel_seq the rel_seq the frame carried.
 * \param[in] index the served entry, already checked server-role.
 * \param[in] req_id the req_id the RESPONSE must echo.
 * \param[in] payload the packed request bytes.
 * \param[in] len how many bytes payload holds.
 * \return 1 stored, 0 duplicate, -1 slot full.
 */
int r2s_services_apply_request(
  uint8_t rel_seq, uint8_t index, uint8_t req_id, const uint8_t *payload,
  uint16_t len);

/// Records a busy-answered REQUEST as the last applied one.
/**
 * The full-slot answer consumes the frame's rel_seq the way applying it
 * would, so a duplicate of the busy rel is acked and dropped instead of
 * answered again [REL-9]. The session calls this only after the busy
 * RESPONSE went out; a busy answer that never leaves keeps its rel_seq
 * applicable instead.
 *
 * \param[in] rel_seq the rel_seq the busy answer consumed.
 */
void r2s_services_note_consumed(uint8_t rel_seq);

/// Applies one incoming RESPONSE the session already acked.
/**
 * Only a rel_seq past the last applied one applies [REL-8]. A RESPONSE
 * answers only the call outstanding under its own req_id; any other is
 * acked and dropped [SVR-5].
 *
 * \param[in] rel_seq the rel_seq the frame carried.
 * \param[in] req_id the call the RESPONSE answers.
 * \param[in] status the SVR-6 status, already checked on the wire.
 * \param[in] payload the packed response bytes.
 * \param[in] len how many bytes payload holds.
 * \return 1 consumed, 0 duplicate.
 */
int r2s_services_apply_response(
  uint8_t rel_seq, uint8_t req_id, uint8_t status, const uint8_t *payload,
  uint16_t len);

/// Clears the outstanding frame when its ack arrives. The session calls
/// this for every channel 7 ack; anything else changes nothing [REL-2].
/**
 * \param[in] rel_seq the acked rel_seq.
 */
void r2s_services_note_ack(uint8_t rel_seq);

/// Runs the retransmit timer: resends the outstanding frame, or drops and
/// counts it after 3 retries [REL-2]. The session calls this while
/// connected, ahead of the heartbeat.
/**
 * \param[in] now the tick the frame carries.
 */
void r2s_services_poll(uint32_t now);

/// Drops the streams, the slots and the outstanding call: a re-handshake
/// drops all reliable state on both sides [REL-5]. The session calls this
/// on entering ANNOUNCING and on entering CONNECTED.
/**
 * A retired call reports nothing further; the take stays empty for it.
 */
void r2s_services_note_reconnect(void);
#endif

#ifdef R2S_TESTING
/// Host test builds only: clears the service state, as r2s_test_reset() calls it.
void r2s_services_test_reset(void);
#endif

#ifdef __cplusplus
}
#endif

#endif
