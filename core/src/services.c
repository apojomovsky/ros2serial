// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors
/* services: the MCU side of the services channel. The table below is the
 * firmware's announced set; the slots hold one waiting REQUEST, one call
 * outcome and the outstanding MCU-to-host frame. The session calls in for
 * channel 7 frames, handshake transitions and the retry timer. */
#include "r2s/r2s_services.h"

#include <stddef.h>
#include <string.h>

#include "r2s/r2s.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"

#ifdef R2S_WITH_SERVICES
/* A reliable frame waits this long for its ack before it goes out again,
 * and is dropped after this many retries (REL-2). */
#define SVC_REL_RETRY_MS 500u
#define SVC_REL_RETRIES 3u

/* A reliable frame's header bytes ahead of the body: the opcode, the
 * rel_seq and the two ids. The reserve and the held length name it once,
 * and the emit below writes exactly these four. */
#define SVC_REL_HDR_LEN 4u

static struct
{
  const r2s_service_t *table;
  uint8_t count;
  uint8_t table_in_flash;
  uint8_t verdict[R2S_SERVICE_MAX_COUNT];
  /* The MCU-to-host stream of channel 7 (REL-2, REL-8, SVR-4): one frame
   * outstanding with its timer and retries, one rel_seq stream. A second
   * send while one is outstanding fails busy, nothing queues. */
  uint8_t tx_seq;
  uint8_t rel_next;
  uint8_t rx_rel_last;
  uint8_t rx_rel_valid;
  uint8_t out_active;
  uint8_t out_rel;
  uint8_t out_retries;
  uint32_t out_deadline;
  uint16_t out_len;
  uint8_t out_payload[R2S_MAX_FRAME];
  /* One waiting server REQUEST (SVR-5): the slot frees on a take. */
  uint8_t req_active;
  uint8_t req_index;
  uint8_t req_id;
  uint16_t req_len;
  uint8_t req_payload[R2S_MAX_FRAME];
  /* One call outcome (SVR-5, SVR-8): a stored RESPONSE, or a timeout the
   * take reports and retires. */
  uint8_t resp_active;
  uint8_t resp_req;
  uint8_t resp_status;
  uint16_t resp_len;
  uint8_t resp_payload[R2S_MAX_FRAME];
  /* The outstanding client call: its req_id and the tick it started on,
   * for the SVR-8 timeout. */
  uint8_t call_active;
  uint8_t call_req;
  uint32_t call_start;
  uint8_t next_req;
} services;

/* One DECLARE frame's fields: the opcode, the walk index, the role, the
 * hash and each name as its length varint and bytes. */
static void write_declare(
  r2s_tx_builder_t *b, uint8_t index, const r2s_service_t *service)
{
  size_t type_len = strlen(service->type_name);
  size_t name_len = strlen(service->service_name);

  r2s_tx_builder_byte(b, R2S_SVC_OP_DECLARE);
  r2s_tx_builder_byte(b, index);
  r2s_tx_builder_byte(b, service->role);
  r2s_tx_builder_bytes(b, service->type_hash, (uint16_t)sizeof service->type_hash);
  r2s_tx_builder_string(b, service->type_name, (uint16_t)type_len);
  r2s_tx_builder_string(b, service->service_name, (uint16_t)name_len);
}

/* The DECLARE length the walk answer reserves: the same writer counted. */
static uint32_t measured_declare_len(uint8_t index, const r2s_service_t *service)
{
  r2s_tx_builder_t measure;

  r2s_tx_builder_begin(&measure, 1u);
  write_declare(&measure, index, service);
  return r2s_tx_builder_len(&measure);
}

/* One entry in RAM. A flash table goes byte by byte through
 * R2S_FLASH_READ_BYTE; a RAM table is a plain copy. The name strings stay in
 * RAM either way, so the copied pointers read as plain memory. */
static void table_copy(
  const r2s_service_t *table, uint8_t index, r2s_service_t *out,
  uint8_t from_flash)
{
  if (from_flash != 0u) {
    const uint8_t *src = (const uint8_t *)&table[index];
    uint8_t *dst = (uint8_t *)out;
    size_t i;

    for (i = 0u; i < sizeof(r2s_service_t); i++) {
      dst[i] = R2S_FLASH_READ_BYTE(src + i);
    }
  } else {
    *out = table[index];
  }
}

/* One entry's role, from flash or RAM like the copy above. The call path and
 * the session read only this byte on every REQUEST, where copying the whole
 * entry would waste the stack of a part this table is meant for. */
static uint8_t table_role(const r2s_service_t *table, uint8_t index, uint8_t from_flash)
{
  if (from_flash != 0u) {
    return R2S_FLASH_READ_BYTE(&table[index].role);
  }
  return table[index].role;
}

/* Whether the entry can be announced and answered: a known role, names that
 * fit the strings the frames carry, and a DECLARE frame that fits. */
static r2s_status_t check_entry(uint8_t index, const r2s_service_t *service)
{
  if (service->type_name == NULL || service->service_name == NULL) {
    return R2S_ERR_BOUNDS;
  }
  if (strlen(service->type_name) > R2S_VARINT_MAX ||
    strlen(service->service_name) > R2S_VARINT_MAX)
  {
    return R2S_ERR_BOUNDS;
  }
  if (service->role != R2S_SVC_SERVER && service->role != R2S_SVC_CLIENT) {
    return R2S_ERR_BOUNDS;
  }
  /* The walk answer measures the same writer, so an entry that fits here
   * fits there. */
  if (measured_declare_len(index, service) > (uint32_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD)) {
    return R2S_ERR_BOUNDS;
  }
  return R2S_OK;
}

static r2s_status_t bind(const r2s_service_t *table, uint8_t count, uint8_t from_flash)
{
  uint8_t i;

  if ((table == NULL && count != 0u) || count > R2S_SERVICE_MAX_COUNT) {
    return R2S_ERR_BOUNDS;
  }
  for (i = 0u; i < count; i++) {
    r2s_service_t entry;

    table_copy(table, i, &entry, from_flash);
    if (check_entry(i, &entry) != R2S_OK) {
      return R2S_ERR_BOUNDS;
    }
  }
  services.table = table;
  services.count = count;
  services.table_in_flash = from_flash;
  for (i = 0u; i < count; i++) {
    services.verdict[i] = 0xFFu;
  }
  return R2S_OK;
}

r2s_status_t r2s_services_configure(const r2s_service_t *services_table, uint8_t count)
{
  return bind(services_table, count, 1u);
}

r2s_status_t r2s_services_configure_ram(const r2s_service_t *services_table, uint8_t count)
{
  return bind(services_table, count, 0u);
}

/* The entry at index copied into out, read through the bound table's readers. */
static r2s_status_t entry_copy(uint8_t index, r2s_service_t *out)
{
  if (out == NULL || index >= services.count) {
    return R2S_ERR_BOUNDS;
  }
  table_copy(services.table, index, out, services.table_in_flash);
  return R2S_OK;
}

uint8_t r2s_services_count(void)
{
  return services.count;
}

const r2s_service_t * r2s_services_get(uint8_t index)
{
  if (index >= services.count) {
    return NULL;
  }
  return &services.table[index];
}

r2s_status_t r2s_services_copy(uint8_t index, r2s_service_t *out)
{
  return entry_copy(index, out);
}

uint8_t r2s_services_role(uint8_t index)
{
  if (index >= services.count) {
    return 0xFFu;
  }
  return table_role(services.table, index, services.table_in_flash);
}

uint8_t r2s_services_status(uint8_t index)
{
  if (index >= services.count) {
    return 0xFFu;
  }
  return services.verdict[index];
}

uint16_t r2s_services_declare_len(uint8_t index)
{
  r2s_service_t entry;

  if (entry_copy(index, &entry) != R2S_OK) {
    return 0u;
  }
  return (uint16_t)measured_declare_len(index, &entry);
}

void r2s_services_note_status(uint8_t index, uint8_t status)
{
  if (index < services.count && status <= R2S_SVC_STATUS_NAME_CONFLICT) {
    services.verdict[index] = status;
  }
}

/* Milliseconds to ticks: on 16-bit ints (AVR) ms * R2S_TICK_HZ would
 * overflow, so the product is 32-bit, the way the session converts its own
 * timers. */
static uint32_t ms_to_ticks(uint32_t ms)
{
  return (ms * (uint32_t)R2S_TICK_HZ) / 1000u;
}

/* Streams one channel 7 frame of payload_len bytes, advancing the frame seq
 * past a frame the transmitter accepted. */
static r2s_status_t send_frame(const uint8_t *payload, uint16_t payload_len)
{
  r2s_tx_builder_t emit;
  uint16_t i;

  if (r2s_tx_begin(7u, services.tx_seq, payload_len) != R2S_OK) {
    return R2S_ERR_TX_BUSY;
  }
  r2s_tx_builder_begin(&emit, 0u);
  /* The caller hands over exactly the bytes it reserved, so the emit below
   * feeds the reserved length byte for byte. */
  for (i = 0u; i < payload_len; i++) {
    r2s_tx_builder_byte(&emit, payload[i]);
  }
  /* GCOVR_EXCL_START: the caller reserved this length, so the emit cannot
   * fall short; the cut keeps the transmitter usable if it does. */
  if (emit.status != R2S_OK) {
    (void)r2s_tx_end();
    return R2S_ERR_TX_BUSY;
  }
  if (r2s_tx_end() != R2S_OK) {
    return R2S_ERR_TX_BUSY;
  }
  /* GCOVR_EXCL_STOP */
  services.tx_seq++;
  return R2S_OK;
}

/* Streams one reliable frame and holds its bytes for the retransmit timer:
 * at most one reliable payload is outstanding per direction (REL-2). The
 * frame carries the next rel_seq of this direction's own stream (REL-8),
 * which moves in lockstep with the host's under stop-and-wait. The rel_seq
 * is spent once the transmitter takes the frame, so a busy transmitter
 * leaves the stream numbering whole. */
static r2s_status_t queue_reliable(
  uint8_t op, uint8_t second, uint8_t third, const uint8_t *payload,
  uint16_t len, uint32_t now)
{
  uint16_t total = (uint16_t)((uint32_t)len + SVC_REL_HDR_LEN);
  uint8_t rel;

  if (r2s_tx_begin(7u, services.tx_seq, total) != R2S_OK) {
    return R2S_ERR_TX_BUSY;
  }
  rel = services.rel_next++;
  services.out_payload[0] = op;
  services.out_payload[1] = rel;
  services.out_payload[2] = second;
  services.out_payload[3] = third;
  {
    r2s_tx_builder_t emit;
    uint16_t i;

    r2s_tx_builder_begin(&emit, 0u);
    /* The frame carries the four header bytes and the held body, exactly
     * the length the begin reserved. */
    r2s_tx_builder_byte(&emit, op);
    r2s_tx_builder_byte(&emit, rel);
    r2s_tx_builder_byte(&emit, second);
    r2s_tx_builder_byte(&emit, third);
    for (i = 0u; i < len; i++) {
      services.out_payload[4u + i] = payload[i];
      r2s_tx_builder_byte(&emit, payload[i]);
    }
    /* GCOVR_EXCL_START: the begin reserved this layout, so the emit cannot
     * fall short; the cut keeps the transmitter usable if it does. */
    if (emit.status != R2S_OK) {
      (void)r2s_tx_end();
      return R2S_ERR_TX_BUSY;
    }
    if (r2s_tx_end() != R2S_OK) {
      return R2S_ERR_TX_BUSY;
    }
    /* GCOVR_EXCL_STOP */
  }
  services.tx_seq++;
  services.out_active = 1u;
  services.out_rel = rel;
  services.out_retries = 0u;
  services.out_len = total;
  services.out_deadline = now;
  return R2S_OK;
}

/* One DECLARE answering a QUERY, streamed byte by byte so no buffer holds
 * the frame. */
static void send_declare(uint8_t index)
{
  r2s_service_t entry;
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  /* The caller answers a QUERY for an announced index, so the copy holds. */
  (void)entry_copy(index, &entry);
  r2s_tx_builder_begin(&measure, 1u);
  write_declare(&measure, index, &entry);
  if (r2s_tx_begin(7u, services.tx_seq, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  write_declare(&emit, index, &entry);
  /* GCOVR_EXCL_START: the measure reserved this layout, so the emit cannot
   * fall short; the cut keeps the transmitter usable if it does. */
  if (emit.status != R2S_OK) {
    (void)r2s_tx_end();
    return;
  }
  if (r2s_tx_end() != R2S_OK) {
    return;
  }
  /* GCOVR_EXCL_STOP */
  services.tx_seq++;
}

/* One plain STATUS answering a QUERY past the table: under the request
 * retry, never a reliable frame, rel_seq 0 (SVR-7). */
static void send_plain_status(uint8_t index, uint8_t status)
{
  const uint8_t payload[] = {R2S_SVC_OP_STATUS, 0u, index, status};

  (void)send_frame(payload, sizeof payload);
}

void r2s_services_answer_query(uint8_t index)
{
  if (index < services.count) {
    send_declare(index);
  } else {
    send_plain_status(index, R2S_SVC_UNKNOWN_SERVICE);
  }
}

r2s_status_t r2s_service_call(uint8_t index, const uint8_t *payload, uint16_t len, uint8_t *req_id)
{
  uint8_t req;
  uint32_t now;

  if (r2s_connected() == 0u) {
    /* A client send while not connected fails and sends nothing,
     * reported once per connection like a publish (SVR-9, ERR-3). */
    r2s_error_note(R2S_ERROR_NOT_CONNECTED, 7u, 0xFFu, 1u);
    return R2S_ERR_NOT_CONNECTED;
  }
  if (req_id == NULL || index >= services.count ||
    r2s_services_role(index) != R2S_SVC_CLIENT ||
    (payload == NULL && len > 0u) || len > SVC_MAX_CALL_PAYLOAD)
  {
    return R2S_ERR_BOUNDS;
  }
  /* A second send while one is outstanding fails busy and sends nothing:
   * at most one reliable payload is outstanding per direction (REL-2),
   * and at most one call is outstanding (SVR-10). */
  if (services.out_active != 0u || services.call_active != 0u) {
    return R2S_ERR_TX_BUSY;
  }
  req = services.next_req;
  now = r2s_port_tick();
  if (queue_reliable(R2S_SVC_OP_REQUEST, req, index, payload, len, now) != R2S_OK) {
    return R2S_ERR_TX_BUSY;
  }
  services.next_req++;
  *req_id = req;
  services.call_active = 1u;
  services.call_req = req;
  services.call_start = now;
  return R2S_OK;
}

r2s_status_t r2s_service_take_request(
  uint8_t *index, uint8_t *req_id, uint8_t *payload, uint16_t cap,
  uint16_t *len)
{
  uint16_t i;

  if (services.req_active == 0u) {
    return R2S_SVC_EMPTY;
  }
  /* A buffer the REQUEST does not fit in fails without freeing the slot,
   * so the application retries with room. */
  if (cap < services.req_len) {
    return R2S_ERR_BOUNDS;
  }
  *index = services.req_index;
  *req_id = services.req_id;
  for (i = 0u; i < services.req_len; i++) {
    payload[i] = services.req_payload[i];
  }
  *len = services.req_len;
  services.req_active = 0u;
  return R2S_OK;
}

r2s_status_t r2s_service_send_response(
  uint8_t req_id, uint8_t status, const uint8_t *payload,
  uint16_t len)
{
  if (r2s_connected() == 0u) {
    r2s_error_note(R2S_ERROR_NOT_CONNECTED, 7u, 0xFFu, 1u);
    return R2S_ERR_NOT_CONNECTED;
  }
  if (status > R2S_SVC_BUSY || (payload == NULL && len > 0u) || len > SVC_MAX_CALL_PAYLOAD) {
    return R2S_ERR_BOUNDS;
  }
  if (services.out_active != 0u) {
    return R2S_ERR_TX_BUSY;
  }
  return queue_reliable(R2S_SVC_OP_RESPONSE, req_id, status, payload, len, r2s_port_tick());
}

r2s_status_t r2s_service_take_response(
  uint8_t *req_id, uint8_t *status, uint8_t *payload, uint16_t cap,
  uint16_t *len)
{
  if (services.resp_active != 0u) {
    /* A buffer the outcome does not fit in fails without freeing the
     * slot, so the application retries with room. */
    if (cap < services.resp_len) {
      return R2S_ERR_BOUNDS;
    }
    *req_id = services.resp_req;
    *status = services.resp_status;
    for (uint16_t i = 0u; i < services.resp_len; i++) {
      payload[i] = services.resp_payload[i];
    }
    *len = services.resp_len;
    services.resp_active = 0u;
    return R2S_OK;
  }
  /* A call with no RESPONSE within the timeout reports the timeout and
   * retires the req_id (SVR-8). */
  if (services.call_active != 0u &&
    (uint32_t)(r2s_port_tick() - services.call_start) >= ms_to_ticks(R2S_SVC_CALL_TIMEOUT_MS))
  {
    *req_id = services.call_req;
    *status = R2S_SVC_TIMEOUT;
    *len = 0u;
    services.call_active = 0u;
    return R2S_OK;
  }
  return R2S_SVC_EMPTY;
}

/* Duplicates are acked and not applied: only a rel_seq past the last
 * applied one applies (REL-8). A REQUEST with a new rel_seq that arrives
 * while the slot is full is reported held, unstamped: the caller acks it
 * and answers busy, and a later retry still differs from the last applied
 * one (REL-9). */
int r2s_services_apply_request(
  uint8_t rel_seq, uint8_t index, uint8_t req_id, const uint8_t *payload,
  uint16_t len)
{
  uint16_t i;

  if (services.rx_rel_valid != 0u && rel_seq == services.rx_rel_last) {
    return 0;
  }
  if (services.req_active != 0u) {
    return -1;
  }
  services.rx_rel_last = rel_seq;
  services.rx_rel_valid = 1u;
  services.req_active = 1u;
  services.req_index = index;
  services.req_id = req_id;
  services.req_len = len;
  for (i = 0u; i < len; i++) {
    services.req_payload[i] = payload[i];
  }
  return 1;
}

/* A RESPONSE answers only the call outstanding under its own req_id: any
 * other is acked and dropped (SVR-5). */
int r2s_services_apply_response(
  uint8_t rel_seq, uint8_t req_id, uint8_t status, const uint8_t *payload,
  uint16_t len)
{
  uint16_t i;

  if (services.rx_rel_valid != 0u && rel_seq == services.rx_rel_last) {
    return 0;
  }
  services.rx_rel_last = rel_seq;
  services.rx_rel_valid = 1u;
  if (services.call_active == 0u || req_id != services.call_req) {
    return 0;
  }
  services.call_active = 0u;
  services.resp_active = 1u;
  services.resp_req = req_id;
  services.resp_status = status;
  services.resp_len = len;
  for (i = 0u; i < len; i++) {
    services.resp_payload[i] = payload[i];
  }
  return 1;
}

void r2s_services_note_ack(uint8_t rel_seq)
{
  /* An ack for the outstanding frame frees the stream; anything else is a
   * duplicate or a stranger (REL-2). */
  if (services.out_active != 0u && rel_seq == services.out_rel) {
    services.out_active = 0u;
  }
}

void r2s_services_note_consumed(uint8_t rel_seq)
{
  services.rx_rel_last = rel_seq;
  services.rx_rel_valid = 1u;
}

/* The 500 ms timer: resends the outstanding frame, or drops and counts it
 * after 3 retries (REL-2). A busy transmitter spends no retry: the frame
 * stays due past the failed attempt. */
void r2s_services_poll(uint32_t now)
{
  if (services.out_active == 0u ||
    (uint32_t)(now - services.out_deadline) < ms_to_ticks(SVC_REL_RETRY_MS))
  {
    return;
  }
  if (services.out_retries >= SVC_REL_RETRIES) {
    services.out_active = 0u;
    r2s_framer_count_refused();
    return;
  }
  if (send_frame(services.out_payload, services.out_len) != R2S_OK) {
    services.out_deadline = now - ms_to_ticks(SVC_REL_RETRY_MS);
    return;
  }
  services.out_retries++;
  services.out_deadline = now;
}

void r2s_services_note_reconnect(void)
{
  /* A re-handshake drops all reliable state on both sides (REL-5). */
  services.tx_seq = 0u;
  services.rel_next = 0u;
  services.rx_rel_last = 0u;
  services.rx_rel_valid = 0u;
  services.out_active = 0u;
  services.out_retries = 0u;
  services.req_active = 0u;
  services.resp_active = 0u;
  /* The outstanding call retires with the stream: the take reports
   * nothing further for it. */
  services.call_active = 0u;
}
#endif

#ifdef R2S_TESTING
void r2s_services_test_reset(void)
{
#ifdef R2S_WITH_SERVICES
  services.table = NULL;
  services.count = 0u;
  services.table_in_flash = 0u;
  services.tx_seq = 0u;
  services.rel_next = 0u;
  services.rx_rel_last = 0u;
  services.rx_rel_valid = 0u;
  services.out_active = 0u;
  services.out_retries = 0u;
  services.req_active = 0u;
  services.resp_active = 0u;
  services.call_active = 0u;
  services.next_req = 0u;
#endif
}
#endif

#if !defined(R2S_WITH_SERVICES) && !defined(R2S_TESTING)
/* ISO C needs at least one declaration in a translation unit. */
typedef int r2s_services_unused;
#endif
