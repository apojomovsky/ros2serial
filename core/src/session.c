// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* session: the MCU side of the handshake and the link. It announces the
 * firmware on boot, answers the host through ANNOUNCING, and sends heartbeats
 * while CONNECTED (spec/protocol.md, sections 7 and 8). */
#include "r2s/r2s_session.h"

#include <float.h>
#include <string.h>

#include "r2s/r2s.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"
#ifdef R2S_WITH_PARAMS
#include "r2s/r2s_params.h"
#endif
#ifdef R2S_WITH_SERVICES
#include "r2s/r2s_services.h"
#endif
#ifdef R2S_WITH_ACTIONS
#include "r2s/r2s_actions.h"
#endif

#ifdef R2S_WITH_CODEC
#include "r2s/r2s_codec.h"
#endif
#ifdef R2S_WITH_TIME
#include "r2s/r2s_time.h"
#endif

/* The link states (SES-1, SES-6, SES-7). */
#define ANNOUNCING 0u
#define CONNECTED 1u

/* Control opcodes (CTL-16). The TOPIC answer's opcode lives with the
 * writer that emits it. */
#define OP_HELLO_REQ 0x01u
#define OP_HELLO 0x02u
#define OP_TOPIC_REQ 0x03u
#define OP_TOPIC_STATUS 0x05u
#define OP_READY 0x06u

/* Time opcodes (TIM-10). */
#define OP_PING 0x01u
#define OP_PONG 0x02u
#define OP_CORRECTION 0x03u

/* ANNOUNCING repeats HELLO this often without host traffic (SES-5), and
 * answers other host frames with HELLO at most this often (SES-3). */
#define HELLO_REPEAT_MS 1000u
#define HELLO_NACK_MS 100u

/* The CTL-2 feature bits this build sets: bit 0 for time, bit 1 for logging,
 * bits 2 and 3 for parameters and the reliable channel, bits 3 and 6 for
 * services and the reliable channel, bits 3 and 7 for actions and the
 * reliable channel; bit 4 is informational. Each bit rides on the switch
 * of the calls it announces. */
#if DBL_MANT_DIG == FLT_MANT_DIG
#define R2S_FEATURE_BASE 0x10u
#else
#define R2S_FEATURE_BASE 0x00u
#endif
#ifdef R2S_WITH_LOG
#define R2S_FEATURE_LOG 0x02u
#else
#define R2S_FEATURE_LOG 0x00u
#endif
#ifdef R2S_WITH_TIME
#define R2S_FEATURE_TIME 0x01u
#else
#define R2S_FEATURE_TIME 0x00u
#endif
#ifdef R2S_WITH_PARAMS
#define R2S_FEATURE_PARAMS 0x0Cu
#else
#define R2S_FEATURE_PARAMS 0x00u
#endif
#ifdef R2S_WITH_SERVICES
#define R2S_FEATURE_SERVICES 0x48u
#else
#define R2S_FEATURE_SERVICES 0x00u
#endif
#ifdef R2S_WITH_ACTIONS
#define R2S_FEATURE_ACTIONS 0x88u
#else
#define R2S_FEATURE_ACTIONS 0x00u
#endif
#define R2S_FEATURE_BITS (R2S_FEATURE_BASE | R2S_FEATURE_LOG | R2S_FEATURE_TIME | \
  R2S_FEATURE_PARAMS | R2S_FEATURE_SERVICES | R2S_FEATURE_ACTIONS)

/* tick_hz is 1000 times a divisor of 10^6, so a tick converts to nanoseconds
 * with integer math alone (CTL-8). A failing build names the rule here. */
typedef char r2s_tick_hz_form[(R2S_TICK_HZ >= 1000u && R2S_TICK_HZ % 1000u == 0u &&
    (1000000u % (R2S_TICK_HZ / 1000u)) == 0u) ?
    1 :
    -1];

/* The bound table holds at most R2S_TOPIC_MAX_COUNT entries, and the session
 * indexes its R2S_SESSION_MAX_TOPICS arrays by accessor index: the arrays
 * cover every bindable count only when the bindable maximum fits them. */
typedef char r2s_topic_max_within_session_max[(R2S_TOPIC_MAX_COUNT <=
    R2S_SESSION_MAX_TOPICS) ? 1 : -1];

/* A STATUS payload is its opcode, rel_seq, index and verdict. */
#define REL_STATUS_LEN 4u

/* A reliable payload waits this long for its ack before it goes out again,
 * and is dropped after this many retries (REL-2). */
#define REL_RETRY_MS 500u
#define REL_RETRIES 3u

static struct
{
  uint8_t state;
  const char *node_name;
  uint8_t status[R2S_SESSION_MAX_TOPICS];
  uint8_t tx_seq[R2S_SESSION_MAX_TOPICS];
  uint8_t rx_expected[R2S_SESSION_MAX_TOPICS];
  uint16_t rx_lost[R2S_SESSION_MAX_TOPICS];
  uint8_t tx_seq_ctrl;
  uint8_t tx_seq_hb;
#if defined(R2S_WITH_PARAMS) || defined(R2S_WITH_SERVICES) || defined(R2S_WITH_ACTIONS)
  /* The ack channel's frame seq, shared by every reliable channel: one
   * counter serves the acks the parameters, the services and the actions
   * send (REL-4). */
  uint8_t tx_seq_ack;
#endif
#ifdef R2S_WITH_TIME
  uint8_t tx_seq_time;
#endif
  uint32_t token;
  uint32_t last_host_tick;
  uint32_t last_hello_tick;
  uint32_t last_hb_tick;
  uint32_t last_nack_tick;
  uint8_t heard;
#ifdef R2S_WITH_PARAMS
  /* The reliable channel (REL-1, REL-2, REL-4, REL-5, REL-8): the frame
   * seq of the parameter channel, the last applied SET rel_seq and the
   * next STATUS one, and the outstanding STATUS with its timer and
   * retries. A second applied SET waits in the pending slot while the
   * first is outstanding; a conforming host never fills it. */
  uint8_t tx_seq_param;
  uint8_t rx_rel_last;
  uint8_t rx_rel_valid;
  uint8_t tx_rel_next;
  uint8_t rel_out_active;
  uint8_t rel_out_rel;
  uint8_t rel_out_retries;
  uint32_t rel_out_deadline;
  uint8_t rel_out_payload[REL_STATUS_LEN];
  uint8_t rel_pending_active;
  uint8_t rel_pending_rel;
  uint8_t rel_pending_payload[REL_STATUS_LEN];
#endif
} session = {.node_name = ""};

static uint32_t ms_to_ticks(uint32_t ms)
{
  /* On 16-bit ints (AVR) ms * R2S_TICK_HZ would overflow, so the product is
   * 32-bit: at most 2000 * 10^6, which fits. */
  return (ms * (uint32_t)R2S_TICK_HZ) / 1000u;
}

static void emit_hello(r2s_tx_builder_t *b, const char *node_name);

static r2s_status_t bind(
  const char *node_name, const r2s_topic_t *topics, uint8_t topic_count,
  uint8_t table_in_flash)
{
  size_t name_len;
  r2s_status_t rc;

  if (node_name == NULL) {
    return R2S_ERR_BOUNDS;
  }
  name_len = strlen(node_name);
  if (name_len > R2S_VARINT_MAX) {
    return R2S_ERR_BOUNDS;
  }
  /* The HELLO answer measures the same writer over the candidate name,
   * so a name that fits here fits there. Each announced count rides one
   * byte whatever the count, so the length the stale counts give is the
   * length the live ones give. */
  {
    r2s_tx_builder_t measure;

    r2s_tx_builder_begin(&measure, 1u);
    emit_hello(&measure, node_name);
    if (r2s_tx_builder_len(&measure) > (uint32_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD)) {
      return R2S_ERR_BOUNDS;
    }
  }
  /* The bind is the single gate for the table: it validates names and
   * sizes, and binds only a table it accepts, so a refusal below changes
   * nothing announced. Flash and RAM tables bind through their own entry
   * point, because their addresses overlap on AVR. */
  if (table_in_flash != 0u) {
    rc = r2s_topics_configure(topics, topic_count);
  } else {
    rc = r2s_topics_configure_ram(topics, topic_count);
  }
  if (rc != R2S_OK) {
    return R2S_ERR_BOUNDS;
  }
  session.node_name = node_name;
  return R2S_OK;
}

r2s_status_t r2s_session_configure(
  const char *node_name, const r2s_topic_t *topics,
  uint8_t topic_count)
{
  return bind(node_name, topics, topic_count, 1u);
}

r2s_status_t r2s_session_configure_ram(
  const char *node_name, const r2s_topic_t *topics,
  uint8_t topic_count)
{
  return bind(node_name, topics, topic_count, 0u);
}

uint8_t r2s_session_find_topic(uint8_t topic_id)
{
  return r2s_topic_find(topic_id);
}

uint8_t r2s_session_topic_flags(uint8_t index)
{
  r2s_topic_t topic;

  if (r2s_topic_copy(index, &topic) != R2S_OK) {
    return 0u;
  }
  return topic.flags;
}

uint8_t r2s_session_topic_status(uint8_t index)
{
  return session.status[index];
}

uint32_t r2s_session_token(void)
{
  return session.token;
}

uint8_t r2s_session_tx_seq(uint8_t index)
{
  return session.tx_seq[index];
}

void r2s_session_advance_tx_seq(uint8_t index)
{
  session.tx_seq[index] = (uint8_t)(session.tx_seq[index] + 1u);
}

uint16_t r2s_session_note_rx_seq(uint8_t index, uint8_t seq)
{
  /* Both differences wrap mod 256 in uint8_t, which is the count [FRM-15]
   * names; the widening sum keeps every gap. */
  session.rx_lost[index] += (uint16_t)(uint8_t)(seq - session.rx_expected[index]);
  session.rx_expected[index] = (uint8_t)(seq + 1u);
  return session.rx_lost[index];
}

uint16_t r2s_session_rx_lost(uint8_t index)
{
  return session.rx_lost[index];
}

#ifdef R2S_WITH_PARAMS
/* A re-handshake drops the parameter stream's reliable state (REL-5). The
 * ack channel's frame seq is shared by every reliable channel, so the link
 * reset below owns it instead of this stream. The retry test library keeps
 * the last applied rel_seq past the handshake, so a retried SET past it is
 * acked but never applied and no verdict goes out. */
static void drop_reliable(void)
{
  session.tx_seq_param = 0u;
#ifndef R2S_TEST_INJECT_KEEP_RXREL
  session.rx_rel_last = 0u;
  session.rx_rel_valid = 0u;
#endif
  session.tx_rel_next = 0u;
  session.rel_out_active = 0u;
  session.rel_out_retries = 0u;
  session.rel_pending_active = 0u;
}
#endif

/* The link state every handshake restarts ([SES-11], [REL-5]): the per-topic
 * frame seqs with the next expected receive seq, the ack channel's frame
 * seq with its one counter serving every reliable channel, and the
 * parameter and service streams' reliable state through their module hooks. Both
 * transitions and the test reset call it, so the three never disagree
 * again.
 *
 * Outside it stay the state a completed handshake owns: the control,
 * heartbeat and time seqs restart at READY with the log and error report
 * seqs, the TOPIC_STATUS verdicts stay until the next walk, and the
 * actions walk and goal state resets on a return to ANNOUNCING only, since
 * the walks resolve before READY. The lost count is not restarted by any
 * handshake, since it counts frames since boot ([FRM-15]). */
static void reset_link_state(void)
{
  uint8_t i;

  for (i = 0u; i < R2S_SESSION_MAX_TOPICS; i++) {
    session.tx_seq[i] = 0u;
    session.rx_expected[i] = 0u;
  }
#if defined(R2S_WITH_PARAMS) || defined(R2S_WITH_SERVICES) || defined(R2S_WITH_ACTIONS)
  session.tx_seq_ack = 0u;
#endif
#ifdef R2S_WITH_PARAMS
  drop_reliable();
#endif
#ifdef R2S_WITH_SERVICES
  r2s_services_note_reconnect();
#endif
}

static void enter_announcing(uint32_t now)
{
  uint8_t i;

  session.state = ANNOUNCING;
  session.heard = 0u;
  for (i = 0u; i < R2S_SESSION_MAX_TOPICS; i++) {
    session.status[i] = 0xFFu;
  }
  /* The seq counters restart with the handshake ([SES-11]); the lost count
   * stays, since it counts frames since boot ([FRM-15]). */
  reset_link_state();
#ifdef R2S_WITH_ACTIONS
  r2s_actions_note_reset();
#endif
  session.last_hello_tick = now;
  session.last_nack_tick = now - ms_to_ticks(HELLO_NACK_MS);
}

static void enter_connected(uint32_t now)
{
  session.state = CONNECTED;
  session.tx_seq_ctrl = 0u;
  session.tx_seq_hb = 0u;
  /* The topic and reliable seqs restart with the handshake ([SES-11],
   * [REL-5]); the TOPIC_STATUS verdicts the walk stored stay, since
   * publishes are gated on them while connected. */
  reset_link_state();
#ifdef R2S_WITH_TIME
  session.tx_seq_time = 0u;
#endif
#ifdef R2S_WITH_LOG
  r2s_log_note_connected();
#endif
  /* The report sequence restarts with the handshake, and a new connection
   * may report a not-connected failure again; failures the old connection
   * counted flush now. */
  r2s_error_note_connected();
  session.last_hb_tick = now;
}

/* Every sender below measures its fields, reserves the measured length,
 * then emits the same fields: the reservation always matches the emit, and
 * a short emit never advances the seq. The short end is unreachable by
 * construction, so the suite hook watches it instead. */

/* One HELLO frame's fields (CTL-16): the opcode, the version, the token and
 * the limits, one byte per announced count, and the node name as its length
 * varint and bytes. bind() bounds the name, so the cast cannot truncate. */
static void emit_hello(r2s_tx_builder_t *b, const char *node_name)
{
  size_t raw = strlen(node_name);

  r2s_tx_builder_byte(b, OP_HELLO);
  r2s_tx_builder_byte(b, R2S_PROTOCOL_VERSION);
  r2s_tx_builder_byte(b, 0x00u);
  r2s_tx_builder_u32(b, session.token);
  r2s_tx_builder_u16(b, R2S_MAX_FRAME);
  r2s_tx_builder_u16(b, R2S_FRAMER_RX_CAPACITY);
  r2s_tx_builder_u32(b, R2S_TICK_HZ);
  r2s_tx_builder_byte(b, R2S_FEATURE_BITS);
  r2s_tx_builder_byte(b, r2s_topic_count());
#ifdef R2S_WITH_PARAMS
  r2s_tx_builder_byte(b, r2s_params_count());
#else
  r2s_tx_builder_byte(b, 0u);
#endif
#ifdef R2S_WITH_SERVICES
  r2s_tx_builder_byte(b, r2s_services_count());
#else
  r2s_tx_builder_byte(b, 0u);
#endif
#ifdef R2S_WITH_ACTIONS
  r2s_tx_builder_byte(b, r2s_actions_count());
#else
  r2s_tx_builder_byte(b, 0u);
#endif
  r2s_tx_builder_string(b, node_name, (uint16_t)raw);
}

static void send_hello(void)
{
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  r2s_tx_builder_begin(&measure, 1u);
  emit_hello(&measure, session.node_name);
  if (r2s_tx_begin(0u, session.tx_seq_ctrl, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  emit_hello(&emit, session.node_name);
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
  session.tx_seq_ctrl++;
}

static void send_topic(uint8_t index)
{
  r2s_topic_t topic;
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  /* on_control refuses an index past the count, so the copy holds. */
  (void)r2s_topic_copy(index, &topic);
  r2s_tx_builder_begin(&measure, 1u);
  r2s_topic_write_declare(&measure, index, &topic);
  if (r2s_tx_begin(0u, session.tx_seq_ctrl, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  r2s_topic_write_declare(&emit, index, &topic);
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
  session.tx_seq_ctrl++;
}

/* One heartbeat frame's fields: the four framer counters little-endian. */
static void emit_heartbeat(r2s_tx_builder_t *b, const r2s_framer_counters_t *count)
{
  r2s_tx_builder_u16(b, count->rx_frames);
  r2s_tx_builder_u16(b, count->crc_errors);
  r2s_tx_builder_u16(b, count->rx_overflows);
  r2s_tx_builder_u16(b, count->dropped_frames);
}

static void send_heartbeat(void)
{
  const r2s_framer_counters_t *count = r2s_framer_counters();
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  r2s_tx_builder_begin(&measure, 1u);
  emit_heartbeat(&measure, count);
  if (r2s_tx_begin(4u, session.tx_seq_hb, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  emit_heartbeat(&emit, count);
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
  session.tx_seq_hb++;
}

static void refuse(void)
{
  r2s_framer_count_refused();
}

/* Answers a non-handshake host frame, defined below; the reliable channel
 * calls it for frames that need no other answer. */
static void answer_with_hello(uint32_t now);

#if defined(R2S_WITH_PARAMS) || defined(R2S_WITH_SERVICES) || defined(R2S_WITH_ACTIONS)
/* One ack for the reliable frame received, on the ack channel with the
 * channel and rel_seq it carried (REL-1). When the link cannot take bytes
 * the ack is dropped and the busy transmitter reported (REL-6): the
 * sender's retry brings the frame back. The parameters, the services and
 * the actions channels share it, each on its own rel_seq stream. */
/* One ack frame's fields (REL-1): the channel and rel_seq received. */
static void emit_ack(r2s_tx_builder_t *b, uint8_t channel, uint8_t rel_seq)
{
  r2s_tx_builder_byte(b, channel);
  r2s_tx_builder_byte(b, rel_seq);
}

static void send_ack(uint8_t channel, uint8_t rel_seq)
{
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  r2s_tx_builder_begin(&measure, 1u);
  emit_ack(&measure, channel, rel_seq);
  if (r2s_tx_begin(6u, session.tx_seq_ack, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    r2s_error_note(R2S_ERROR_TX_BUSY, channel, 0xFFu, 1u);
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  emit_ack(&emit, channel, rel_seq);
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
  session.tx_seq_ack++;
}
#endif

#ifdef R2S_WITH_ACTIONS
/* The actions channel's ack: the single ack counter serves every reliable
 * channel, so the actions layer sends through here instead of its own. */
void r2s_session_send_ack(uint8_t channel, uint8_t rel_seq)
{
  send_ack(channel, rel_seq);
}
#endif

#ifdef R2S_WITH_PARAMS
/* One STATUS frame from its payload, with the next parameter frame seq
 * (REL-4). A frame that finds no space stays outstanding and due at once,
 * without counting a retry the link never carried. Reports whether the
 * frame went on the wire, so the timer spends retries only on it. */
static r2s_status_t send_status_now(const uint8_t *payload, uint32_t now)
{
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;
  uint8_t i;

  /* The retry buffer holds exactly one STATUS: the measure below counts it,
   * so the reserve always matches the emit. */
  r2s_tx_builder_begin(&measure, 1u);
  r2s_tx_builder_bytes(&measure, payload, REL_STATUS_LEN);
  if (r2s_tx_begin(3u, session.tx_seq_param, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    session.rel_out_deadline = now - ms_to_ticks(REL_RETRY_MS);
    return R2S_ERR_TX_BUSY;
  }
  r2s_tx_builder_begin(&emit, 0u);
  for (i = 0u; i < REL_STATUS_LEN; i++) {
    r2s_tx_builder_byte(&emit, payload[i]);
  }
  /* GCOVR_EXCL_START: the measure counted the buffer, so the emit cannot
   * fall short; the cut keeps the transmitter usable if it does. */
  if (emit.status != R2S_OK) {
    (void)r2s_tx_end();
    session.rel_out_deadline = now - ms_to_ticks(REL_RETRY_MS);
    return R2S_ERR_TX_BUSY;
  }
  if (r2s_tx_end() != R2S_OK) {
    session.rel_out_deadline = now - ms_to_ticks(REL_RETRY_MS);
    return R2S_ERR_TX_BUSY;
  }
  /* GCOVR_EXCL_STOP */
  session.tx_seq_param++;
  session.rel_out_deadline = now;
  return R2S_OK;
}

/* The pending STATUS becomes outstanding and goes out at once, with a fresh
 * timer and retry count. */
static void promote_status(uint32_t now)
{
  uint8_t i;

  if (session.rel_pending_active == 0u) {
    return;
  }
  session.rel_out_active = 1u;
  session.rel_out_rel = session.rel_pending_rel;
  session.rel_out_retries = 0u;
  for (i = 0u; i < REL_STATUS_LEN; i++) {
    session.rel_out_payload[i] = session.rel_pending_payload[i];
  }
  session.rel_pending_active = 0u;
  (void)send_status_now(session.rel_out_payload, now);
}

/* Holds the STATUS for the retransmit timer: at most one reliable payload
 * is outstanding per direction (REL-2). The STATUS carries the next rel_seq
 * of this direction's own stream (REL-8), which moves with the host's own
 * stream instead of in lockstep with it. A second verdict waits behind the
 * first; a third overwrites the pending one, unless the pending verdict is
 * refused and the new one applied: an applied verdict needs no wire, while
 * a refused one reports the failure, so the applied verdict waits instead.
 * Either way the busy transmitter reports the full slot, since a verdict
 * must not be lost silently (REL-9). */
static void queue_status(uint8_t index, uint8_t status, uint32_t now)
{
  uint8_t payload[REL_STATUS_LEN];
  uint8_t status_rel = session.tx_rel_next++;

  payload[0] = R2S_PARAM_OP_STATUS;
  payload[1] = status_rel;
  payload[2] = index;
  payload[3] = status;
  if (session.rel_out_active == 0u) {
    uint8_t i;

    session.rel_out_active = 1u;
    session.rel_out_rel = status_rel;
    session.rel_out_retries = 0u;
    for (i = 0u; i < REL_STATUS_LEN; i++) {
      session.rel_out_payload[i] = payload[i];
    }
    (void)send_status_now(session.rel_out_payload, now);
  } else if (session.rel_pending_active == 0u ||
    session.rel_pending_payload[3] == R2S_PARAM_APPLIED || status != R2S_PARAM_APPLIED)
  {
    uint8_t i;

    if (session.rel_pending_active != 0u) {
      r2s_error_note(R2S_ERROR_TX_BUSY, 3u, index, 1u);
    }
    session.rel_pending_active = 1u;
    session.rel_pending_rel = status_rel;
    for (i = 0u; i < REL_STATUS_LEN; i++) {
      session.rel_pending_payload[i] = payload[i];
    }
  } else {
    r2s_error_note(R2S_ERROR_TX_BUSY, 3u, index, 1u);
  }
}

/* One plain STATUS frame's fields (PAR-7, PAR-8): the opcode, rel_seq 0,
 * the index and the verdict. */
static void emit_plain_status(r2s_tx_builder_t *b, uint8_t index, uint8_t status)
{
  r2s_tx_builder_byte(b, R2S_PARAM_OP_STATUS);
  r2s_tx_builder_byte(b, 0u);
  r2s_tx_builder_byte(b, index);
  r2s_tx_builder_byte(b, status);
}

/* One plain DECLARE answering a PARAM_REQ (PAR-7, PAR-8), streamed byte by
 * byte so no buffer holds the frame. */
static void send_declare(uint8_t index)
{
  const r2s_param_t *param = r2s_params_get(index);
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  /* The caller answers a PARAM_REQ for an announced index, so the entry
   * exists. */
  r2s_tx_builder_begin(&measure, 1u);
  r2s_params_write_declare(&measure, index, param);
  if (r2s_tx_begin(3u, session.tx_seq_param, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  r2s_params_write_declare(&emit, index, param);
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
  session.tx_seq_param++;
}

/* One plain STATUS answering a PARAM_REQ past the table (PAR-7, PAR-8):
 * under the request retry, never a reliable frame, rel_seq 0. */
static void send_plain_status(uint8_t index, uint8_t status)
{
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  r2s_tx_builder_begin(&measure, 1u);
  emit_plain_status(&measure, index, status);
  if (r2s_tx_begin(3u, session.tx_seq_param, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  emit_plain_status(&emit, index, status);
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
  session.tx_seq_param++;
}

static void on_params(const uint8_t *payload, uint16_t len, uint32_t now)
{
  uint8_t rel_seq;
  uint8_t index;
  int code;

  /* In ANNOUNCING a PARAM_REQ is answered the way SES-2 answers a
   * TOPIC_REQ, and anything else is ignored like any other non-handshake
   * frame. */
  if (session.state == ANNOUNCING) {
    if (len == 2u && payload[0] == R2S_PARAM_OP_REQ) {
      if (payload[1] < r2s_params_count()) {
        send_declare(payload[1]);
      } else {
        send_plain_status(payload[1], R2S_PARAM_UNKNOWN_INDEX);
      }
    } else {
      answer_with_hello(now);
    }
    return;
  }
  /* The ANNOUNCING branch above returned and those are the only states. A
   * SET carries its opcode, rel_seq and index; anything else on the
   * channel is refused. A value the encoding cannot carry is refused too
   * (PAR-3); a decodable one earns its verdict (PAR-5). */
  if (len < 3u || payload[0] != R2S_PARAM_OP_SET) {
    refuse();
    return;
  }
  rel_seq = payload[1];
  index = payload[2];
  if (index >= r2s_params_count()) {
    code = R2S_PARAM_UNKNOWN_INDEX;
  } else {
    code = r2s_params_check_set(index, payload + 3u, (uint16_t)(len - 3u));
    if (code < 0) {
      refuse();
      return;
    }
  }
  /* Every reliable frame is acked, duplicates included, and the payload
   * applied at most once: only a rel_seq past the last applied one applies
   * (REL-8). */
  send_ack(3u, rel_seq);
  if (session.rx_rel_valid != 0u && rel_seq == session.rx_rel_last) {
    return;
  }
  session.rx_rel_last = rel_seq;
  session.rx_rel_valid = 1u;
  if (code == R2S_PARAM_APPLIED) {
    r2s_params_store(index, payload + 3u, (uint16_t)(len - 3u));
  }
  queue_status(index, (uint8_t)code, now);
}

#endif

#if defined(R2S_WITH_PARAMS) || defined(R2S_WITH_ACTIONS)
static void on_ack(const uint8_t *payload, uint16_t len, uint32_t now)
{
  /* A stale ack in ANNOUNCING is answered like any other non-handshake
   * frame. An ID 6 frame is never acked itself (REL-4). */
  if (session.state == ANNOUNCING) {
    answer_with_hello(now);
    return;
  }
  /* The ANNOUNCING branch above returned and those are the only states. */
  if (len != 2u) {
    return;
  }
#ifdef R2S_WITH_PARAMS
  /* Channel 3 names the reliable exchange the ack answers. */
  if (payload[0] == 3u && session.rel_out_active != 0u && payload[1] == session.rel_out_rel) {
    session.rel_out_active = 0u;
    promote_status(now);
  }
#endif
#ifdef R2S_WITH_ACTIONS
  /* Channel 8 names the actions exchange the ack answers. */
  if (payload[0] == 8u) {
    r2s_actions_on_ack(payload[1], now);
  }
#endif
}
#endif

#ifdef R2S_WITH_PARAMS

/* The 500 ms timer: resends the outstanding STATUS, or drops and counts it
 * after 3 retries (REL-2). A pending STATUS moves up either way, so an
 * applied SET is never left unreported. A busy transmitter spends no
 * retry: the frame stays due past the failed attempt. */
static void params_poll(uint32_t now)
{
  if (session.rel_out_active == 0u ||
    (uint32_t)(now - session.rel_out_deadline) < ms_to_ticks(REL_RETRY_MS))
  {
    return;
  }
  if (session.rel_out_retries >= REL_RETRIES) {
    session.rel_out_active = 0u;
    r2s_framer_count_refused();
    promote_status(now);
    return;
  }
  if (send_status_now(session.rel_out_payload, now) != R2S_OK) {
    return;
  }
  session.rel_out_retries++;
}
#endif

#ifdef R2S_WITH_SERVICES
/* An ack for the MCU-to-host services stream: frees it when it names the
 * outstanding frame, and ignores anything else (REL-2). A stale ack in
 * ANNOUNCING is answered like any other non-handshake frame. */
static void on_service_ack(const uint8_t *payload, uint16_t len, uint32_t now)
{
  if (session.state == ANNOUNCING) {
    answer_with_hello(now);
    return;
  }
  if (len != 2u || payload[0] != 7u) {
    return;
  }
  r2s_services_note_ack(payload[1]);
}

/* The services channel (SVR-7, SVR-9, SVR-4 to SVR-6, REL-8). Walk answers
 * go out in ANNOUNCING; REQUEST and RESPONSE frames ride the reliable
 * channel while connected, acked every time and applied at most once. */
static void on_services(const uint8_t *payload, uint16_t len, uint32_t now)
{
  /* In ANNOUNCING a QUERY is answered the way SES-2 answers a TOPIC_REQ,
   * a STATUS verdict is stored, and anything else is answered like any
   * other non-handshake frame. */
  if (session.state == ANNOUNCING) {
    if (len == 2u && payload[0] == R2S_SVC_OP_QUERY) {
      r2s_services_answer_query(payload[1]);
    } else if (len == 4u && payload[0] == R2S_SVC_OP_STATUS) {
      /* A reserved verdict is refused the way a bad TOPIC_STATUS is;
       * anything else is stored. */
      if (payload[3] > R2S_SVC_STATUS_NAME_CONFLICT) {
        refuse();
      } else {
        r2s_services_note_status(payload[2], payload[3]);
      }
    } else {
      answer_with_hello(now);
    }
    return;
  }
  if (len < 4u) {
    refuse();
    return;
  }
  switch (payload[0]) {
    case R2S_SVC_OP_REQUEST: {
        /* The frame carries rel_seq, req_id and the service index in that
         * order (SVR-1). The host calls a service the MCU announced as one
         * it calls itself, and an index past the table reads as no role:
         * both are refused without an ack, like an undecodable SET. The
         * accessor reads the bound table's home, so a flash table works. */
        if (r2s_services_role(payload[3]) != R2S_SVC_SERVER) {
          refuse();
          return;
        }
        send_ack(7u, payload[1]);
        /* A full slot answers busy instead of refusing and dropping the
         * frame: the caller gets a definite answer and can retry with a
         * new call (REL-9). A busy answer that goes out consumes its
         * rel_seq; one the link cannot take leaves it applicable instead,
         * and a busy transmitter report notes the loss. */
        if (r2s_services_apply_request(payload[1], payload[3], payload[2], payload + 4u,
          (uint16_t)(len - 4u)) < 0)
        {
          if (r2s_service_send_response(payload[2], R2S_SVC_BUSY, NULL, 0u) != R2S_OK) {
            r2s_error_note(R2S_ERROR_TX_BUSY, 7u, payload[3], 1u);
            refuse();
            return;
          }
          r2s_services_note_consumed(payload[1]);
        }
        return;
      }
    case R2S_SVC_OP_RESPONSE:
      /* A RESPONSE with a reserved status is refused before its ack. */
      if (payload[3] > R2S_SVC_BUSY) {
        refuse();
        return;
      }
      send_ack(7u, payload[1]);
      r2s_services_apply_response(payload[1], payload[2], payload[3], payload + 4u,
        (uint16_t)(len - 4u));
      return;
    default:
      break;
  }
  refuse();
}
#endif

#ifdef R2S_WITH_TIME
static uint32_t read_u32(const uint8_t *at)
{
  return (uint32_t)at[0] | ((uint32_t)at[1] << 8u) | ((uint32_t)at[2] << 16u) | ((uint32_t)at[3] <<
         24u);
}

static int16_t read_i16(const uint8_t *at)
{
  return (int16_t)((uint16_t)at[0] | ((uint16_t)at[1] << 8u));
}

/* A CORRECTION carries its five fields in this many payload bytes (TIM-10);
 * the drift and the nanosec stay inside the header's limits (TIM-4, TIM-11).
 * Anything else is refused before it can anchor r2s_now. */
#define TIME_CORRECTION_LEN 15u

/* One PONG frame's fields (TIM-10): the opcode, the ping id and the tick. */
static void emit_pong(r2s_tx_builder_t *b, uint8_t ping_id, uint32_t tick)
{
  r2s_tx_builder_byte(b, OP_PONG);
  r2s_tx_builder_byte(b, ping_id);
  r2s_tx_builder_u32(b, tick);
}

static void send_pong(uint8_t ping_id, uint32_t tick)
{
  r2s_tx_builder_t measure;
  r2s_tx_builder_t emit;

  r2s_tx_builder_begin(&measure, 1u);
  emit_pong(&measure, ping_id, tick);
  if (r2s_tx_begin(1u, session.tx_seq_time, (uint16_t)r2s_tx_builder_len(&measure)) != R2S_OK) {
    return;
  }
  r2s_tx_builder_begin(&emit, 0u);
  emit_pong(&emit, ping_id, tick);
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
  session.tx_seq_time++;
}

static void on_time(uint32_t delimiter_tick, const uint8_t *payload, uint16_t len)
{
  int16_t drift;
  uint32_t nanosec;

  if (len == 0u) {
    refuse();
    return;
  }
  switch (payload[0]) {
    case OP_PING:
      if (len != 2u) {
        refuse();
        return;
      }
      send_pong(payload[1], delimiter_tick);
      break;
    case OP_CORRECTION:
      if (len != TIME_CORRECTION_LEN) {
        refuse();
        return;
      }
      drift = read_i16(payload + 13u);
      nanosec = read_u32(payload + 9u);
      if (drift > R2S_TIME_MAX_DRIFT_PPM || drift < -R2S_TIME_MAX_DRIFT_PPM ||
        nanosec >= R2S_TIME_MAX_NANOSEC)
      {
        refuse();
        return;
      }
      r2s_time_note_correction(read_u32(payload + 1u), (int32_t)read_u32(payload + 5u), nanosec,
      drift);
      break;
    default:
      refuse();
      break;
  }
}
#endif

/* Answers a non-handshake host frame with HELLO, at most once per 100 ms
 * (SES-3). Solicited answers do not go through here and are never limited.
 * The receive loop stops polling once the budget is spent, so an answer
 * here always finds budget left. */
static void answer_with_hello(uint32_t now)
{
  if ((uint32_t)(now - session.last_nack_tick) >= ms_to_ticks(HELLO_NACK_MS)) {
    session.last_nack_tick = now;
    send_hello();
  }
}

static void on_control(uint32_t now, const uint8_t *payload, uint16_t len)
{
  uint8_t i;

  if (len == 0u) {
    refuse();
    return;
  }
  switch (payload[0]) {
    case OP_HELLO_REQ:
      if (len != 2u) {
        refuse();
        return;
      }
      enter_announcing(now);
      send_hello();
      break;
    case OP_TOPIC_REQ:
      if (len != 2u || payload[1] >= r2s_topic_count()) {
        refuse();
        return;
      }
      send_topic(payload[1]);
      break;
    case OP_TOPIC_STATUS:
      if (len != 3u || payload[2] > 3u) {
        refuse();
        return;
      }
      i = r2s_topic_find(payload[1]);
      if (i == 0xFFu) {
        refuse();
        r2s_error_note(R2S_ERROR_UNKNOWN_TOPIC, payload[1], 0xFFu, 1u);
        break;
      }
      session.status[i] = payload[2];
      return;
    case OP_READY: {
        /* The token lives in RAM from here (SES-10); a zero token or a
         * short frame is refused and changes nothing. T3 builds one host
         * test library with R2S_TEST_INJECT_READY_ZERO_TOKEN, which keeps
         * a zero token, so the model test can show it catches the breach. */
        uint32_t token;

        if (len != 5u) {
          refuse();
          return;
        }
        token = (uint32_t)payload[1] | ((uint32_t)payload[2] << 8u) | ((uint32_t)payload[3] <<
          16u) |
          ((uint32_t)payload[4] << 24u);
#ifndef R2S_TEST_INJECT_READY_ZERO_TOKEN
        if (token == 0u) {
          refuse();
          return;
        }
#endif
        if (session.state == ANNOUNCING) {
          session.token = token;
          enter_connected(now);
        }
        break;
      }
    default:
      refuse();
      break;
  }
}

static void on_frame(const r2s_frame_t *frame)
{
  uint8_t topic = frame->data[0];
  const uint8_t *payload = frame->data + 2u;
  uint16_t payload_len = (uint16_t)(frame->len - 4u);

  /* Every frame the framer accepted proves the host is alive, whichever
   * channel it arrived on and whether the session refuses it. */
  session.last_host_tick = frame->tick;
  if (topic == 0u) {
    on_control(frame->tick, payload, payload_len);
  } else if (topic == 4u) {
    if (payload_len != 0u) {
      refuse();
    } else if (session.state == ANNOUNCING) {
      answer_with_hello(frame->tick);
    }
#ifdef R2S_WITH_TIME
  } else if (topic == 1u) {
    /* While connected a PING is answered and a CORRECTION anchors
     * r2s_now(); in ANNOUNCING both are answered like any other
     * non-handshake frame ([SES-3]). */
    if (session.state == CONNECTED) {
      on_time(frame->tick, payload, payload_len);
    } else {
      /* ANNOUNCING is the only other state. */
      answer_with_hello(frame->tick);
    }
#endif
#ifdef R2S_WITH_PARAMS
  } else if (topic == 3u) {
    on_params(payload, payload_len, frame->tick);
#endif
#if defined(R2S_WITH_PARAMS) || defined(R2S_WITH_SERVICES) || defined(R2S_WITH_ACTIONS)
  } else if (topic == 6u) {
#if defined(R2S_WITH_PARAMS) || defined(R2S_WITH_ACTIONS)
    on_ack(payload, payload_len, frame->tick);
#endif
#ifdef R2S_WITH_SERVICES
    on_service_ack(payload, payload_len, frame->tick);
  #endif
#endif
#ifdef R2S_WITH_SERVICES
  } else if (topic == 7u) {
    on_services(payload, payload_len, frame->tick);
#endif
  } else if (topic <= 6u) {
    /* The channels later tickets own (log, error report), and the
     * parameters, services and ack channels in a build without them:
     * accepted, and answered in ANNOUNCING like any other
     * non-handshake frame, otherwise ignored. */
    if (session.state == ANNOUNCING) {
      answer_with_hello(frame->tick);
    }
#ifdef R2S_WITH_ACTIONS
  } else if (topic == 8u) {
    /* The walk answers in ANNOUNCING; any other non-handshake frame is
     * answered like one ([SES-3]). In CONNECTED the actions layer owns
     * the channel. Without the layer the channel stays unowned, so the
     * reserved rule below applies instead. */
    if (session.state == ANNOUNCING &&
      (payload_len == 0u || (payload[0] != R2S_ACT_OP_QUERY && payload[0] != R2S_ACT_OP_STATUS)))
    {
      answer_with_hello(frame->tick);
    } else {
      r2s_actions_on_frame(payload, payload_len, frame->tick, session.state == CONNECTED);
    }
#endif
  } else if (topic >= 16u) {
#ifdef R2S_WITH_CODEC
    /* A configured topic dispatches while connected; in ANNOUNCING the
     * frame is answered like any other non-handshake frame ([SES-3]). */
    if (session.state == CONNECTED) {
      r2s_codec_dispatch(topic, frame->data[1], payload, payload_len);
    } else {
      answer_with_hello(frame->tick);
    }
#else
    /* A user topic has no consumer until the codec lands; it is accepted
     * and ignored, and in ANNOUNCING answered so the host notices. */
    if (session.state == ANNOUNCING) {
      answer_with_hello(frame->tick);
    }
#endif
  } else {
    /* Reserved IDs are ignored without counting and without a reply, ahead
     * of the ANNOUNCING rule (SYS-4 over SES-3). */
  }
  if (session.state == ANNOUNCING) {
    session.heard = 1u;
  }
}

void r2s_init(void)
{
  uint32_t now = r2s_port_tick();

  session.token = 0u;
  session.tx_seq_ctrl = 0u;
  session.tx_seq_hb = 0u;
#ifdef R2S_WITH_TIME
  session.tx_seq_time = 0u;
#endif
  enter_announcing(now);
  /* A chip whose loader logs on the data UART leaves bytes with no
   * delimiter on the line, which would prefix this HELLO and make the host
   * drop it for a bad CRC (FRM-14). The flush is the boot's alone: no
   * later HELLO can find a partial frame it did not send. */
  (void)r2s_tx_flush_line();
  send_hello();
}

void r2s_spin_some(void)
{
  uint16_t n = 0u;
  r2s_frame_t frame;
  uint32_t now;
  uint16_t overflow = 0u;
  uint16_t too_large = 0u;
  uint8_t too_large_topic = 0xFFu;

  /* A spin from inside a callback returns at once: the framer still holds
   * the frame being dispatched, so a nested poll would redeliver it. */
  if (r2s_in_dispatch() != 0u) {
    return;
  }
  /* The spin shares one transmit budget across its answers, so a host in a
   * retry loop cannot keep a blocking port writing. Frames past the budget
   * stay queued for later spins, and the host retry rules cover the wait. */
  r2s_tx_note_spin_start();
  while (n < R2S_SPIN_MAX_FRAMES && r2s_tx_spin_used() < R2S_SPIN_MAX_TX &&
    r2s_framer_poll(&frame) != 0u)
  {
    on_frame(&frame);
    r2s_framer_release();
    n++;
  }
  /* Drops the framer refused outright never reach on_frame, so their
   * reports are taken here: overflows name no topic, while a frame past
   * the limit names the topic it decoded. The flush also releases a
   * report whose rate limit expired with no new failure. */
  r2s_framer_take_error_reports(&overflow, &too_large, &too_large_topic);
  if (overflow != 0u) {
    r2s_error_note(R2S_ERROR_RX_OVERFLOW, 0xFFu, 0xFFu, overflow);
  }
  if (too_large != 0u) {
    r2s_error_note(R2S_ERROR_FRAME_TOO_LARGE, too_large_topic, 0xFFu, too_large);
  }
  r2s_error_flush();
  now = r2s_port_tick();
  if (session.state == CONNECTED &&
    (uint32_t)(now - session.last_host_tick) >= ms_to_ticks(R2S_LINK_TIMEOUT_MS))
  {
    enter_announcing(now);
  }
#ifdef R2S_WITH_PARAMS
  /* The retransmit timer runs before the heartbeat, so a due STATUS goes
   * out ahead of the periodic frame. */
  if (session.state == CONNECTED) {
    params_poll(now);
  }
#endif
#ifdef R2S_WITH_SERVICES
  /* The services timer runs on the same rule, after the parameters one,
   * so the two streams keep their own cadence. */
  if (session.state == CONNECTED) {
    r2s_services_poll(now);
  }
#endif
#ifdef R2S_WITH_ACTIONS
  /* The actions retransmit joins the same slot: a due response goes out
   * ahead of the periodic frame. */
  if (session.state == CONNECTED) {
    r2s_actions_poll(now);
  }
#endif
  /* The heartbeat stamp moves only when the budget holds the frame, so a
   * spent budget delays the beat instead of losing it. A flooding host
   * always sets heard first, so the announce repeat below never meets a
   * spent budget: the loop already stopped polling by then. */
  if (session.state == ANNOUNCING) {
    if (session.heard == 0u &&
      (uint32_t)(now - session.last_hello_tick) >= ms_to_ticks(HELLO_REPEAT_MS))
    {
      session.last_hello_tick = now;
      send_hello();
    }
  } else if ((uint32_t)(now - session.last_hb_tick) >= ms_to_ticks(R2S_HEARTBEAT_MS) &&
    r2s_tx_spin_used() < R2S_SPIN_MAX_TX)
  {
    session.last_hb_tick = now;
    send_heartbeat();
  }
  /* Publishes and logs outside the spin stand alone again. */
  r2s_tx_note_spin_end();
}

uint8_t r2s_connected(void)
{
  return session.state;
}

#ifdef R2S_TESTING
void r2s_session_test_reset(void)
{
  uint8_t i;

  session.state = ANNOUNCING;
  session.node_name = "";
  r2s_topics_test_reset();
  for (i = 0u; i < R2S_SESSION_MAX_TOPICS; i++) {
    session.status[i] = 0xFFu;
    session.rx_lost[i] = 0u;
  }
  /* The same per-handshake reset both transitions run; the lost count above
   * is since-boot state no handshake clears. */
  reset_link_state();
#ifdef R2S_WITH_PARAMS
  /* A test reset is a reboot with cleared RAM, so the injected
   * re-handshake keep stops here. The handshake keep above stands. */
  session.rx_rel_last = 0u;
  session.rx_rel_valid = 0u;
#endif
#ifdef R2S_WITH_ACTIONS
  r2s_actions_note_reset();
#endif
  session.tx_seq_ctrl = 0u;
  session.tx_seq_hb = 0u;
#ifdef R2S_WITH_TIME
  session.tx_seq_time = 0u;
#endif
  session.token = 0u;
  session.last_host_tick = 0u;
  session.last_hello_tick = 0u;
  session.last_hb_tick = 0u;
  session.last_nack_tick = 0u;
  session.heard = 0u;
}

void r2s_session_test_link_timeout(void)
{
  enter_announcing(r2s_port_tick());
}
#endif
