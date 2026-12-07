// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The services channel across a re-handshake: the ack seq restarts with the
 * handshake in every build with the services channel. */
#include <stdio.h>
#include <string.h>

#include "bytes.h"
#include "fake_port.h"
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_services.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "unity.h"

/* One frame at the encoded limit, plus its delimiter. */
#define WIRE_MAX (R2S_FRAMER_RX_CAPACITY + 1u)

static uint8_t wire[WIRE_MAX];

static const r2s_topic_t one_topic[] = {
  {0x10u, 0x00u, {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u}, "std_msgs/msg/Float32",
    "float"},
};

/* The announced table: a served reset and a called trigger. */
static r2s_service_t table[] = {
  {"std_srvs/srv/Trigger",
    "reset",
    R2S_SVC_SERVER,
    {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u, 0x08u}},
  {"std_srvs/srv/Trigger",
    "trigger",
    R2S_SVC_CLIENT,
    {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u}},
};

static void configure(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_session_configure("node", one_topic, 1));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_services_configure(table, 2));
  TEST_ASSERT_EQUAL_UINT8(2, r2s_services_count());
  r2s_init();
}

/* Queues bytes one at a time, spinning after each, as a slow link delivers
 * them. */
static void feed_slow(const uint8_t *data, uint16_t len)
{
  for (uint16_t i = 0u; i < len; i++) {
    fake_port_queue_rx(&data[i], 1);
    r2s_spin_some();
  }
}

/* Builds a host frame and feeds it byte by byte. */
static void feed_host(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  uint16_t wire_len = r2s_test_frame(wire, topic_id, seq, payload, len);

  feed_slow(wire, wire_len);
}

/* Checks the index-th captured frame against the wire form of its topic, seq
 * and payload, the same comparison the frames conformance test makes. */
static void assert_tx(
  uint16_t index, uint8_t topic_id, uint8_t seq, const uint8_t *payload,
  uint16_t payload_len)
{
  static uint8_t expected[WIRE_MAX];
  char label[64];
  uint16_t encoded_len;
  const uint8_t *encoded;
  uint16_t expected_len = r2s_test_frame(expected, topic_id, seq, payload, payload_len);

  snprintf(label, sizeof label, "tx frame %u", index);
  encoded = fake_port_tx_frame(index, &encoded_len);
  TEST_ASSERT_NOT_NULL_MESSAGE(encoded, label);
  /* The captured frame stops at its delimiter, which the built wire keeps. */
  R2S_ASSERT_BYTES(expected, (uint16_t)(expected_len - 1u), encoded, encoded_len, label);
}

/* Moves to CONNECTED the way the handshake does: READY with a nonzero
 * token, answered in ANNOUNCING. */
static void connect(void)
{
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};

  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
}

/* Takes the waiting server request, freeing the slot for the next one. */
static void take_request(uint8_t want_index, uint8_t want_req)
{
  uint8_t index = 0xFFu;
  uint8_t req_id = 0xFFu;
  uint8_t payload[8];
  uint16_t len = 0xFFFFu;

  TEST_ASSERT_EQUAL_INT8(R2S_OK,
    r2s_service_take_request(&index, &req_id, payload, sizeof payload, &len));
  TEST_ASSERT_EQUAL_UINT8(want_index, index);
  TEST_ASSERT_EQUAL_UINT8(want_req, req_id);
  TEST_ASSERT_EQUAL_UINT16(0, len);
}

/* covers: SES-11, REL-5, REL-1, REL-4 */
void test_services_rehandshake_restarts_the_ack_seq_on_hello_req(void)
{
  /* REQUEST rel 0, req 7, index 0, empty Trigger request. */
  const uint8_t first[] = {0x04u, 0x00u, 0x07u, 0x00u};
  /* REQUEST rel 1, req 8, index 0. */
  const uint8_t second[] = {0x04u, 0x01u, 0x08u, 0x00u};
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t ready[] = {0x06u, 0x02u, 0x00u, 0x00u, 0x00u};
  /* REQUEST rel 0, req 9, index 0: the host restarts its rel stream too. */
  const uint8_t third[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack_first[] = {0x07u, 0x00u};
  const uint8_t ack_second[] = {0x07u, 0x01u};

  configure();
  connect();
  fake_port_tx_clear();
  feed_host(7, 0, first, sizeof first);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, ack_first, sizeof ack_first);
  take_request(0, 7);
  feed_host(7, 1, second, sizeof second);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 6, 1, ack_second, sizeof ack_second);
  take_request(0, 8);
  /* A HELLO_REQ re-announces; the READY after it reconnects. */
  feed_host(0, 0, hello_req, sizeof hello_req);
  feed_host(0, 1, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_tx_clear();
  feed_host(7, 0, third, sizeof third);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  /* The ack seq restarts with the handshake. */
  assert_tx(0, 6, 0, ack_first, sizeof ack_first);
  take_request(0, 9);
}

/* covers: SES-7, SES-8, SES-11, REL-5, REL-1, REL-4 */
void test_services_rehandshake_restarts_the_ack_seq_on_link_timeout(void)
{
  const uint8_t first[] = {0x04u, 0x00u, 0x07u, 0x00u};
  const uint8_t second[] = {0x04u, 0x01u, 0x08u, 0x00u};
  const uint8_t ready[] = {0x06u, 0x02u, 0x00u, 0x00u, 0x00u};
  const uint8_t third[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack_first[] = {0x07u, 0x00u};
  const uint8_t ack_second[] = {0x07u, 0x01u};

  configure();
  connect();
  fake_port_tx_clear();
  feed_host(7, 0, first, sizeof first);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 6, 0, ack_first, sizeof ack_first);
  take_request(0, 7);
  feed_host(7, 1, second, sizeof second);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(1, 6, 1, ack_second, sizeof ack_second);
  take_request(0, 8);
  /* The link times out and the session returns to ANNOUNCING; nothing goes
   * out while no host frame arrives. */
  fake_port_advance(2000);
  r2s_spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, r2s_connected());
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  feed_host(0, 0, ready, sizeof ready);
  TEST_ASSERT_EQUAL_UINT8(1, r2s_connected());
  fake_port_tx_clear();
  feed_host(7, 0, third, sizeof third);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  /* The ack seq restarts with the handshake. */
  assert_tx(0, 6, 0, ack_first, sizeof ack_first);
  take_request(0, 9);
}
