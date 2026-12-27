// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The ROS 2-named service API over the core services channel: the MCU
 * serves reset and calls trigger (both std_srvs Trigger), and the announce,
 * the request bytes and the answer are the ones the core speaks. The bundled
 * tables carry the wire form, so no handwritten fixture stands in for a
 * message. */
#include <stdio.h>
#include <string.h>

/* The fake port's header carries no C linkage guard, and this file is C++. */
extern "C" {
#include "fake_port.h"
}
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_services.h"
#include "r2s/r2s_session.h"
#include "r2s/runtime.hpp"
#include "r2s/service.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "unity.h"

static uint8_t s_wire[R2S_FRAMER_RX_CAPACITY + 1u];

/* The service hash the bundle pins for std_srvs/srv/Trigger: comparing
 * against the traits would re-derive a miscapture. */
static const uint8_t s_trigger_hash[8] = {0xeeu, 0xffu, 0x2cu, 0xd6u, 0xfau, 0x5au, 0xd9u,
  0xd2u};

static uint8_t s_reset_calls;
static uint8_t s_reset2_calls;

static void on_reset(
  const std_srvs::srv::Trigger::Request & req, std_srvs::srv::Trigger::Response & res)
{
  (void)req;
  s_reset_calls++;
  res.success = 1u;
  res.message[0] = 'o';
  res.message[1] = 'k';
  res.message[2] = '\0';
}

static uint8_t s_float_calls;

static void on_float(const std_msgs::msg::Float32 & msg)
{
  (void)msg;
  s_float_calls++;
}

/* Null dispatch ends for the seam refusal tests: they never run. */
static void service_null_request(
  void *server, uint8_t index, uint8_t req_id, const uint8_t *payload, uint16_t len)
{
  (void)server;
  (void)index;
  (void)req_id;
  (void)payload;
  (void)len;
}

static void service_null_flush(void *server)
{
  (void)server;
}

static void on_reset2(
  const std_srvs::srv::Trigger::Request & req, std_srvs::srv::Trigger::Response & res)
{
  (void)req;
  s_reset2_calls++;
  res.success = 1u;
  res.message[0] = 'o';
  res.message[1] = 'k';
  res.message[2] = '\0';
}

/* Drops the link instead of answering: the waiting client must see the
 * disconnect, not hang for an answer that never comes. */
static void on_reset_link_timeout(
  const std_srvs::srv::Trigger::Request & req, std_srvs::srv::Trigger::Response & res)
{
  (void)req;
  (void)res;
  s_reset_calls++;
  r2s_session_test_link_timeout();
}

/* Queues bytes one at a time, spinning after each, as a slow link
 * delivers. */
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
  uint16_t wire_len = r2s_test_frame(s_wire, topic_id, seq, payload, len);

  feed_slow(s_wire, wire_len);
}

/* Queues a host frame without spinning, so it waits until the sketch's own
 * spin serves it: a call's answer arrives while the call blocks. */
static void queue_host(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  uint16_t wire_len = r2s_test_frame(s_wire, topic_id, seq, payload, len);

  fake_port_queue_rx(s_wire, wire_len);
}

/* The host's handshake: a hello request, a status per topic and the ready
 * frame that connects the session. */
static void handshake(uint8_t count)
{
  const uint8_t hello_req[] = {0x01u, R2S_PROTOCOL_VERSION};
  const uint8_t ready[] = {0x06u, 0x01u, 0x00u, 0x00u, 0x00u};
  uint8_t seq = 0u;
  uint8_t i;

  feed_host(0u, seq++, hello_req, sizeof hello_req);
  for (i = 0u; i < count; i++) {
    uint8_t status[] = {0x05u, (uint8_t)(16u + i), 0x00u};

    feed_host(0u, seq++, status, sizeof status);
  }
  feed_host(0u, seq++, ready, sizeof ready);
}

/* The index-th captured frame against the wire form of its payload. */
static void assert_tx(
  uint16_t index, uint8_t topic_id, uint8_t seq, const uint8_t *payload,
  uint16_t payload_len)
{
  static uint8_t expected[R2S_FRAMER_RX_CAPACITY + 1u];
  char label[64];
  uint16_t encoded_len;
  const uint8_t *encoded;
  uint16_t expected_len = r2s_test_frame(expected, topic_id, seq, payload, payload_len);

  snprintf(label, sizeof label, "tx frame %u", index);
  encoded = fake_port_tx_frame(index, &encoded_len);
  TEST_ASSERT_NOT_NULL_MESSAGE(encoded, label);
  TEST_ASSERT_EQUAL_UINT16(expected_len - 1u, encoded_len);
  TEST_ASSERT_EQUAL_MEMORY(expected, encoded, expected_len - 1u);
}

/* covers: SVR-2 */
void test_service_server_registers_the_table_entry(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

  (void)battery;
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  TEST_ASSERT_TRUE(reset.ok());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_services_count());
  TEST_ASSERT_EQUAL_STRING("std_srvs/srv/Trigger", r2s_services_get(0)->type_name);
  TEST_ASSERT_EQUAL_STRING("reset", r2s_services_get(0)->service_name);
  TEST_ASSERT_EQUAL_UINT8(R2S_SVC_SERVER, r2s_services_get(0)->role);
  TEST_ASSERT_EQUAL_MEMORY(s_trigger_hash, r2s_services_get(0)->type_hash, 8u);
}

/* covers: SVR-2 */
void test_service_static_arrays_and_names_register(void)
{
  static const char node_name[] = "svc";
  static const char server_name[] = "reset";
  static const char * computed_name = "trigger";
  r2s::Node node(node_name);
  r2s::Service<std_srvs::srv::Trigger> reset(node, server_name, &on_reset);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, r2s::static_name(computed_name));

  TEST_ASSERT_FALSE(node.registration_error());
  TEST_ASSERT_TRUE(reset.ok());
  TEST_ASSERT_TRUE(trigger.ok());
  TEST_ASSERT_EQUAL_UINT8(2, r2s_services_count());
  TEST_ASSERT_EQUAL_STRING("reset", r2s_services_get(0)->service_name);
  TEST_ASSERT_EQUAL_STRING("trigger", r2s_services_get(1)->service_name);
}

/* covers: SVR-4, SVR-5, SVR-6 */
void test_service_server_answers_a_request_with_the_callback_response(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
}

static uint8_t s_setbool_calls;

static void on_setbool(
  const std_srvs::srv::SetBool::Request & req, std_srvs::srv::SetBool::Response & res)
{
  (void)req;
  s_setbool_calls++;
  if (s_setbool_calls == 1u) {
    res.success = 0u;
    res.message[0] = 'n';
    res.message[1] = 'o';
    res.message[2] = '\0';
  } else {
    res.success = 1u;
  }
}

/* covers: SVR-5, SVR-6 */
void test_service_server_second_answer_carries_an_empty_message(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool);
  /* REQUEST rel 0, req 9, index 0, SetBool data true. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x01u};
  /* REQUEST rel 1, req 10, index 0, SetBool data true. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x00u, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* RESPONSE rel 0, req 9, ok, success false and "no". */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x00u, 0x02u, 'n', 'o'};
  /* RESPONSE rel 1, req 10, ok, success true and an empty message. */
  const uint8_t response2[] = {0x05u, 0x01u, 0x0Au, 0x00u, 0x01u, 0x00u};

  (void)battery;
  s_setbool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
  /* The first answer leaves the reliable slot only once the host acks it,
   * so the second answer waits for this ack. */
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  feed_host(7u, 1u, request2, sizeof request2);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(2, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(2, 6u, 1u, ack1, sizeof ack1);
  assert_tx(3, 7u, 1u, response2, sizeof response2);
}

/* covers: SVR-4 */
void test_service_server_ignores_a_request_for_an_unknown_index(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 5: no entry answers it. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x05u};

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
  /* Refused without an ack, like an undecodable SET: nothing answers. */
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

void test_service_register_after_the_first_spin_is_refused(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);

  (void)battery;
  node.spin_some();
  r2s::Service<std_srvs::srv::Trigger> late(node, "late", &on_reset);
  TEST_ASSERT_FALSE(late.ok());
  TEST_ASSERT_TRUE(r2s::service::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_services_count());
}

/* covers: SVR-2 */
void test_service_client_registers_the_call_entry(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

  (void)battery;
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  TEST_ASSERT_TRUE(trigger.ok());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_services_count());
  TEST_ASSERT_EQUAL_STRING("std_srvs/srv/Trigger", r2s_services_get(0)->type_name);
  TEST_ASSERT_EQUAL_STRING("trigger", r2s_services_get(0)->service_name);
  TEST_ASSERT_EQUAL_UINT8(R2S_SVC_CLIENT, r2s_services_get(0)->role);
  TEST_ASSERT_EQUAL_MEMORY(s_trigger_hash, r2s_services_get(0)->type_hash, 8u);
}

/* covers: SVR-5, SVR-6 */
void test_service_client_call_returns_the_host_answer(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 0, index 0, empty Trigger request. */
  const uint8_t want[] = {0x04u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 0, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00u, 0x00u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  queue_host(6u, 0u, ack, sizeof ack);
  queue_host(7u, 0u, response, sizeof response);
  TEST_ASSERT_TRUE(trigger.call(req, res));
  TEST_ASSERT_EQUAL_UINT8(1u, res.success);
  TEST_ASSERT_EQUAL_STRING("ok", res.message);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, want, sizeof want);
  assert_tx(1, 6u, 0u, ack, sizeof ack);
}

/* covers: SVR-6 */
void test_service_client_call_reports_a_refused_status(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 0, busy: the server took nothing. */
  const uint8_t response[] = {0x05u, 0x00u, 0x00u, 0x03u};
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  queue_host(6u, 0u, ack, sizeof ack);
  queue_host(7u, 0u, response, sizeof response);
  TEST_ASSERT_FALSE(trigger.call(req, res));
}

/* covers: SVR-9 */
void test_service_server_answer_retries_while_the_stream_is_busy(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t want[] = {0x04u, 0x00u, 0x00u, 0x01u};
  /* RESPONSE rel 1, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x01u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  uint8_t req_id = 0xFFu;

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_service_call(1, NULL, 0u, &req_id));
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, want, sizeof want);
  assert_tx(1, 6u, 0u, ack, sizeof ack);
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 7u, 1u, response, sizeof response);
}

/* The pending answer is kept as its value, not as encoded bytes, so the
 * channel's one scratch buffer encodes it at flush time: a server whose
 * object holds no frame-sized array still answers. */
void test_service_server_holds_no_frame_sized_encode_buffer(void)
{
  TEST_ASSERT_TRUE_MESSAGE(
    sizeof(r2s::Service<std_srvs::srv::Trigger>) < (size_t)R2S_MAX_FRAME,
    "Service must not hold a per-instance R2S_MAX_FRAME array");
}

/* covers: SVR-5, SVR-6, SVR-9 */
void test_service_two_pending_answers_share_one_scratch_buffer(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> reset2(node, "reset2", &on_reset2);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request0[] = {0x04u, 0x00u, 0x09u, 0x00u};
  /* REQUEST rel 1, req 10, index 1, empty Trigger request. */
  const uint8_t request1[] = {0x04u, 0x01u, 0x0Au, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* The ack of the second REQUEST, rel 1. */
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* The client's own REQUEST, rel 0, req 0, index 2. */
  const uint8_t want[] = {0x04u, 0x00u, 0x00u, 0x02u};
  /* RESPONSE rel 1, req 9, ok, success true and "ok". */
  const uint8_t response0[] = {0x05u, 0x01u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* RESPONSE rel 2, req 10, ok, success true and "ok". */
  const uint8_t response1[] = {0x05u, 0x02u, 0x0Au, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  uint8_t req_id = 0xFFu;

  (void)battery;
  s_reset_calls = 0u;
  s_reset2_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* Wedge the stream with the client's own call, so both answers stay
   * pending past their dispatch and flush from the shared buffer later. */
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_service_call(2, NULL, 0u, &req_id));
  /* The core holds one untaken REQUEST, so a conforming peer feeds the
   * second only after the pump takes the first. */
  feed_host(7u, 0u, request0, sizeof request0);
  node.spin_some();
  feed_host(7u, 1u, request1, sizeof request1);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_reset2_calls);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, want, sizeof want);
  assert_tx(1, 6u, 0u, ack, sizeof ack);
  assert_tx(2, 6u, 1u, ack1, sizeof ack1);
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 7u, 1u, response0, sizeof response0);
  /* The second ack names the first answer's rel, freeing its slot. */
  feed_host(6u, 1u, ack1, sizeof ack1);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(5, fake_port_tx_frame_count());
  assert_tx(4, 7u, 2u, response1, sizeof response1);
}

/* covers: SVR-5, SVR-6 */
void test_service_client_call_serves_a_server_request_while_waiting(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* The ack of the queued RESPONSE, rel 1. */
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* RESPONSE rel 1, req 0, ok, success true and "ok": the server REQUEST
   * ahead of it already spent rel 0 of the host-to-MCU stream. */
  const uint8_t response[] = {0x05u, 0x01u, 0x00u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* The client's own REQUEST, rel 0, req 0, index 1. */
  const uint8_t want[] = {0x04u, 0x00u, 0x00u, 0x01u};
  /* The server's answer, rel 1, req 9, ok, success true and "ok". */
  const uint8_t answer[] = {0x05u, 0x01u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  s_reset_calls = 0u;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* The server REQUEST waits beside the ack and the RESPONSE the call
   * blocks for, so the nested pump serves it through the shared buffer. */
  queue_host(7u, 0u, request, sizeof request);
  queue_host(6u, 0u, ack, sizeof ack);
  queue_host(7u, 0u, response, sizeof response);
  TEST_ASSERT_TRUE(trigger.call(req, res));
  TEST_ASSERT_EQUAL_UINT8(1u, res.success);
  TEST_ASSERT_EQUAL_STRING("ok", res.message);
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  /* Four frames: the call's REQUEST, the ack of the queued server REQUEST,
   * the ack of the queued RESPONSE, and the server's answer. */
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, want, sizeof want);
  assert_tx(1, 6u, 0u, ack, sizeof ack);
  assert_tx(2, 6u, 1u, ack1, sizeof ack1);
  assert_tx(3, 7u, 1u, answer, sizeof answer);
}

/* covers: SVR-5, SVR-6 */
void test_service_client_call_skips_a_stale_response(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* The ack of the queued stale RESPONSE, rel 2. */
  const uint8_t ack2[] = {0x07u, 0x02u};
  /* RESPONSE rel 2, req 8, ok: stale, from a call that never ran. */
  const uint8_t stale[] = {0x05u, 0x02u, 0x08u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* RESPONSE rel 1, req 0, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x01u, 0x00u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* The client's own REQUEST, rel 0, req 0, index 1. */
  const uint8_t want[] = {0x04u, 0x00u, 0x00u, 0x01u};
  /* The server's answer, rel 1, req 9, ok, success true and "ok". */
  const uint8_t answer[] = {0x05u, 0x01u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  s_reset_calls = 0u;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* The stale RESPONSE waits ahead of the server REQUEST: the call takes
   * it first, sees another call's req id, and keeps waiting. */
  queue_host(7u, 0u, stale, sizeof stale);
  queue_host(7u, 0u, request, sizeof request);
  queue_host(6u, 0u, ack, sizeof ack);
  queue_host(7u, 0u, response, sizeof response);
  TEST_ASSERT_TRUE(trigger.call(req, res));
  TEST_ASSERT_EQUAL_UINT8(1u, res.success);
  TEST_ASSERT_EQUAL_STRING("ok", res.message);
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  /* Five frames: the call's REQUEST, the three acks, and the answer. */
  TEST_ASSERT_EQUAL_UINT16(5, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, want, sizeof want);
  assert_tx(1, 6u, 0u, ack2, sizeof ack2);
  assert_tx(2, 6u, 1u, ack, sizeof ack);
  assert_tx(3, 6u, 2u, ack1, sizeof ack1);
  assert_tx(4, 7u, 1u, answer, sizeof answer);
}

/* covers: SVR-6 */
void test_service_client_call_refuses_an_error_status(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* RESPONSE rel 0, req 0, bad payload: the host answers the call's own
   * request with an error status and no payload. */
  const uint8_t bad[] = {0x05u, 0x00u, 0x00u, 0x02u};
  /* The client's own REQUEST, rel 0, req 0, index 0. */
  const uint8_t want[] = {0x04u, 0x00u, 0x00u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  queue_host(7u, 0u, bad, sizeof bad);
  TEST_ASSERT_FALSE(trigger.call(req, res));
  /* Two frames: the call's REQUEST and the ack of the error RESPONSE. */
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, want, sizeof want);
  assert_tx(1, 6u, 0u, ack, sizeof ack);
}

/* covers: SVR-9 */
void test_service_client_call_refuses_while_disconnected(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;
  /* code 5, services, one occurrence, no field. */
  const uint8_t report[] = {0x05u, 0x07u, 0x01u, 0x00u, 0xFFu};

  (void)battery;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  fake_port_tx_clear();
  TEST_ASSERT_FALSE(trigger.call(req, res));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 5u, 0u, report, sizeof report);
}

static r2s::Client<std_srvs::srv::Trigger> *s_nested_client;
static uint8_t s_nested_calls;
static bool s_nested_result;

static void on_float_for_call(const std_msgs::msg::Float32 & msg)
{
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)msg;
  s_nested_calls++;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  s_nested_result = s_nested_client->call(req, res);
}

/* A blocking call from inside a callback refuses without sending: it would
 * spin on the frame being dispatched, redelivering it. The refusal is
 * reported, so the host sees why the client stayed silent. */
void test_service_client_call_from_a_callback_refuses_without_sending(void)
{
  r2s::Node node("svc");
  r2s::Subscription<std_msgs::msg::Float32> float_sub(node, "float", &on_float_for_call);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  std_msgs::msg::Float32 sent;
  static uint8_t payload[R2S_MAX_FRAME];
  r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
  uint8_t field = 0xFFu;
  /* code 6, services, one occurrence, client 0. */
  const uint8_t report[] = {0x06u, 0x07u, 0x01u, 0x00u, 0x00u};

  sent.data = 1.5f;
  s_nested_calls = 0u;
  s_nested_result = true;
  s_nested_client = &trigger;
  node.spin_some();
  handshake(1u);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_codec_encode(r2s::msg_traits<std_msgs::msg::Float32>::table(),
                                                     r2s::msg_traits<std_msgs::msg::Float32>::
    type_index(),
                                                     &sent, 0u, &sink, &field));
  fake_port_tx_clear();
  feed_host(16u, 0u, payload, sink.len);
  TEST_ASSERT_EQUAL_UINT8(1, s_nested_calls);
  TEST_ASSERT_FALSE(s_nested_result);
  /* The busy report waits out its once-per-second limit, so a second of
   * link time releases it on the next spin, ahead of the heartbeat the
   * same spin releases. */
  fake_port_advance(1000u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 5u, 0u, report, sizeof report);
}

static r2s::Client<std_srvs::srv::Trigger> *s_service_nested_client;
static uint8_t s_service_nested_calls;
static bool s_service_nested_result;

static void on_reset_calling(
  const std_srvs::srv::Trigger::Request & req, std_srvs::srv::Trigger::Response & res)
{
  std_srvs::srv::Trigger::Request call_req;
  std_srvs::srv::Trigger::Response call_res;

  (void)req;
  s_service_nested_calls++;
  memset(&call_req, 0, sizeof call_req);
  memset(&call_res, 0, sizeof call_res);
  s_service_nested_result = s_service_nested_client->call(call_req, call_res);
  res.success = 1u;
  res.message[0] = 'o';
  res.message[1] = 'k';
  res.message[2] = '\0';
}

/* A blocking call from inside a service callback refuses the same way:
 * the pump runs inside the node's spin, so waiting there never returns.
 * The server still answers, and the refusal is reported. */
void test_service_client_call_from_a_service_callback_refuses(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset_calling);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* code 6, services, one occurrence, client 1. */
  const uint8_t report[] = {0x06u, 0x07u, 0x01u, 0x00u, 0x01u};

  (void)battery;
  s_service_nested_calls = 0u;
  s_service_nested_result = true;
  s_service_nested_client = &trigger;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_service_nested_calls);
  TEST_ASSERT_FALSE(s_service_nested_result);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
  /* Ack the response before its retry timer fires, so the last spin
   * below releases only the busy report and the heartbeat. */
  queue_host(6u, 0u, ack, sizeof ack);
  /* The busy report waits out its once-per-second limit, so a second of
   * link time releases it on the next spin, ahead of the heartbeat the
   * same spin releases. */
  fake_port_advance(1000u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(2, 5u, 0u, report, sizeof report);
}

/* A spin from inside a static dispatch refuses as a whole: the core
 * depth the generated dispatch sets is visible to the runtime layer,
 * so the service pump does not take the queued request either. */
void test_service_spin_while_statically_dispatched_skips_the_pump(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  r2s_dispatch_enter();
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
  r2s_dispatch_exit();
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
}

/* A blocking call from inside a static dispatch refuses without sending:
 * only the core depth is set there, but in_dispatch() reads it through
 * the core flag, so the call refuses the same way as from a runtime
 * callback. The refusal is reported, so the host sees why the client
 * stayed silent. */
void test_service_client_call_while_statically_dispatched_refuses_without_sending(void)
{
  r2s::Node node("svc");
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;
  /* code 6, services, one occurrence, client 0. */
  const uint8_t report[] = {0x06u, 0x07u, 0x01u, 0x00u, 0x00u};

  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  r2s_dispatch_enter();
  TEST_ASSERT_FALSE(trigger.call(req, res));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  r2s_dispatch_exit();
  /* The busy report waits out its once-per-second limit, so a second of
   * link time releases it on the next spin, ahead of the heartbeat the
   * same spin releases. */
  fake_port_advance(1000u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 5u, 0u, report, sizeof report);
}

void test_service_destroyed_server_before_spin_ignores_its_request(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};

  (void)battery;
  {
    r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  }
  TEST_ASSERT_FALSE(r2s::service::registration_error());
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
}

void test_service_destroyed_server_leaves_its_sibling_answering(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t dead[] = {0x04u, 0x00u, 0x09u, 0x00u};
  /* REQUEST rel 0, req 9, index 1, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};

  (void)battery;
  {
    r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  }
  r2s::Service<std_srvs::srv::Trigger> alive(node, "alive", &on_reset2);
  TEST_ASSERT_FALSE(r2s::service::registration_error());
  s_reset_calls = 0u;
  s_reset2_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_reset2_calls);
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
  feed_host(7u, 1u, dead, sizeof dead);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_reset2_calls);
  /* The dead request answers nothing but its session ack: no second
   * response leaves for it. */
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(2, 6u, 1u, ack, sizeof ack);
}

void test_service_destroyed_server_after_spin_sets_the_error(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

  (void)battery;
  {
    r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);

    node.spin_some();
  }
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-6 */
void test_service_second_request_answers_busy_while_answer_pending(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  /* REQUEST rel 1, req 10, index 0, empty Trigger request. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* RESPONSE rel 0, req 10, busy: the first answer still waits. */
  const uint8_t busy[] = {0x05u, 0x00u, 0x0Au, 0x03u};
  /* RESPONSE rel 1, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x01u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* code 6, services, three occurrences, server 0. */
  const uint8_t report[] = {0x06u, 0x07u, 0x03u, 0x00u, 0x00u};

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* A tx_free that takes acks and busy answers but not a full answer
   * wedges the first answer while the second request arrives. The port
   * reports the same small space again after each frame it took. */
  fake_port_set_tx_free(12u);
  feed_host(7u, 0u, request, sizeof request);
  fake_port_set_tx_free(12u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  fake_port_set_tx_free(12u);
  feed_host(7u, 1u, request2, sizeof request2);
  fake_port_set_tx_free(12u);
  node.spin_some();
  /* The second request never reaches the callback: it answers busy while
   * the first answer stays pending. */
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(1, 6u, 1u, ack1, sizeof ack1);
  assert_tx(2, 7u, 0u, busy, sizeof busy);
  fake_port_set_tx_free(0xFFFFu);
  node.spin_some();
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 7u, 1u, response, sizeof response);
  feed_host(6u, 1u, ack1, sizeof ack1);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  /* The wedged flushes report once per second. */
  fake_port_tx_clear();
  fake_port_advance(1000u);
  node.spin_some();
  assert_tx(0, 5u, 0u, report, sizeof report);
}

/* covers: SVR-6 */
void test_service_wedged_link_keeps_the_first_answer_and_counts(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  /* REQUEST rel 1, req 10, index 0, empty Trigger request. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};
  /* code 6, services, five occurrences, server 0. */
  const uint8_t report[] = {0x06u, 0x07u, 0x05u, 0x00u, 0x00u};

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* A tx_free that takes nothing wedges acks and the busy answer too:
   * the second request stays unanswered, the first answer stays, and
   * the busy transmitter is counted. */
  fake_port_set_tx_free(2u);
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  feed_host(7u, 1u, request2, sizeof request2);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, response, sizeof response);
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  /* The wedged link reports once per second. */
  fake_port_tx_clear();
  fake_port_advance(1000u);
  node.spin_some();
  assert_tx(0, 5u, 0u, report, sizeof report);
}

/* covers: SVR-6 */
void test_service_second_setbool_request_answers_busy_while_answer_pending(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool);
  /* REQUEST rel 0, req 9, index 0, SetBool data true. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x01u};
  /* REQUEST rel 1, req 10, index 0, SetBool data true. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x00u, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* RESPONSE rel 0, req 10, busy: the first answer still waits. */
  const uint8_t busy[] = {0x05u, 0x00u, 0x0Au, 0x03u};
  /* RESPONSE rel 1, req 9, ok, success false and "no". */
  const uint8_t response[] = {0x05u, 0x01u, 0x09u, 0x00u, 0x00u, 0x02u, 'n', 'o'};

  (void)battery;
  s_setbool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* A tx_free that takes acks and busy answers but not a full answer
   * wedges the first answer while the second request arrives. */
  fake_port_set_tx_free(12u);
  feed_host(7u, 0u, request, sizeof request);
  fake_port_set_tx_free(12u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  fake_port_set_tx_free(12u);
  feed_host(7u, 1u, request2, sizeof request2);
  fake_port_set_tx_free(12u);
  node.spin_some();
  /* The second request never reaches the callback: it answers busy while
   * the first answer stays pending. */
  TEST_ASSERT_EQUAL_UINT8(1, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(1, 6u, 1u, ack1, sizeof ack1);
  assert_tx(2, 7u, 0u, busy, sizeof busy);
  fake_port_set_tx_free(0xFFFFu);
  node.spin_some();
  /* The host acks the busy answer, freeing the slot for the pending one. */
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(4, fake_port_tx_frame_count());
  assert_tx(3, 7u, 1u, response, sizeof response);
}

/* covers: SVR-6 */
void test_service_busy_answer_fails_silently_while_the_port_is_wedged(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool);
  /* REQUEST rel 0, req 9, index 0, SetBool data true. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x01u};
  /* REQUEST rel 1, req 10, index 0, SetBool data true. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x00u, 0x01u};
  /* RESPONSE rel 0, req 9, ok, success false and "no". */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x00u, 0x02u, 'n', 'o'};

  (void)battery;
  s_setbool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* No room for even an ack: the first answer cannot leave, and neither
   * can the busy answer for the request behind it. */
  fake_port_set_tx_free(0u);
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_setbool_calls);
  feed_host(7u, 1u, request2, sizeof request2);
  node.spin_some();
  /* The second request never reaches the callback: its busy answer finds
   * the same wedged port and is counted instead of sent. */
  TEST_ASSERT_EQUAL_UINT8(1, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
  node.spin_some();
  /* The freed port carries the pending first answer. */
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 7u, 0u, response, sizeof response);
}

/* covers: SVR-4, SVR-6 */
void test_service_decode_error_answers_bad_payload(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, with a trailing byte no empty Trigger
   * request carries: the payload breaks an encoding rule. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0xFFu};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, bad payload: the callback never runs. */
  const uint8_t bad_payload[] = {0x05u, 0x00u, 0x09u, 0x02u};

  (void)battery;
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, bad_payload, sizeof bad_payload);
}

/* covers: SVR-4, SVR-6 */
void test_service_setbool_decode_error_answers_bad_payload(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool);
  /* REQUEST rel 0, req 9, index 0, SetBool data true with a trailing byte:
   * the payload breaks an encoding rule. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x01u, 0xFFu};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, bad payload: the callback never runs. */
  const uint8_t bad_payload[] = {0x05u, 0x00u, 0x09u, 0x02u};

  (void)battery;
  s_setbool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, bad_payload, sizeof bad_payload);
}

/* covers: SVR-6 */
void test_service_pending_answers_drop_when_the_link_goes_down(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  /* REQUEST rel 1, req 10, index 1, SetBool data true. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x01u, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t ack1[] = {0x07u, 0x01u};

  (void)battery;
  s_reset_calls = 0u;
  s_setbool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* Wedge both answers, so each server holds a pending one. */
  fake_port_set_tx_free(12u);
  feed_host(7u, 0u, request, sizeof request);
  fake_port_set_tx_free(12u);
  node.spin_some();
  fake_port_set_tx_free(12u);
  feed_host(7u, 1u, request2, sizeof request2);
  fake_port_set_tx_free(12u);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_setbool_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 6u, 1u, ack1, sizeof ack1);
  /* The core resets under the pending answers: the flush finds no link
   * and drops both instead of sending them. */
  fake_port_tx_clear();
  fake_port_set_tx_free(0xFFFFu);
  r2s_test_reset();
  node.spin_some();
  TEST_ASSERT_FALSE(node.connected());
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

static void on_reset_overlong(
  const std_srvs::srv::Trigger::Request & req, std_srvs::srv::Trigger::Response & res)
{
  (void)req;
  res.success = 1u;
  (void)memcpy(res.message, "0123456789abcdefg", 17u);
}

static void on_setbool_overlong(
  const std_srvs::srv::SetBool::Request & req, std_srvs::srv::SetBool::Response & res)
{
  (void)req;
  res.success = 1u;
  (void)memcpy(res.message, "0123456789abcdefg", 17u);
}

/* covers: SVR-6 */
void test_service_overlong_response_answers_bad_payload(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset_overlong);
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool_overlong);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  /* REQUEST rel 1, req 10, index 1, SetBool data true. */
  const uint8_t request2[] = {0x04u, 0x01u, 0x0Au, 0x01u, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t ack1[] = {0x07u, 0x01u};
  /* RESPONSE rel 0, req 9, bad payload: seventeen characters against the
   * bound of sixteen never encode. */
  const uint8_t bad0[] = {0x05u, 0x00u, 0x09u, 0x02u};
  /* RESPONSE rel 1, req 10, bad payload. */
  const uint8_t bad1[] = {0x05u, 0x01u, 0x0Au, 0x02u};
  /* BOUND, channel 7, one occurrence, field server 0 and server 1. */
  const uint8_t report0[] = {0x01u, 0x07u, 0x01u, 0x00u, 0x00u};
  const uint8_t report1[] = {0x01u, 0x07u, 0x01u, 0x00u, 0x01u};

  (void)battery;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  /* The host acks the first bad answer, freeing the reliable slot for the
   * second one. */
  feed_host(6u, 0u, ack, sizeof ack);
  node.spin_some();
  feed_host(7u, 1u, request2, sizeof request2);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT16(6, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 5u, 0u, report0, sizeof report0);
  assert_tx(2, 7u, 0u, bad0, sizeof bad0);
  assert_tx(3, 6u, 1u, ack1, sizeof ack1);
  assert_tx(4, 5u, 1u, report1, sizeof report1);
  assert_tx(5, 7u, 1u, bad1, sizeof bad1);
}

/* covers: SVR-7 */
void test_service_client_call_returns_false_when_the_link_drops(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset_link_timeout);
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  s_reset_calls = 0u;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  /* The server REQUEST waits beside the call: the callback drops the
   * link instead of answering, so the call finds no answer and then
   * no link. */
  queue_host(7u, 0u, request, sizeof request);
  /* The call blocks until the server answers or the link drops, so the
   * server the scenario needs must run first: without it the test would
   * wait out a mutant instead of failing on it. */
  TEST_ASSERT_TRUE(reset.ok());
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  TEST_ASSERT_FALSE(trigger.call(req, res));
  TEST_ASSERT_FALSE(node.connected());
}

/* covers: SVR-7 */
void test_service_client_call_refuses_while_the_stream_is_busy(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  std_srvs::srv::Trigger::Request req;
  std_srvs::srv::Trigger::Response res;

  (void)battery;
  memset(&req, 0, sizeof req);
  memset(&res, 0, sizeof res);
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  fake_port_set_tx_free(0u);
  TEST_ASSERT_FALSE(trigger.call(req, res));
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  fake_port_set_tx_free(0xFFFFu);
}

/* covers: SVR-1 */
void test_service_register_setbool_after_the_first_spin_is_refused(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  r2s::Service<std_srvs::srv::SetBool> latch(node, "latch", &on_setbool);

  (void)battery;
  node.spin_some();
  TEST_ASSERT_FALSE(r2s::service::registration_error());
  {
    r2s::Service<std_srvs::srv::SetBool> late(node, "late", &on_setbool);

    TEST_ASSERT_FALSE(late.ok());
  }
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_full_table_refuses_one_more(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Service<std_srvs::srv::Trigger> s0(node, "s00", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s1(node, "s01", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s2(node, "s02", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s3(node, "s03", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s4(node, "s04", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s5(node, "s05", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s6(node, "s06", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> s7(node, "s07", &on_reset);

  (void)battery;
  TEST_ASSERT_FALSE(r2s::service::registration_error());
  TEST_ASSERT_EQUAL_UINT8(R2S_SERVICE_MAX_COUNT, r2s_services_count());
  {
    r2s::Service<std_srvs::srv::Trigger> overflow(node, "overflow", &on_reset);

    TEST_ASSERT_FALSE(overflow.ok());
  }
  /* The open table refuses a client too while still full. */
  {
    r2s::Client<std_srvs::srv::Trigger> overflow_client(node, "overflow_client");

    TEST_ASSERT_FALSE(overflow_client.ok());
  }
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_register_with_a_null_name_is_refused(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

  (void)battery;
  /* The escape hatch carries the null past the deleted plain-pointer
   * overload, so the refusal still happens at run time. */
  r2s::Service<std_srvs::srv::Trigger> nameless(node, r2s::static_name(NULL), &on_reset);

  TEST_ASSERT_FALSE(nameless.ok());
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_register_with_an_oversize_name_is_refused(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");
  static char long_name[R2S_MAX_FRAME];

  (void)battery;
  (void)memset(long_name, 's', sizeof long_name - 1u);
  long_name[sizeof long_name - 1u] = '\0';
  r2s::Service<std_srvs::srv::Trigger> oversize(node, long_name, &on_reset);

  TEST_ASSERT_FALSE(oversize.ok());
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_register_with_a_null_field_is_refused(void)
{
  static uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  static uint8_t record;
  const uint8_t *const type_hash = hash;

  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, NULL, "test", type_hash, &record,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", NULL, type_hash, &record,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", NULL, &record, &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, NULL,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, &record, NULL,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, &record,
    &service_null_request,
      NULL));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_client(NULL, NULL, "test", type_hash));
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_client(NULL, "svc", NULL, type_hash));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s::service::detail::register_client(NULL, "svc", "test", NULL));
  r2s::service::detail::unregister_server(0xFFu);
  TEST_ASSERT_TRUE(r2s::service::registration_error());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
}

/* covers: SVR-2 */
void test_service_client_after_the_first_spin_is_refused(void)
{
  r2s::Node node("svc");

  node.spin_some();
  {
    r2s::Client<std_srvs::srv::Trigger> late(node, "late");

    TEST_ASSERT_FALSE(late.ok());
  }
  TEST_ASSERT_TRUE(r2s::service::registration_error());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
}

void test_service_node_reports_a_service_refusal(void)
{
  r2s::Node node("svc");
  r2s::Publisher<std_msgs::msg::Float32> battery_pub(node, "battery");

  node.spin_some();
  TEST_ASSERT_FALSE(node.registration_error());
  {
    r2s::Service<std_srvs::srv::Trigger> late(node, "late", &on_reset);

    TEST_ASSERT_FALSE(late.ok());
  }
  /* The topics registered cleanly, so only the service refusal shows, and
   * the node carries it while the topic flag stays clear. */
  TEST_ASSERT_TRUE(node.registration_error());
  TEST_ASSERT_FALSE(r2s::detail::registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_topic_count());
}

void test_service_second_node_service_is_refused(void)
{
  r2s::Node node("svc");
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Node other("other");
  r2s::Service<std_srvs::srv::Trigger> late(other, "late", &on_reset);

  TEST_ASSERT_TRUE(reset.ok());
  TEST_ASSERT_FALSE(late.ok());
  TEST_ASSERT_TRUE(other.registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_services_count());
}

void test_service_second_node_client_is_refused(void)
{
  r2s::Node node("svc");
  r2s::Client<std_srvs::srv::Trigger> trigger(node, "trigger");
  r2s::Node other("other");
  r2s::Client<std_srvs::srv::Trigger> late(other, "late");

  TEST_ASSERT_TRUE(trigger.ok());
  TEST_ASSERT_FALSE(late.ok());
  TEST_ASSERT_TRUE(other.registration_error());
  TEST_ASSERT_EQUAL_UINT8(1, r2s_services_count());
}

/* covers: SVR-2 */
void test_service_refused_float_leaves_no_registration(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;

  battery.data = 1.5f;
  node.spin_some();
  handshake(1u);
  {
    r2s::Publisher<std_msgs::msg::Float32> late_pub(node, "late_pub");

    TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_REGISTERED, late_pub.publish(battery));
  }
  {
    r2s::Subscription<std_msgs::msg::Float32> late_sub(node, "late_sub", &on_float);
  }
  TEST_ASSERT_TRUE(node.registration_error());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_topic_count());
}

/* covers: ENC-18, DSC-36 */
void test_service_float_subscription_refuses_trailing_bytes(void)
{
  r2s::Node node("svc");
  r2s::Subscription<std_msgs::msg::Float32> float_sub(node, "float", &on_float);
  std_msgs::msg::Float32 sent;
  static uint8_t payload[R2S_MAX_FRAME];
  r2s_codec_out_t sink = {payload, (uint16_t)sizeof payload, 0u, 0u};
  uint8_t field = 0xFFu;
  uint16_t len;
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;

  sent.data = 1.5f;
  s_float_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_codec_encode(r2s::msg_traits<std_msgs::msg::Float32>::table(),
                                                     r2s::msg_traits<std_msgs::msg::Float32>::
    type_index(),
                                                     &sent, 0u, &sink, &field));
  len = sink.len;
  feed_host(16u, 0u, payload, len);
  TEST_ASSERT_EQUAL_UINT8(1, s_float_calls);
  /* A trailing byte past the Float32 breaks an encoding rule. */
  payload[len] = 0x00u;
  feed_host(16u, 1u, payload, (uint16_t)(len + 1u));
  TEST_ASSERT_EQUAL_UINT8(1, s_float_calls);
  TEST_ASSERT_EQUAL_UINT16(drops_before + 1u, r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: SVR-2 */
void test_service_client_with_an_oversize_name_is_refused(void)
{
  r2s::Node node("svc");
  static char long_name[R2S_MAX_FRAME];

  (void)memset(long_name, 's', sizeof long_name - 1u);
  long_name[sizeof long_name - 1u] = '\0';
  {
    r2s::Client<std_srvs::srv::Trigger> oversize(node, long_name);

    TEST_ASSERT_FALSE(oversize.ok());
  }
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* The C++ registry beside the core table: the full-table tests read the
 * first record to prove a refused registration wrote nothing past it. */
extern "C" void *r2s_service_servers[];

/* covers: SVR-2 */
void test_service_server_null_arguments_leave_no_registration(void)
{
  static uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  static uint8_t record;
  const uint8_t *const type_hash = hash;

  /* Each single null refuses on its own clause, and none of them admits
   * a half-registered server into the table. */
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, NULL, "test", type_hash, &record,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", NULL, type_hash, &record,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", NULL, &record, &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, NULL,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, &record, NULL,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, &record,
    &service_null_request,
      NULL));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_client_null_arguments_leave_no_registration(void)
{
  static uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  const uint8_t *const type_hash = hash;

  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_client(NULL, NULL, "test", type_hash));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_client(NULL, "svc", NULL, type_hash));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s::service::detail::register_client(NULL, "svc", "test", NULL));
  TEST_ASSERT_EQUAL_UINT8(0, r2s_services_count());
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_first_server_takes_index_zero(void)
{
  static uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  static uint8_t record;
  const uint8_t *const type_hash = hash;

  TEST_ASSERT_EQUAL_UINT8(0u,
    r2s::service::detail::register_server(NULL, "svc", "test", type_hash, &record,
    &service_null_request,
      &service_null_flush));
  TEST_ASSERT_EQUAL_UINT8(1, r2s_services_count());
  TEST_ASSERT_FALSE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_full_server_table_leaves_the_records_alone(void)
{
  static uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  static uint8_t record;
  static char name[8][8];
  const uint8_t *const type_hash = hash;
  void *first = NULL;
  uint8_t i;

  for (i = 0u; i < R2S_SERVICE_MAX_COUNT; i++) {
    (void)snprintf(name[i], sizeof name[i], "s%u", i);
    TEST_ASSERT_EQUAL_UINT8(i,
      r2s::service::detail::register_server(NULL, name[i], "test", type_hash, &record,
      &service_null_request,
        &service_null_flush));
  }
  first = r2s_service_servers[0];
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_server(NULL, "overflow", "test", type_hash, &record,
    &service_null_request,
      &service_null_flush));
  /* The refusal binds nothing past the table: the first record still names
   * the server it registered. */
  TEST_ASSERT_EQUAL_PTR(first, r2s_service_servers[0]);
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_full_client_table_leaves_the_records_alone(void)
{
  static uint8_t hash[8] = {0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u};
  static char name[8][8];
  const uint8_t *const type_hash = hash;
  void *first = NULL;
  uint8_t i;

  for (i = 0u; i < R2S_SERVICE_MAX_COUNT; i++) {
    (void)snprintf(name[i], sizeof name[i], "c%u", i);
    TEST_ASSERT_EQUAL_UINT8(i,
      r2s::service::detail::register_client(NULL, name[i], "test", type_hash));
  }
  /* A client fills the shared table too, so the refused ninth must leave
   * the first server record alone the same way. */
  first = r2s_service_servers[0];
  TEST_ASSERT_EQUAL_UINT8(0xFFu,
    r2s::service::detail::register_client(NULL, "overflow", "test", type_hash));
  TEST_ASSERT_EQUAL_PTR(first, r2s_service_servers[0]);
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-2 */
void test_service_unregister_at_the_count_is_ignored(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);

  (void)battery;
  TEST_ASSERT_TRUE(reset.ok());
  node.spin_some();
  TEST_ASSERT_FALSE(r2s::service::registration_error());
  /* The count is past every live index, so clearing it must change
   * nothing and set no error. */
  r2s::service::detail::unregister_server(r2s_services_count());
  TEST_ASSERT_FALSE(r2s::service::registration_error());
}

/* covers: SVR-5, SVR-6 */
void test_service_server_answers_one_request_with_its_response(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};

  (void)battery;
  TEST_ASSERT_TRUE(reset.ok());
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_reset_calls);
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
}

/* covers: SVR-5, SVR-6 */
void test_service_request_reaches_only_its_own_server(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  r2s::Service<std_srvs::srv::Trigger> alive(node, "alive", &on_reset2);
  /* REQUEST rel 0, req 9, index 1, empty Trigger request. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x01u};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and "ok". */
  const uint8_t response[] = {0x05u, 0x00, 0x09u, 0x00u, 0x01u, 0x02u, 'o', 'k'};

  (void)battery;
  TEST_ASSERT_TRUE(reset.ok());
  TEST_ASSERT_TRUE(alive.ok());
  s_reset_calls = 0u;
  s_reset2_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  /* Only the addressed server runs: the sibling never sees the call. */
  TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_reset2_calls);
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
}

/* covers: SVR-2 */
void test_service_destroyed_server_after_spin_reports_the_error(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;

  (void)battery;
  {
    r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);

    node.spin_some();
  }
  TEST_ASSERT_TRUE(r2s::service::registration_error());
}

/* covers: SVR-6 */
void test_service_decode_error_counts_the_refused_frame(void)
{
  r2s::Node node("svc");
  std_msgs::msg::Float32 battery;
  r2s::Service<std_srvs::srv::Trigger> reset(node, "reset", &on_reset);
  /* REQUEST rel 0, req 9, index 0, with a trailing byte no empty Trigger
   * request carries: the payload breaks an encoding rule. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0xFFu};

  (void)battery;
  TEST_ASSERT_TRUE(reset.ok());
  s_reset_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  {
    /* The intake already counted the frame it stored, so the dispatch
     * adds exactly one more for the broken payload. */
    const uint16_t fed_drops = r2s_framer_counters()->dropped_frames;

    node.spin_some();
    TEST_ASSERT_EQUAL_UINT8(0, s_reset_calls);
    TEST_ASSERT_EQUAL_UINT16(fed_drops + 1u, r2s_framer_counters()->dropped_frames);
  }
}

/* A service whose request carries a bounded string, the shape the bundled
 * fixed-size requests cannot reach. */
struct Say
{
  using Request = std_msgs::msg::String;
  using Response = std_srvs::srv::Trigger::Response;

  static const char * service_name()
  {
    return "test_msgs/srv/Say";
  }
  static const uint8_t * type_hash()
  {
    return s_trigger_hash;
  }
};

namespace r2s
{
template<>
struct srv_traits<std_msgs::msg::String>
{
  static constexpr uint16_t max_payload()
  {
    return msg_traits<std_msgs::msg::String>::max_payload();
  }
};
} // namespace r2s

static std_msgs::msg::String s_say_seen;
static uint8_t s_say_calls;

static void on_say(const std_msgs::msg::String & req, std_srvs::srv::Trigger::Response & res)
{
  s_say_seen = req;
  s_say_calls++;
  res.success = 1u;
}

/* covers: SVR-6, ERR-2 */
void test_service_request_over_its_bound_is_refused_and_reported(void)
{
  r2s::Node node("svc");
  r2s::Service<Say> say(node, "say", &on_say);
  /* REQUEST rel 0, req 9, index 0: 17 characters against a bound of 16. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x11u,
    'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n', 'o', 'p', 'q'};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, bad payload: the callback never runs. */
  const uint8_t bad_payload[] = {0x05u, 0x00u, 0x09u, 0x02u};
  /* Bound error on the services channel, one occurrence, service index 0. */
  const uint8_t report[] = {0x01u, 7u, 0x01u, 0x00u, 0x00u};
  uint16_t drops_before;

  TEST_ASSERT_TRUE(say.ok());
  s_say_calls = 0u;
  node.spin_some();
  handshake(0u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  drops_before = r2s_framer_counters()->dropped_frames;
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(0, s_say_calls);
  TEST_ASSERT_EQUAL_UINT16(drops_before + 1u, r2s_framer_counters()->dropped_frames);
  /* The report leaves at once, ahead of the staged answer. */
  TEST_ASSERT_EQUAL_UINT16(3, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 5u, 0u, report, sizeof report);
  assert_tx(2, 7u, 0u, bad_payload, sizeof bad_payload);
}

/* covers: SVR-6 */
void test_service_request_at_its_bound_is_answered(void)
{
  r2s::Node node("svc");
  r2s::Service<Say> say(node, "say", &on_say);
  /* REQUEST rel 0, req 9, index 0: exactly the 16 characters allowed. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x10u,
    'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n', 'o', 'p'};
  const uint8_t ack[] = {0x07u, 0x00u};
  /* RESPONSE rel 0, req 9, ok, success true and an empty message. */
  const uint8_t response[] = {0x05u, 0x00u, 0x09u, 0x00u, 0x01u, 0x00u};

  s_say_calls = 0u;
  node.spin_some();
  handshake(0u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  TEST_ASSERT_EQUAL_UINT8(1, s_say_calls);
  TEST_ASSERT_EQUAL_STRING("abcdefghijklmnop", s_say_seen.data);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, response, sizeof response);
}

/* covers: SVR-6 */
void test_service_string_request_with_trailing_bytes_reports_no_bound(void)
{
  r2s::Node node("svc");
  r2s::Service<Say> say(node, "say", &on_say);
  /* REQUEST rel 0, req 9, index 0: "hi" and one byte past its end. */
  const uint8_t request[] = {0x04u, 0x00u, 0x09u, 0x00u, 0x02u, 'h', 'i', 0xFFu};
  const uint8_t ack[] = {0x07u, 0x00u};
  const uint8_t bad_payload[] = {0x05u, 0x00u, 0x09u, 0x02u};

  s_say_calls = 0u;
  node.spin_some();
  handshake(0u);
  fake_port_tx_clear();
  feed_host(7u, 0u, request, sizeof request);
  node.spin_some();
  /* A broken encoding is no bound violation: it is refused unreported. */
  TEST_ASSERT_EQUAL_UINT8(0, s_say_calls);
  TEST_ASSERT_EQUAL_UINT16(2, fake_port_tx_frame_count());
  assert_tx(0, 6u, 0u, ack, sizeof ack);
  assert_tx(1, 7u, 0u, bad_payload, sizeof bad_payload);
}
