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
  TEST_ASSERT_EQUAL_UINT8(0, reset.index());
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
  TEST_ASSERT_EQUAL_UINT8(0, reset.index());
  TEST_ASSERT_EQUAL_UINT8(1, trigger.index());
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
  TEST_ASSERT_EQUAL_UINT8(0xFFu, late.index());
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
  TEST_ASSERT_EQUAL_UINT8(0, trigger.index());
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
