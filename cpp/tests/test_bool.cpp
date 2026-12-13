// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The runtime dispatch of the Bool instantiation: the handwritten fixture
 * owns this translation unit's message types, and its C structs collide
 * with the bundled C structs the generated Bool header needs, so the
 * Bool tests stay apart the way the time tests do. */
#include <stdint.h>
#include <string.h>

/* The fake port's header carries no C linkage guard, and this file is C++. */
extern "C" {
#include "fake_port.h"
}
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/runtime.hpp"
#include "unity.h"

#include <std_msgs/msg/bool.hpp>

/* The id the first declared topic takes; the ids run from 16 in
 * construction order (FRM-3). */
#define FIRST_TOPIC_ID 16u

static std_msgs::msg::Bool s_got_bool;
static uint8_t s_got_bool_calls;

static void on_bool(const std_msgs::msg::Bool & msg)
{
  s_got_bool = msg;
  s_got_bool_calls++;
}

/* Queues bytes one at a time, spinning after each, as a slow link
 * delivers. */
static void feed_host(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  static uint8_t wire[R2S_FRAMER_RX_CAPACITY + 1u];
  uint16_t wire_len = r2s_test_frame(wire, topic_id, seq, payload, len);
  uint16_t i;

  for (i = 0u; i < wire_len; i++) {
    fake_port_queue_rx(&wire[i], 1);
    r2s_spin_some();
  }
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

/* covers: DIS-1, DIS-2 */
void test_bool_subscription_receives_its_frame(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<std_msgs::msg::Bool> toggle_sub(node, "toggle", on_bool);
  /* One true byte on the wire. */
  const uint8_t payload[] = {0x01u};

  s_got_bool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(FIRST_TOPIC_ID, 0u, payload, sizeof payload);
  TEST_ASSERT_EQUAL_UINT8(1, s_got_bool_calls);
  TEST_ASSERT_EQUAL_UINT8(1, s_got_bool.data);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: DIS-3 */
void test_bool_dispatch_refuses_a_frame_with_trailing_bytes(void)
{
  r2s::Node node("base_controller");
  r2s::Subscription<std_msgs::msg::Bool> toggle_sub(node, "toggle", on_bool);
  const uint16_t drops_before = r2s_framer_counters()->dropped_frames;
  /* A trailing byte past the Bool breaks the encoding rule, so the frame
   * is refused with no report and no callback. */
  const uint8_t bad[] = {0x01u, 0x00u};

  s_got_bool_calls = 0u;
  node.spin_some();
  handshake(1u);
  fake_port_tx_clear();
  feed_host(FIRST_TOPIC_ID, 0u, bad, sizeof bad);
  TEST_ASSERT_EQUAL_UINT8(0, s_got_bool_calls);
  TEST_ASSERT_EQUAL_UINT16(drops_before + 1u, r2s_framer_counters()->dropped_frames);
  TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
}

/* covers: REL-7, TOP-6 */
void test_bool_publish_on_a_refused_topic_is_rejected(void)
{
  r2s::Node node("base_controller");
  std_msgs::msg::Bool toggle = {1u};

  node.spin_some();
  fake_port_tx_clear();
  {
    r2s::Publisher<std_msgs::msg::Bool> late_toggle(node, "late_toggle");

    TEST_ASSERT_EQUAL_INT8(R2S_ERR_TOPIC_REJECTED, late_toggle.publish(toggle));
    TEST_ASSERT_EQUAL_UINT16(0, fake_port_tx_frame_count());
  }
  TEST_ASSERT_TRUE(r2s::detail::registration_error());
}

/* covers: DIS-2 */
void test_bool_destroyed_refused_subscription_leaves_no_error(void)
{
  r2s::Node node("base_controller");

  node.spin_some();
  {
    r2s::Subscription<std_msgs::msg::Bool> late_bool(node, "late_bool", on_bool);
  }
  TEST_ASSERT_TRUE(r2s::detail::registration_error());
  TEST_ASSERT_EQUAL_UINT8(0, r2s_topic_count());
}
