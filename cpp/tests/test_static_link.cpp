// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The static sketch beside the runtime object: the Arduino library compiles
 * runtime.cpp beside every sketch, so this translation unit links it the
 * same way. The CMake build compiles this file once at -O0 and once at
 * -Og, the levels where the compiler leaves the static inline members for
 * the linker to resolve. Spinning the node must bind the static list, not
 * the runtime's empty table. */
#include <float.h>
#include <stdio.h>
#include <string.h>

/* The fake port's header carries no C linkage guard, and this file is C++. */
extern "C" {
#include "fake_port.h"
}
#include "frames.h"
#include "r2s/r2s.h"
#include "r2s/r2s_codec.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_topics.h"
#include "r2s/r2s_varint.h"
#include "unity.h"

#define R2S_TOPICS(X) \
  X(Publisher, std_msgs::msg::Float32, battery_pub, "battery")
#include "ros2serial.h"

/* The port a node begins: the stub stands in for the Arduino stream, so
 * the host build proves the call a sketch makes. */
class StubPort
{
public:
  void begin(unsigned long baud)
  {
    m_baud = baud;
    m_begun = true;
  }
  unsigned long m_baud = 0UL;
  bool m_begun = false;
};

/* Boots a node the way a sketch does: begin the port, then run the first
 * spin, which binds the static topic table. */
static void begin_link()
{
  static StubPort port;

  r2s::Node node("link_probe");

  node.begin(port, 115200UL);
  node.spin_some();
}

/* Builds the HELLO payload the configuration announces, the shape the
 * session sends with the build's own limits, tick rate and features. */
static uint16_t hello_payload(uint8_t *out, uint32_t token, uint8_t topic_count)
{
  const char *name = "link_probe";
  size_t name_len = strlen(name);
  uint8_t varint[R2S_VARINT_MAX_BYTES];
  uint8_t varint_len = r2s_varint_encode((uint16_t)name_len, varint);
  uint8_t features = 0u;
  uint16_t len;

#if DBL_MANT_DIG == FLT_MANT_DIG
  features |= 0x10u;
#endif
#ifdef R2S_WITH_TIME
  features |= 0x01u;
#endif
#ifdef R2S_WITH_LOG
  features |= 0x02u;
#endif
#ifdef R2S_WITH_PARAMS
  features |= 0x0Cu;
#endif
#ifdef R2S_WITH_SERVICES
  features |= 0x48u;
#endif
#ifdef R2S_WITH_ACTIONS
  features |= 0x88u;
#endif

  out[0] = 0x02u;
  out[1] = R2S_PROTOCOL_VERSION;
  out[2] = 0x00u;
  out[3] = (uint8_t)(token & 0xFFu);
  out[4] = (uint8_t)((token >> 8u) & 0xFFu);
  out[5] = (uint8_t)((token >> 16u) & 0xFFu);
  out[6] = (uint8_t)((token >> 24u) & 0xFFu);
  out[7] = (uint8_t)(R2S_MAX_FRAME & 0xFFu);
  out[8] = (uint8_t)((R2S_MAX_FRAME >> 8u) & 0xFFu);
  out[9] = (uint8_t)(R2S_FRAMER_RX_CAPACITY & 0xFFu);
  out[10] = (uint8_t)((R2S_FRAMER_RX_CAPACITY >> 8u) & 0xFFu);
  out[11] = (uint8_t)(R2S_TICK_HZ & 0xFFu);
  out[12] = (uint8_t)((R2S_TICK_HZ >> 8u) & 0xFFu);
  out[13] = (uint8_t)((R2S_TICK_HZ >> 16u) & 0xFFu);
  out[14] = (uint8_t)((R2S_TICK_HZ >> 24u) & 0xFFu);
  out[15] = features;
  out[16] = topic_count;
  out[17] = 0u;
  out[18] = 0u;
  out[19] = 0u;
  memcpy(out + 20u, varint, varint_len);
  memcpy(out + 20u + varint_len, name, name_len);
  len = (uint16_t)(20u + varint_len + name_len);
  return len;
}

/* Checks the index-th captured frame against the wire form of its payload. */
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
  TEST_ASSERT_NOT_NULL_MESSAGE(encoded = fake_port_tx_frame(index, &encoded_len), label);
  TEST_ASSERT_EQUAL_UINT16(expected_len - 1u, encoded_len);
  TEST_ASSERT_EQUAL_MEMORY(expected, encoded, expected_len - 1u);
}

/* covers: SES-1 */
void test_static_link_binds_the_static_table(void)
{
  begin_link();
  TEST_ASSERT_EQUAL_UINT8(R2S_TOPIC_COUNT, r2s_topic_count());
  TEST_ASSERT_NOT_EQUAL_UINT8(0xFFu, r2s_session_find_topic(16u));
}

/* covers: SES-1 */
void test_static_link_hello_announces_the_list_count(void)
{
  uint8_t expected[R2S_FRAMER_RX_CAPACITY + 1u];
  uint16_t len = hello_payload(expected, 0u, R2S_TOPIC_COUNT);

  begin_link();
  TEST_ASSERT_NOT_EQUAL_UINT8(0xFFu, r2s_session_find_topic(16u));
  TEST_ASSERT_EQUAL_UINT16(1, fake_port_tx_frame_count());
  assert_tx(0, 0u, 0u, expected, len);
}
