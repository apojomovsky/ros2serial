// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The static-init-order probe: the node lives in init_order_node.cpp and
 * the publisher in init_order_pub.cpp, and CMake links this probe twice,
 * once in each order, so registration must not depend on which global
 * constructs first. */
extern "C" {
#include "fake_port.h"
}
#include "r2s/r2s.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_topics.h"
#include "r2s/runtime.hpp"
#include "unity.h"

#include <std_msgs/msg/bool.hpp>

extern r2s::Node g_init_order_node;
extern r2s::Publisher<std_msgs::msg::Bool> g_init_order_pub;
extern r2s::Subscription<std_msgs::msg::Bool> g_init_order_sub;

extern "C" void setUp(void)
{
  /* The probe reads the registry the static constructors filled, so it
   * resets the port and the core only, never the runtime registry. */
  r2s_test_reset();
  fake_port_reset();
}

extern "C" void tearDown(void)
{
  TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, fake_port_take_overruns(), "core wrote past tx_free");
}

/* The publisher announces from either construction order: the registry is
 * zero-initialized, so registering into it needs no constructed node. */
void test_init_order_publisher_announced_regardless_of_link_order(void)
{
  std_msgs::msg::Bool toggle = std_msgs::msg::Bool::zeroed();

  (void)g_init_order_sub;
  g_init_order_node.spin_some();
  TEST_ASSERT_FALSE(g_init_order_node.registration_error());
  TEST_ASSERT_EQUAL_UINT8(2, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(16u, r2s_topic_get(0)->topic_id);
  TEST_ASSERT_EQUAL_STRING("toggle", r2s_topic_get(0)->topic_name);
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/Bool", r2s_topic_get(0)->type_name);
  TEST_ASSERT_EQUAL_UINT8(0x00u, r2s_topic_get(0)->flags & 0x01u);
  TEST_ASSERT_EQUAL_UINT8(17u, r2s_topic_get(1)->topic_id);
  TEST_ASSERT_EQUAL_STRING("echo", r2s_topic_get(1)->topic_name);
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/Bool", r2s_topic_get(1)->type_name);
  TEST_ASSERT_EQUAL_UINT8(0x01u, r2s_topic_get(1)->flags & 0x01u);
  /* A refused registration keeps the invalid id, whose publish shares the
   * host rejection code; a registered one waits for the handshake. */
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_NOT_CONNECTED, g_init_order_pub.publish(toggle));
}
