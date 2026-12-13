// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The init-order probe's publisher: it names the node from the other
 * translation unit, so one link order constructs it first. */
#include "r2s/runtime.hpp"

#include <std_msgs/msg/bool.hpp>

extern r2s::Node g_init_order_node;

r2s::Publisher<std_msgs::msg::Bool> g_init_order_pub(g_init_order_node, "toggle");

static void on_echo(const std_msgs::msg::Bool & msg)
{
  (void)msg;
}

r2s::Subscription<std_msgs::msg::Bool> g_init_order_sub(g_init_order_node, "echo", on_echo);
