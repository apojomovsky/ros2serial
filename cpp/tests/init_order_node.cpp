// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The init-order probe's node: it lives in its own translation unit, so
 * the link order decides whether it or the publisher constructs first. */
#include "r2s/runtime.hpp"

r2s::Node g_init_order_node("init_order");
