// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Stubs for the session, error and framer calls r2s_publish_msg and
 * r2s_dispatch_msg make. The codec targets never call either function, but
 * the link still needs the symbols they name. */
#include <stdint.h>

#include "r2s/r2s.h"
#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_session.h"

uint8_t r2s_connected(void)
{
  return 0u;
}

uint8_t r2s_session_find_topic(uint8_t topic_id)
{
  (void)topic_id;
  return 0xFFu;
}

uint8_t r2s_session_topic_flags(uint8_t index)
{
  (void)index;
  return 0u;
}

uint8_t r2s_session_topic_status(uint8_t index)
{
  (void)index;
  return 0u;
}

uint8_t r2s_session_tx_seq(uint8_t index)
{
  (void)index;
  return 0u;
}

void r2s_session_advance_tx_seq(uint8_t index)
{
  (void)index;
}

uint16_t r2s_session_note_rx_seq(uint8_t index, uint8_t seq)
{
  (void)index;
  (void)seq;
  return 0u;
}

void r2s_error_note(uint8_t code, uint8_t topic_id, uint8_t field, uint16_t count)
{
  (void)code;
  (void)topic_id;
  (void)field;
  (void)count;
}

void r2s_framer_count_refused(void)
{
}
