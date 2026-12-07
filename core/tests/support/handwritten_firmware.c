// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The handwritten test firmware wiring: publish wrappers and dispatch for the
 * topics handwritten.c configures. The wrappers call the core publish and
 * dispatch, as the generated firmware does. Only the tests that drive the
 * link need the handler, so this file links only into them. */
#include "handwritten.h"

#include <stddef.h>

#include "r2s/r2s_error.h"
#include "r2s/r2s_framer.h"

static geometry_msgs__msg__Twist r2s_handwritten_cmd_vel;
static std_msgs__msg__String r2s_handwritten_cmd_str;

r2s_status_t r2s_publish_battery(const std_msgs__msg__Float32 *msg)
{
  return r2s_publish_msg(
    R2S_HANDWRITTEN_BATTERY_ID, &R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_FLOAT32, msg);
}

r2s_status_t r2s_publish_log_text(const std_msgs__msg__String *msg)
{
  return r2s_publish_msg(
    R2S_HANDWRITTEN_LOG_TEXT_ID, &R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_STRING, msg);
}

void r2s_codec_dispatch(uint8_t topic_id, uint8_t seq, const uint8_t *payload, uint16_t len)
{
  /* A frame for no configured topic names an unknown id; one for a
   * published topic is refused without a report. */
  if (topic_id != R2S_HANDWRITTEN_CMD_VEL_ID && topic_id != R2S_HANDWRITTEN_CMD_STR_ID) {
    if (r2s_session_find_topic(topic_id) == 0xFFu) {
      r2s_error_note(R2S_ERROR_UNKNOWN_TOPIC, topic_id, 0xFFu, 1u);
    }
    r2s_framer_count_refused();
    return;
  }
  if (topic_id == R2S_HANDWRITTEN_CMD_VEL_ID) {
    if (r2s_dispatch_msg(
          topic_id, seq, payload, len, &R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_TWIST,
          &r2s_handwritten_cmd_vel) == R2S_OK)
    {
      r2s_on_cmd_vel(&r2s_handwritten_cmd_vel);
    }
    return;
  }
  if (r2s_dispatch_msg(
        topic_id, seq, payload, len, &R2S_HANDWRITTEN_TABLE, R2S_HANDWRITTEN_STRING,
        &r2s_handwritten_cmd_str) == R2S_OK)
  {
    r2s_on_cmd_str(&r2s_handwritten_cmd_str);
  }
}
