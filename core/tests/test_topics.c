// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The topic accessors over the handwritten flash table and RAM tables: count,
 * copies, lookup by index and by topic ID, and out-of-range access. */

#include <string.h>

#include "handwritten.h"
#include "r2s/r2s_topics.h"
#include "unity.h"

/* A second table proving configure replaces the binding instead of merging. */
static const r2s_topic_t single_topic[] = {
  {0x10u, 0x00u, {0x30u, 0x31u, 0x32u, 0x33u, 0x34u, 0x35u, 0x36u, 0x37u}, "std_msgs/msg/Float32",
    "solo"},
};

/* The log_text hash the handwritten table stands in for. */
static const uint8_t log_text_hash[8] = {0x20u, 0x21u, 0x22u, 0x23u, 0x24u, 0x25u, 0x26u, 0x27u};

void test_topics_count_matches_configured_table(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_UINT8(4, r2s_topic_count());
}

void test_topics_get_by_index_returns_table_entries(void)
{
  const r2s_topic_t *battery;
  const r2s_topic_t *cmd_vel;
  const r2s_topic_t *log_text;
  const r2s_topic_t *cmd_str;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  battery = r2s_topic_get(0u);
  cmd_vel = r2s_topic_get(1u);
  log_text = r2s_topic_get(2u);
  cmd_str = r2s_topic_get(3u);
  if (battery == NULL || cmd_vel == NULL || log_text == NULL || cmd_str == NULL) {
    TEST_FAIL_MESSAGE("bound table entry missing");
    return;
  }
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_BATTERY_ID, battery->topic_id);
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_CMD_VEL_ID, cmd_vel->topic_id);
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_LOG_TEXT_ID, log_text->topic_id);
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_CMD_STR_ID, cmd_str->topic_id);
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/Float32", battery->type_name);
  TEST_ASSERT_EQUAL_STRING("geometry_msgs/msg/Twist", cmd_vel->type_name);
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/String", cmd_str->type_name);
  TEST_ASSERT_EQUAL_STRING("battery", battery->topic_name);
  TEST_ASSERT_EQUAL_STRING("cmd_vel", cmd_vel->topic_name);
  TEST_ASSERT_EQUAL_STRING("log_text", log_text->topic_name);
  TEST_ASSERT_EQUAL_STRING("cmd_str", cmd_str->topic_name);
  TEST_ASSERT_EQUAL_UINT8(0u, battery->flags & 0x01u);
  TEST_ASSERT_EQUAL_UINT8(0x01u, cmd_vel->flags & 0x01u);
  TEST_ASSERT_EQUAL_UINT8(0x01u, cmd_str->flags & 0x01u);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(log_text_hash, log_text->type_hash, 8u);
}

void test_topics_find_by_id_returns_index(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_find(R2S_HANDWRITTEN_CMD_VEL_ID));
  TEST_ASSERT_EQUAL_UINT8(2u, r2s_topic_find(R2S_HANDWRITTEN_LOG_TEXT_ID));
}

void test_topics_unknown_id_returns_sentinel(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(0u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(15u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(20u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(0xFFu));
}

void test_topics_get_past_count_returns_null(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_NULL(r2s_topic_get(4u));
  TEST_ASSERT_NULL(r2s_topic_get(0xFFu));
}

void test_topics_empty_table_has_no_topics(void)
{
  const r2s_topic_t *entry;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure(NULL, 0u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_count());
  TEST_ASSERT_NULL(r2s_topic_get(0u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
  entry = r2s_topic_get(0u);
  if (entry != NULL) {
    TEST_FAIL_MESSAGE("empty table returned an entry");
    return;
  }
}

void test_topics_null_table_with_count_fails_unchanged(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure(NULL, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

void test_topics_configure_replaces_table(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(single_topic, 1u));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(0x10u));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(R2S_HANDWRITTEN_CMD_VEL_ID));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
}

void test_topics_count_above_max_is_refused(void)
{
  static r2s_topic_t big[R2S_TOPIC_MAX_COUNT + 1u];
  uint8_t i;

  for (i = 0u; i < R2S_TOPIC_MAX_COUNT + 1u; i++) {
    big[i].topic_id = i;
    big[i].type_name = "t";
    big[i].topic_name = "n";
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(big, R2S_TOPIC_MAX_COUNT + 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

void test_topics_nameless_entry_is_refused(void)
{
  static const r2s_topic_t no_type[] = {
    {0x10u, 0x00u, {0u}, NULL, "battery"},
  };
  static const r2s_topic_t no_name[] = {
    {0x10u, 0x00u, {0u}, "std_msgs/msg/Float32", NULL},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(no_type, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(no_name, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
}

void test_topics_name_beyond_varint_range_is_refused(void)
{
  static char huge[65537];
  static const r2s_topic_t huge_type[] = {
    {0x10u, 0x00u, {0u}, huge, "t"},
  };
  static const r2s_topic_t huge_topic[] = {
    {0x10u, 0x00u, {0u}, "t", huge},
  };

  memset(huge, 't', sizeof huge - 1u);
  huge[sizeof huge - 1u] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(huge_type, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(huge_topic, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
}

void test_topics_entry_not_fitting_a_frame_is_refused(void)
{
  static char big_type[301];
  static char big_topic[301];
  static const r2s_topic_t big_names[] = {
    {0x10u, 0x00u, {0u}, big_type, big_topic},
  };

  memset(big_type, 't', sizeof big_type - 1u);
  big_type[sizeof big_type - 1u] = '\0';
  memset(big_topic, 'n', sizeof big_topic - 1u);
  big_topic[sizeof big_topic - 1u] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(big_names, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

void test_topics_copy_matches_the_bound_entry(void)
{
  r2s_topic_t copy;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topic_copy(2u, &copy));
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_LOG_TEXT_ID, copy.topic_id);
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_NARROW, copy.flags);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(log_text_hash, copy.type_hash, 8u);
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/String", copy.type_name);
  TEST_ASSERT_EQUAL_STRING("log_text", copy.topic_name);
}

void test_topics_copy_past_count_fails_leaving_output_untouched(void)
{
  r2s_topic_t copy;
  r2s_topic_t sentinel;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  memset(&copy, 0xA5, sizeof copy);
  memset(&sentinel, 0xA5, sizeof sentinel);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topic_copy(4u, &copy));
  TEST_ASSERT_EQUAL_INT(0, memcmp(&copy, &sentinel, sizeof copy));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topic_copy(0xFFu, &copy));
  TEST_ASSERT_EQUAL_INT(0, memcmp(&copy, &sentinel, sizeof copy));
}

void test_topics_copy_without_a_table_fails(void)
{
  r2s_topic_t copy;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure(NULL, 0u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topic_copy(0u, &copy));
}

void test_topics_copy_to_null_fails(void)
{
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topic_copy(0u, NULL));
}

void test_topics_ram_table_binds_and_reads(void)
{
  r2s_topic_t copy;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(single_topic, 1u));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(0x10u));
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
  TEST_ASSERT_EQUAL_UINT8(0xFFu, r2s_topic_find(R2S_HANDWRITTEN_CMD_VEL_ID));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topic_copy(0u, &copy));
  TEST_ASSERT_EQUAL_UINT8(0x10u, copy.topic_id);
  TEST_ASSERT_EQUAL_STRING("std_msgs/msg/Float32", copy.type_name);
  TEST_ASSERT_EQUAL_STRING("solo", copy.topic_name);
}

void test_topics_ram_refusals_leave_the_binding_unchanged(void)
{
  static r2s_topic_t big[R2S_TOPIC_MAX_COUNT + 1u];
  uint8_t i;

  for (i = 0u; i < R2S_TOPIC_MAX_COUNT + 1u; i++) {
    big[i].topic_id = i;
    big[i].type_name = "t";
    big[i].topic_name = "n";
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(NULL, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(big, R2S_TOPIC_MAX_COUNT + 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

/* A full table still binds: only one past the maximum is refused. */
void test_topics_count_at_max_is_accepted(void)
{
  static r2s_topic_t max_table[R2S_TOPIC_MAX_COUNT];
  uint8_t i;

  for (i = 0u; i < R2S_TOPIC_MAX_COUNT; i++) {
    max_table[i].topic_id = (uint8_t)(16u + i);
    max_table[i].flags = 0u;
    memset(max_table[i].type_hash, 0, sizeof max_table[i].type_hash);
    max_table[i].type_name = "t";
    max_table[i].topic_name = "n";
  }
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(max_table, R2S_TOPIC_MAX_COUNT));
  TEST_ASSERT_EQUAL_UINT8(R2S_TOPIC_MAX_COUNT, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8((uint8_t)(R2S_TOPIC_MAX_COUNT - 1u),
    r2s_topic_find((uint8_t)(16u + R2S_TOPIC_MAX_COUNT - 1u)));
}

/* covers: FRM-3 */
void test_topics_id_below_16_is_refused(void)
{
  static const r2s_topic_t reserved[] = {
    {0x0Fu, 0x00u, {0u}, "t", "n"},
  };
  static const r2s_topic_t system[] = {
    {0x00u, 0x00u, {0u}, "t", "n"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(reserved, 1u));
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(system, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

/* covers: CTL-13 */
void test_topics_duplicate_id_is_refused(void)
{
  static const r2s_topic_t dup[] = {
    {0x10u, 0x00u, {0u}, "t", "a"},
    {0x10u, 0x00u, {0u}, "t", "b"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(dup, 2u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

/* covers: CTL-13 */
void test_topics_same_id_in_both_directions_is_refused(void)
{
  static const r2s_topic_t both[] = {
    {0x10u, 0x00u, {0u}, "t", "up"},
    {0x10u, 0x01u, {0u}, "t", "down"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(both, 2u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(R2S_HANDWRITTEN_BATTERY_ID));
}

/* covers: CTL-4 */
void test_topics_reserved_flag_bits_are_refused(void)
{
  static const r2s_topic_t bad_flags[] = {
    {0x10u, 0x10u, {0u}, "t", "n"},
  };
  static const r2s_topic_t all_flags[] = {
    {0x10u, 0x0Fu, {0u}, "t", "n"},
  };

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(bad_flags, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(all_flags, 1u));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());
}

/* A declare that fills the frame exactly still binds, while one byte more
 * does not: the need sums the fixed bytes, both length varints and both
 * names. */
void test_topics_declare_length_at_the_frame_bound_binds(void)
{
  static char big_type[251];
  static char big_topic[243];
  static char over_type[251];
  static char over_topic[244];
  static const r2s_topic_t fitting[] = {
    {0x10u, 0x00u, {0u}, big_type, big_topic},
  };
  static const r2s_topic_t over[] = {
    {0x10u, 0x00u, {0u}, over_type, over_topic},
  };

  memset(big_type, 't', sizeof big_type - 1u);
  big_type[sizeof big_type - 1u] = '\0';
  memset(big_topic, 'n', sizeof big_topic - 1u);
  big_topic[sizeof big_topic - 1u] = '\0';
  memset(over_type, 't', sizeof over_type - 1u);
  over_type[sizeof over_type - 1u] = '\0';
  memset(over_topic, 'n', sizeof over_topic - 1u);
  over_topic[sizeof over_topic - 1u] = '\0';
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(fitting, 1u));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topics_configure_ram(over, 1u));
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
}

/* A flash copy stops at the entry: the byte past it still reads as fill. */
void test_topics_flash_copy_leaves_the_byte_past_the_entry_alone(void)
{
  static union {
    r2s_topic_t entry;
    uint8_t raw[sizeof(r2s_topic_t) + 4u];
  } padded;
  uint8_t i;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  memset(padded.raw, 0xA5, sizeof padded.raw);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topic_copy(2u, &padded.entry));
  TEST_ASSERT_EQUAL_UINT8(R2S_HANDWRITTEN_LOG_TEXT_ID, padded.entry.topic_id);
  for (i = 0u; i < 4u; i++) {
    TEST_ASSERT_EQUAL_HEX8(0xA5, padded.raw[sizeof(r2s_topic_t) + i]);
  }
}

/* Copying the entry at exactly the count fails without touching output. */
void test_topics_copy_at_count_fails_leaving_output_untouched(void)
{
  r2s_topic_t copy;
  r2s_topic_t sentinel;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  memset(&copy, 0xA5, sizeof copy);
  memset(&sentinel, 0xA5, sizeof sentinel);
  TEST_ASSERT_EQUAL_INT8(R2S_ERR_BOUNDS, r2s_topic_copy(r2s_topic_count(), &copy));
  TEST_ASSERT_EQUAL_INT(0, memcmp(&copy, &sentinel, sizeof copy));
}

void test_topics_binding_follows_rebinds_between_flash_and_ram(void)
{
  r2s_topic_t copy;

  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topics_configure_ram(single_topic, 1u));
  TEST_ASSERT_EQUAL_UINT8(1u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(0u, r2s_topic_find(0x10u));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topic_copy(0u, &copy));
  TEST_ASSERT_EQUAL_STRING("solo", copy.topic_name);
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_handwritten_configure());
  TEST_ASSERT_EQUAL_UINT8(4u, r2s_topic_count());
  TEST_ASSERT_EQUAL_UINT8(2u, r2s_topic_find(R2S_HANDWRITTEN_LOG_TEXT_ID));
  TEST_ASSERT_EQUAL_INT8(R2S_OK, r2s_topic_copy(2u, &copy));
  TEST_ASSERT_EQUAL_STRING("log_text", copy.topic_name);
}
