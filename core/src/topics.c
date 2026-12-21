// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* topics: the topic table the core reads through count and get. */
#include <stddef.h>
#include <string.h>

#include "r2s/r2s_arch.h"
#include "r2s/r2s_framer.h"
#include "r2s/r2s_topics.h"
#include "r2s/r2s_tx.h"
#include "r2s/r2s_varint.h"

static struct
{
  const r2s_topic_t *table;
  uint8_t count;
  uint8_t table_in_flash;
} bound;

/* One entry in RAM. A flash table goes byte by byte through
 * R2S_FLASH_READ_BYTE; a RAM table is a plain copy. The name strings stay in
 * RAM either way, so the copied pointers read as plain memory. */
static void table_copy(
  const r2s_topic_t *table, uint8_t index, r2s_topic_t *out,
  uint8_t from_flash)
{
  if (from_flash != 0u) {
    const uint8_t *src = (const uint8_t *)&table[index];
    uint8_t *dst = (uint8_t *)out;
    size_t i;

    for (i = 0u; i < sizeof(r2s_topic_t); i++) {
      dst[i] = R2S_FLASH_READ_BYTE(src + i);
    }
  } else {
    *out = table[index];
  }
}

/* One entry's topic ID, from flash or RAM like the copy above. The dispatch
 * path compares IDs on every frame, where copying whole entries would waste
 * the stack. */
static uint8_t table_id(const r2s_topic_t *table, uint8_t index, uint8_t from_flash)
{
  if (from_flash != 0u) {
    return R2S_FLASH_READ_BYTE(&table[index].topic_id);
  }
  return table[index].topic_id;
}

/* One entry's CTL-4 flags, from flash or RAM like the ID above. The bind
 * tells a repeated ID apart by direction through it, so one user topic ID
 * serves both directions while a repeated direction does not bind. */
static uint8_t table_flags(const r2s_topic_t *table, uint8_t index, uint8_t from_flash)
{
  if (from_flash != 0u) {
    return R2S_FLASH_READ_BYTE(&table[index].flags);
  }
  return table[index].flags;
}

/* One TOPIC frame's fields (CTL-16): the opcode, the walk index, the id,
 * the flags, the hash and each name as its length varint and bytes. */
void r2s_topic_write_declare(
  r2s_tx_builder_t *b, uint8_t index, const r2s_topic_t *topic)
{
  size_t type_len = strlen(topic->type_name);
  size_t topic_len = strlen(topic->topic_name);

  r2s_tx_builder_byte(b, R2S_TOPIC_OP_DECLARE);
  r2s_tx_builder_byte(b, index);
  r2s_tx_builder_byte(b, topic->topic_id);
  r2s_tx_builder_byte(b, topic->flags);
  r2s_tx_builder_bytes(b, topic->type_hash, (uint16_t)sizeof topic->type_hash);
  r2s_tx_builder_string(b, topic->type_name, (uint16_t)type_len);
  r2s_tx_builder_string(b, topic->topic_name, (uint16_t)topic_len);
}

static r2s_status_t bind(const r2s_topic_t *topics, uint8_t count, uint8_t from_flash)
{
  uint8_t i;

  if ((topics == NULL && count != 0u) || count > R2S_TOPIC_MAX_COUNT) {
    return R2S_ERR_BOUNDS;
  }
  for (i = 0u; i < count; i++) {
    r2s_topic_t entry;
    r2s_tx_builder_t measure;
    uint8_t j;

    table_copy(topics, i, &entry, from_flash);
    /* System ids never name a user topic ([FRM-3]), and the wire leaves the
     * high flag bits reserved ([CTL-4]). */
    if (entry.topic_id < 16u || (entry.flags & 0xF0u) != 0u) {
      return R2S_ERR_BOUNDS;
    }
    /* A repeated ID in the same direction would dispatch to one index, so
     * the host could never resolve the second entry ([CTL-13]). The same ID
     * in the other direction serves the way back, as the mixed-direction
     * session vector announces. */
    for (j = 0u; j < i; j++) {
      if (table_id(topics, j, from_flash) == entry.topic_id &&
        (uint8_t)(table_flags(topics, j, from_flash) & 0x01u) == (uint8_t)(entry.flags & 0x01u))
      {
        return R2S_ERR_BOUNDS;
      }
    }
    if (entry.type_name == NULL || entry.topic_name == NULL) {
      return R2S_ERR_BOUNDS;
    }
    if (strlen(entry.type_name) > R2S_VARINT_MAX || strlen(entry.topic_name) > R2S_VARINT_MAX) {
      return R2S_ERR_BOUNDS;
    }
    /* The walk answer measures the same writer, so an entry that fits here
     * fits there. */
    r2s_tx_builder_begin(&measure, 1u);
    r2s_topic_write_declare(&measure, i, &entry);
    if (r2s_tx_builder_len(&measure) > (uint32_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD)) {
      return R2S_ERR_BOUNDS;
    }
  }
  bound.table = topics;
  bound.count = count;
  bound.table_in_flash = from_flash;
  return R2S_OK;
}

r2s_status_t r2s_topics_configure(const r2s_topic_t *topics, uint8_t count)
{
  return bind(topics, count, 1u);
}

r2s_status_t r2s_topics_configure_ram(const r2s_topic_t *topics, uint8_t count)
{
  return bind(topics, count, 0u);
}

uint8_t r2s_topic_count(void)
{
  return bound.count;
}

const r2s_topic_t * r2s_topic_get(uint8_t index)
{
  if (index >= bound.count) {
    return NULL;
  }
  return &bound.table[index];
}

uint8_t r2s_topic_find(uint8_t topic_id)
{
  uint8_t i;

  for (i = 0u; i < bound.count; i++) {
    if (table_id(bound.table, i, bound.table_in_flash) == topic_id) {
      return i;
    }
  }
  return 0xFFu;
}

r2s_status_t r2s_topic_copy(uint8_t index, r2s_topic_t *out)
{
  if (out == NULL || index >= bound.count) {
    return R2S_ERR_BOUNDS;
  }
  table_copy(bound.table, index, out, bound.table_in_flash);
  return R2S_OK;
}

#ifdef R2S_TESTING
void r2s_topics_test_reset(void)
{
  bound.table = NULL;
  bound.count = 0u;
  bound.table_in_flash = 0u;
}
#endif
