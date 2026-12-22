// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Harness for the codec differential (gen/tests/test_codec_differential.py):
 * decodes one reference payload with the generated tables, re-encodes it,
 * and writes both rounds for the test to compare. Usage: harness ROOT
 * NARROW PAYLOAD OUT2 OUT3. Exit 0 writes OUT2 and OUT3; exit 2 reports a
 * C refusal the reference accepts; exit 1 reports usage and exit 3 IO. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "r2s/r2s_codec.h"
#include "r2s/r2s_port.h"

#ifndef STORAGE_WORDS
#error "STORAGE_WORDS is not set: pass -DSTORAGE_WORDS=<n>"
#endif

#ifndef OUT_CAP
#error "OUT_CAP is not set: pass -DOUT_CAP=<n>"
#endif

extern const r2s_codec_table_t R2S_DIFF_TABLE;

static uint64_t storage_a[STORAGE_WORDS];
static uint64_t storage_b[STORAGE_WORDS];
static uint8_t input[OUT_CAP];
static uint8_t encoded_a[OUT_CAP];
static uint8_t encoded_b[OUT_CAP];

/* The encoder runs in buffer mode, so the port only needs its stubs. */
void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  (void)buf;
  (void)len;
}

uint16_t r2s_port_tx_free(void) {return 0xFFFFu;}

/* The publish and dispatch paths this harness never calls still link, so
 * the session seam they read has stubs here. */
uint8_t r2s_connected(void)
{
  return 0;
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

uint8_t r2s_session_find_topic(uint8_t topic_id)
{
  (void)topic_id;
  return 0xFFu;
}

uint8_t r2s_session_topic_flags(uint8_t index)
{
  (void)index;
  return 0;
}

uint8_t r2s_session_topic_status(uint8_t index)
{
  (void)index;
  return 0;
}

uint8_t r2s_session_tx_seq(uint8_t index)
{
  (void)index;
  return 0;
}

void r2s_session_advance_tx_seq(uint8_t index)
{
  (void)index;
}

uint16_t r2s_session_note_rx_seq(uint8_t index, uint8_t seq)
{
  (void)index;
  (void)seq;
  return 0;
}

static uint16_t read_file(const char *path, uint8_t *buf, uint16_t cap)
{
  FILE *file = fopen(path, "rb");
  size_t len;

  if (file == NULL) {
    fprintf(stderr, "harness: cannot open %s\n", path);
    exit(3);
  }
  len = fread(buf, 1u, cap, file);
  if (ferror(file) != 0) {
    fprintf(stderr, "harness: cannot read %s\n", path);
    fclose(file);
    exit(3);
  }
  fclose(file);
  return (uint16_t)len;
}

static void write_file(const char *path, const uint8_t *buf, uint16_t len)
{
  FILE *file = fopen(path, "wb");

  if (file == NULL) {
    fprintf(stderr, "harness: cannot open %s\n", path);
    exit(3);
  }
  if (len > 0u && fwrite(buf, 1u, len, file) != len) {
    fprintf(stderr, "harness: cannot write %s\n", path);
    fclose(file);
    exit(3);
  }
  fclose(file);
}

int main(int argc, char **argv)
{
  uint8_t field = 0u;
  r2s_codec_out_t out = {encoded_a, (uint16_t)sizeof encoded_a, 0u, 0u};
  r2s_codec_out_t retry = {encoded_b, (uint16_t)sizeof encoded_b, 0u, 0u};
  uint16_t type;
  uint8_t narrow;
  uint16_t len;

  if (argc != 6) {
    fprintf(stderr, "usage: harness ROOT NARROW PAYLOAD OUT2 OUT3\n");
    return 1;
  }
  type = (uint16_t)strtoul(argv[1], NULL, 10);
  narrow = (uint8_t)strtoul(argv[2], NULL, 10);
  len = read_file(argv[3], input, (uint16_t)sizeof input);
  memset(storage_a, 0, sizeof storage_a);
  if (r2s_codec_decode(&R2S_DIFF_TABLE, type, input, len, narrow, storage_a,
                       &field) != R2S_OK)
  {
    fprintf(stderr, "harness: the C codec refuses the reference payload\n");
    return 2;
  }
  if (r2s_codec_encode(&R2S_DIFF_TABLE, type, storage_a, narrow, &out,
                       &field) != R2S_OK)
  {
    fprintf(stderr, "harness: the C codec cannot re-encode its decode\n");
    return 2;
  }
  write_file(argv[4], encoded_a, out.len);
  memset(storage_b, 0, sizeof storage_b);
  field = 0u;
  if (r2s_codec_decode(&R2S_DIFF_TABLE, type, encoded_a, out.len, narrow,
                       storage_b, &field) != R2S_OK)
  {
    fprintf(stderr, "harness: the C codec refuses its own re-encode\n");
    return 2;
  }
  field = 0u;
  if (r2s_codec_encode(&R2S_DIFF_TABLE, type, storage_b, narrow, &retry,
                       &field) != R2S_OK)
  {
    fprintf(stderr, "harness: the C codec cannot re-encode twice\n");
    return 2;
  }
  write_file(argv[5], encoded_b, retry.len);
  return 0;
}
