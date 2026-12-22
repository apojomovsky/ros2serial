// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The stub Arduino core behind the glue's host test. */
#include "Arduino.h"

static unsigned long s_millis;

unsigned long millis(void)
{
  return s_millis;
}

void set_stub_millis(unsigned long value)
{
  s_millis = value;
}

StubStream::StubStream(void)
: begun_baud(0), begun(false), tx_space(64), available_calls(0), read_calls(0),
  read_bytes_calls(0), short_read(0), fail_reads(false), write_limit(CAPACITY),
  m_head(0), m_tail(0), m_count(0)
{
}

size_t StubStream::write(const uint8_t *buffer, size_t size)
{
  size_t cap = size;
  size_t i;

  if (cap > write_limit) {
    cap = write_limit;
  }
  for (i = 0; i < cap && m_count < CAPACITY; i++) {
    m_buf[m_tail] = buffer[i];
    m_tail = (m_tail + 1) % CAPACITY;
    m_count++;
  }
  return i;
}

int StubStream::availableForWrite(void)
{
  return tx_space;
}

int StubStream::available(void)
{
  available_calls++;
  return (int)m_count;
}

int StubStream::read(void)
{
  uint8_t next;

  read_calls++;
  if (m_count == 0) {
    return -1;
  }
  next = m_buf[m_head];
  m_head = (m_head + 1) % CAPACITY;
  m_count--;
  return next;
}

/* One bulk copy of at most length waiting bytes, never blocking: the glue
 * only asks for the count available() just reported. short_read caps the
 * copy per call and fail_reads returns 0, so the test models a short or
 * failed driver read. */
size_t StubStream::readBytes(uint8_t *buffer, size_t length)
{
  size_t n = length;

  read_bytes_calls++;
  if (fail_reads) {
    return 0u;
  }
  if (n > m_count) {
    n = m_count;
  }
  if (short_read != 0u && n > short_read) {
    n = short_read;
  }
  for (size_t i = 0; i < n; i++) {
    buffer[i] = m_buf[m_head];
    m_head = (m_head + 1) % CAPACITY;
    m_count--;
  }
  return n;
}

void StubStream::reset_counts(void)
{
  available_calls = 0u;
  read_calls = 0u;
  read_bytes_calls = 0u;
}

void StubStream::begin(unsigned long baud)
{
  begun = true;
  begun_baud = baud;
}

void StubStream::push(const uint8_t *data, size_t len)
{
  (void)write(data, len);
}

StubStream Serial;
StubStream Serial1;
