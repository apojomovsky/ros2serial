// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The stub Arduino core the glue's host test compiles against: a fake
 * Stream the test drives and a controllable millis clock. Only the calls
 * the glue makes exist here, so a new Arduino call fails to link. */
#ifndef ARDUINO_H
#define ARDUINO_H

#include <stddef.h>
#include <stdint.h>

#define HIGH 0x1
#define LOW 0x0

typedef bool boolean;
typedef uint8_t byte;

unsigned long millis(void);
void set_stub_millis(unsigned long value);

class Print
{
public:
  virtual size_t write(const uint8_t *buffer, size_t size) = 0;
  virtual int availableForWrite(void) = 0;
  virtual ~Print() = default;
};

class Stream : public Print
{
public:
  virtual int available(void) = 0;
  virtual int read(void) = 0;
  virtual size_t readBytes(uint8_t *buffer, size_t length) = 0;
  virtual ~Stream() = default;
};

/* A loopback stream: written bytes stay readable, so the test observes both
 * directions without a second peer. */
class StubStream : public Stream
{
public:
  StubStream(void);

  size_t write(const uint8_t *buffer, size_t size) override;
  int availableForWrite(void) override;
  int available(void) override;
  int read(void) override;
  size_t readBytes(uint8_t *buffer, size_t length) override;
  void begin(unsigned long baud);
  void push(const uint8_t *data, size_t len);
  void reset_counts(void);

  unsigned long begun_baud;
  bool begun;
  int tx_space;
  unsigned available_calls;
  unsigned read_calls;
  unsigned read_bytes_calls;
  size_t short_read;
  bool fail_reads;
  // Bytes a single write() call accepts at most: the model of a short
  // Stream::write. The default takes a full buffer per call, so only a
  // test that lowers it sees short writes.
  size_t write_limit;

private:
  static const size_t CAPACITY = 256;
  uint8_t m_buf[CAPACITY];
  size_t m_head;
  size_t m_tail;
  size_t m_count;
};

extern StubStream Serial;
extern StubStream Serial1;

#endif
