// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The template glue's host test: the port contract against fake registers,
 * plus the shared handshake conformance through the core. Fails unless the
 * glue computes the USART divisor, converts the timer count to
 * milliseconds, enables the port on init, moves bytes both ways through
 * the faked UART, masks the timer interrupt around the tick read, and
 * carries a full handshake. */
#include <stdint.h>
#include <stdio.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"
#include "r2s_template_port.h"
#include "r2s_template_regs.h"
#include "r2s_handshake_conformance.h"

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

static void reset_all(void)
{
  r2s_template_test_regs_reset();
  r2s_rx_test_reset();
}

/* Delivers one byte the way hardware does: the byte waits in DATA with
 * RXNE set, then the receive interrupt moves it to the ring. */
static void deliver_byte(uint8_t byte)
{
  R2S_TEMPLATE_TEST_uart.DATA = (uint32_t)byte;
  R2S_TEMPLATE_TEST_uart.STAT |= R2S_TEMPLATE_STAT_RXNE;
  r2s_template_isr();
}

static int check_brr_truncates(void)
{
  /* 48 MHz divided by 115200 leaves a fraction the divisor drops. */
  CHECK(r2s_template_brr(48000000u, 115200u) == 416u);
  CHECK(r2s_template_brr(24000000u, 115200u) == 208u);
  return 0;
}

static int check_brr_refuses_zero_baud(void)
{
  /* A zero baud would divide by zero, so the helper reports no divisor. */
  CHECK(r2s_template_brr(48000000u, 0u) == 0u);
  return 0;
}

static int check_ms_converts_and_wraps(void)
{
  /* 1 count makes a millisecond at the 1 kHz timer clock. */
  CHECK(r2s_template_ms(0u, 1u) == 0u);
  CHECK(r2s_template_ms(1u, 1u) == 1u);
  /* A full 32-bit count wraps the same way the tick the core reads does. */
  CHECK(r2s_template_ms(0xFFFFFFFFu, 1u) == 0xFFFFFFFFu);
  /* A zero rate would divide by zero, so the helper reports 0 instead. */
  CHECK(r2s_template_ms(1u, 0u) == 0u);
  return 0;
}

static int check_init_enables_uart(void)
{
  reset_all();
  r2s_template_init(48000000u, 115200u);
  /* The divisor matches the 48 MHz clock the init is told about. */
  CHECK(R2S_TEMPLATE_TEST_uart.BRR == 416u);
  /* Transmitter, receiver and the UART leave reset together. */
  CHECK((R2S_TEMPLATE_TEST_uart.CTL & R2S_TEMPLATE_CTL_UE) != 0u);
  CHECK((R2S_TEMPLATE_TEST_uart.CTL & R2S_TEMPLATE_CTL_TE) != 0u);
  CHECK((R2S_TEMPLATE_TEST_uart.CTL & R2S_TEMPLATE_CTL_RE) != 0u);
  /* The receive interrupt feeds the ring, so it leaves reset enabled. */
  CHECK((R2S_TEMPLATE_TEST_uart.CTL & R2S_TEMPLATE_CTL_RXNEIE) != 0u);
  return 0;
}

static int check_write_sends_bytes_in_order(void)
{
  const uint8_t out[] = {'o', 'k'};

  reset_all();
  R2S_TEMPLATE_TEST_uart.STAT = R2S_TEMPLATE_STAT_TXE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_TEMPLATE_TEST_tx_count == 2u);
  CHECK(R2S_TEMPLATE_TEST_tx[0] == (uint8_t)'o');
  CHECK(R2S_TEMPLATE_TEST_tx[1] == (uint8_t)'k');
  return 0;
}

static int check_read_stops_at_empty(void)
{
  uint8_t buf[8];

  reset_all();
  deliver_byte('a');
  CHECK(r2s_port_read(buf, sizeof buf) == 1u);
  CHECK(buf[0] == (uint8_t)'a');
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  CHECK(r2s_port_read(buf, 0u) == 0u);
  return 0;
}

/* Bytes arriving while the transmitter is busy still reach the core:
 * the interrupt rings each one, so the blocking write loses none. */
static int check_rx_while_tx_busy_loses_nothing(void)
{
  const uint8_t out[] = {'o', 'k'};
  uint8_t buf[8];

  reset_all();
  /* The transmitter is busy: TXE stays clear, so a write would block. */
  R2S_TEMPLATE_TEST_uart.STAT = 0u;
  deliver_byte('a');
  deliver_byte('b');
  deliver_byte('c');
  /* The line frees and the write leaves; all three bytes are still here. */
  R2S_TEMPLATE_TEST_uart.STAT = R2S_TEMPLATE_STAT_TXE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_TEMPLATE_TEST_tx_count == 2u);
  CHECK(r2s_port_read(buf, sizeof buf) == 3u);
  CHECK(buf[0] == (uint8_t)'a');
  CHECK(buf[1] == (uint8_t)'b');
  CHECK(buf[2] == (uint8_t)'c');
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  return 0;
}

static int check_tick_reads_the_timer(void)
{
  reset_all();
  R2S_TEMPLATE_TEST_timer.CNT = 60000u;
  CHECK(r2s_port_tick() == 60000u);
  R2S_TEMPLATE_TEST_timer.CNT = 0u;
  CHECK(r2s_port_tick() == 0u);
  /* The tick wraps at 2^32, the way r2s_port.h promises. */
  R2S_TEMPLATE_TEST_timer.CNT = 0xFFFFFFFFu;
  CHECK(r2s_port_tick() == 0xFFFFFFFFu);
  return 0;
}

static int check_init_starts_the_tick(void)
{
  reset_all();
  r2s_template_init(48000000u, 115200u);
  /* The tick source counts from init, which the port claims. */
  CHECK((R2S_TEMPLATE_TEST_timer.CTL & R2S_TEMPLATE_TIMER_STE) != 0u);
  CHECK(r2s_port_tick() == 0u);
  return 0;
}

static int check_tick_masks_the_interrupt(void)
{
  uint16_t masks;

  reset_all();
  /* The interrupt runs and the counter holds a value. */
  R2S_TEMPLATE_TEST_gie = 1u;
  R2S_TEMPLATE_TEST_timer.CNT = 60000u;
  masks = R2S_TEMPLATE_TEST_mask_count;
  CHECK(r2s_port_tick() == 60000u);
  /* The read masked the interrupt around the load and restored it. */
  CHECK(R2S_TEMPLATE_TEST_mask_count == (uint16_t)(masks + 1u));
  CHECK(R2S_TEMPLATE_TEST_gie == 1u);
  /* A masked reader still reads the counter and leaves the mask alone. */
  R2S_TEMPLATE_TEST_gie = 0u;
  R2S_TEMPLATE_TEST_timer.CNT = 60001u;
  masks = R2S_TEMPLATE_TEST_mask_count;
  CHECK(r2s_port_tick() == 60001u);
  CHECK(R2S_TEMPLATE_TEST_mask_count == (uint16_t)(masks + 1u));
  CHECK(R2S_TEMPLATE_TEST_gie == 0u);
  return 0;
}

static int check_tick_isr_advances_the_counter(void)
{
  reset_all();
  r2s_template_tick_isr();
  r2s_template_tick_isr();
  CHECK(r2s_port_tick() == 2u);
  return 0;
}

static int check_tx_reports_blocking(void)
{
  /* The polled write never refuses a byte, like the bluepill firmware's. */
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  return 0;
}

void r2s_conformance_hw_reset(void)
{
  reset_all();
  r2s_template_init(48000000u, 115200u);
  /* The fakes start with no space to send, so the boot HELLO would wait. */
  R2S_TEMPLATE_TEST_uart.STAT = R2S_TEMPLATE_STAT_TXE;
}

void r2s_conformance_rx_push(uint8_t byte)
{
  /* The ring owns the receive path, so the byte arrives through the
   * interrupt the way hardware delivers it. */
  deliver_byte(byte);
}

uint16_t r2s_conformance_tx_drain(uint8_t *out, uint16_t max)
{
  uint16_t count = R2S_TEMPLATE_TEST_tx_count;
  uint16_t i;

  if (count > max) {
    count = max;
  }
  for (i = 0u; i < count; i++) {
    out[i] = R2S_TEMPLATE_TEST_tx[i];
  }
  R2S_TEMPLATE_TEST_tx_count = 0u;
  return count;
}

void r2s_conformance_tick_advance(uint32_t ms)
{
  R2S_TEMPLATE_TEST_timer.CNT += ms;
}

void r2s_conformance_tick_near_wrap(void)
{
  R2S_TEMPLATE_TEST_timer.CNT = 0xFFFFFF00u;
}

static int check_handshake_through_the_core(void)
{
  return r2s_conformance_run_handshake();
}

int main(void)
{
  int failures = 0;

  failures += check_brr_truncates();
  failures += check_brr_refuses_zero_baud();
  failures += check_ms_converts_and_wraps();
  failures += check_init_enables_uart();
  failures += check_write_sends_bytes_in_order();
  failures += check_read_stops_at_empty();
  failures += check_rx_while_tx_busy_loses_nothing();
  failures += check_tick_reads_the_timer();
  failures += check_init_starts_the_tick();
  failures += check_tick_masks_the_interrupt();
  failures += check_tick_isr_advances_the_counter();
  failures += check_tx_reports_blocking();
  failures += check_handshake_through_the_core();
  if (failures != 0) {
    printf("%d template checks failed\n", failures);
    return 1;
  }
  printf("template port: all checks passed\n");
  return 0;
}
