// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The CH32V00x glue's host test: the port contract against fake registers,
 * plus the shared handshake conformance through the core. Fails unless the
 * glue computes the USART divisor, converts the SysTick count to
 * milliseconds, enables the port on init, moves bytes both ways through
 * the faked USART, and carries a full handshake. */
#include <stdint.h>
#include <stdio.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"
#include "r2s_ch32v_port.h"
#include "r2s_ch32v_regs.h"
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
  r2s_ch32v_test_regs_reset();
  r2s_rx_test_reset();
}

/* Delivers one byte the way hardware does: the byte waits in DATAR with
 * RXNE set, then the USART1 interrupt moves it to the ring. */
static void deliver_byte(uint8_t byte)
{
  R2S_CH32V_TEST_usart1.DATAR = (uint32_t)byte;
  R2S_CH32V_TEST_usart1.STATR |= R2S_CH32V_USART_RXNE;
  USART1_IRQHandler();
}

static int check_brr_truncates(void)
{
  /* 48 MHz divided by 115200 leaves a fraction the divisor drops. */
  CHECK(r2s_ch32v_brr(48000000u, 115200u) == 416u);
  CHECK(r2s_ch32v_brr(24000000u, 115200u) == 208u);
  return 0;
}

static int check_brr_refuses_zero_baud(void)
{
  /* A zero baud would divide by zero, so the helper reports no divisor. */
  CHECK(r2s_ch32v_brr(48000000u, 0u) == 0u);
  return 0;
}

static int check_ms_converts_and_wraps(void)
{
  /* 6 MHz SysTick counts (HCLK/8 at 48 MHz) make 6000 counts a millisecond. */
  CHECK(r2s_ch32v_ms(0u, 6000u) == 0u);
  CHECK(r2s_ch32v_ms(6000u, 6000u) == 1u);
  CHECK(r2s_ch32v_ms(5999u, 6000u) == 0u);
  /* A full 32-bit delta converts to the whole milliseconds it holds. */
  CHECK(r2s_ch32v_ms(0xFFFFFFFFu, 6000u) == 715827u);
  return 0;
}

static int check_init_enables_clocks_and_usart(void)
{
  reset_all();
  r2s_ch32v_init(48000000u, 115200u);
  /* One flash wait state before the 48 MHz switch. */
  CHECK(R2S_CH32V_TEST_flash.ACTLR == 1u);
  /* GPIOD for the pins and USART1 itself leave reset together. */
  CHECK((R2S_CH32V_TEST_rcc.APB2PCENR & R2S_CH32V_RCC_GPIODEN) != 0u);
  CHECK((R2S_CH32V_TEST_rcc.APB2PCENR & R2S_CH32V_RCC_USART1EN) != 0u);
  /* The divisor matches the 48 MHz clock the init switches on. */
  CHECK(R2S_CH32V_TEST_usart1.BRR == 416u);
  /* Transmitter, receiver and the USART leave reset together. */
  CHECK((R2S_CH32V_TEST_usart1.CTLR1 & R2S_CH32V_USART_UE) != 0u);
  CHECK((R2S_CH32V_TEST_usart1.CTLR1 & R2S_CH32V_USART_TE) != 0u);
  CHECK((R2S_CH32V_TEST_usart1.CTLR1 & R2S_CH32V_USART_RE) != 0u);
  /* 8-N-1: no word-length or parity bits, default stop bits, no flow control. */
  CHECK((R2S_CH32V_TEST_usart1.CTLR1 & (R2S_CH32V_USART_M | R2S_CH32V_USART_PCE)) == 0u);
  CHECK(R2S_CH32V_TEST_usart1.CTLR2 == 0u);
  CHECK(R2S_CH32V_TEST_usart1.CTLR3 == 0u);
  /* The USART1 interrupt feeds the ring, so the init enables it at both
   * ends: RXNEIE in the peripheral and the PFIC line for interrupt 32. */
  CHECK((R2S_CH32V_TEST_usart1.CTLR1 & R2S_CH32V_USART_RXNEIE) != 0u);
  CHECK((R2S_CH32V_TEST_pfic.IENR[1] & 0x1u) != 0u);
  /* The SysTick runs free without its interrupt, which the port never uses. */
  CHECK(R2S_CH32V_TEST_stk.CTLR == 1u);
  return 0;
}

static int check_init_maps_pd5_pd6(void)
{
  reset_all();
  r2s_ch32v_init(48000000u, 115200u);
  /* PD5 (TX) is alternate push-pull at 10 MHz, PD6 (RX) floats. */
  CHECK(((R2S_CH32V_TEST_gpiod.CFGLR >> (4u * 5u)) & 0xFu) == 0x9u);
  CHECK(((R2S_CH32V_TEST_gpiod.CFGLR >> (4u * 6u)) & 0xFu) == 0x4u);
  return 0;
}

static int check_write_sends_bytes_in_order(void)
{
  const uint8_t out[] = {'o', 'k'};

  reset_all();
  R2S_CH32V_TEST_usart1.STATR = R2S_CH32V_USART_TXE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_CH32V_TEST_tx_count == 2u);
  CHECK(R2S_CH32V_TEST_tx[0] == (uint8_t)'o');
  CHECK(R2S_CH32V_TEST_tx[1] == (uint8_t)'k');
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
 * the USART1 interrupt rings each one, so the blocking write loses none. */
static int check_rx_while_tx_busy_loses_nothing(void)
{
  const uint8_t out[] = {'o', 'k'};
  uint8_t buf[8];

  reset_all();
  /* The transmitter is busy: TXE stays clear, so a write would block. */
  R2S_CH32V_TEST_usart1.STATR = 0u;
  deliver_byte('a');
  deliver_byte('b');
  deliver_byte('c');
  /* The line frees and the write leaves; all three bytes are still here. */
  R2S_CH32V_TEST_usart1.STATR = R2S_CH32V_USART_TXE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_CH32V_TEST_tx_count == 2u);
  CHECK(r2s_port_read(buf, sizeof buf) == 3u);
  CHECK(buf[0] == (uint8_t)'a');
  CHECK(buf[1] == (uint8_t)'b');
  CHECK(buf[2] == (uint8_t)'c');
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  return 0;
}

static int check_tick_counts_from_boot(void)
{
  reset_all();
  R2S_CH32V_TEST_stk.CNT = 60000u;
  CHECK(r2s_port_tick() == 10u);
  return 0;
}

static int check_tick_carries_fractions(void)
{
  /* Leftover counts join the next delta, so the tick stays near 1 ms. */
  reset_all();
  R2S_CH32V_TEST_stk.CNT = 5999u;
  CHECK(r2s_port_tick() == 0u);
  R2S_CH32V_TEST_stk.CNT = 6000u;
  CHECK(r2s_port_tick() == 1u);
  R2S_CH32V_TEST_stk.CNT = 11999u;
  CHECK(r2s_port_tick() == 1u);
  R2S_CH32V_TEST_stk.CNT = 12000u;
  CHECK(r2s_port_tick() == 2u);
  return 0;
}

static int check_tick_survives_the_systick_wrap(void)
{
  /* The 32-bit count wraps near 715827 ms; the tick must carry on. */
  reset_all();
  R2S_CH32V_TEST_stk.CNT = 0xFFFFFFFFu;
  CHECK(r2s_port_tick() == 715827u);
  R2S_CH32V_TEST_stk.CNT = 705u;
  CHECK(r2s_port_tick() == 715828u);
  return 0;
}

static int check_tick_wraps_at_2_pow_32(void)
{
  /* 6007 steps of 715000 ms cross 2^32; each step lands exactly. */
  uint32_t i;
  uint32_t prev = 0u;

  reset_all();
  CHECK(r2s_port_tick() == 0u);
  for (i = 0u; i < 6007u; i++) {
    uint32_t now;

    R2S_CH32V_TEST_stk.CNT += 4290000000u;
    now = r2s_port_tick();
    CHECK(now - prev == 715000u);
    prev = now;
  }
  CHECK(prev == 37704u);
  return 0;
}

static int check_tx_reports_blocking(void)
{
  /* The polled write never refuses a byte, like the AVR firmware's. */
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  return 0;
}

void r2s_conformance_hw_reset(void)
{
  reset_all();
  r2s_ch32v_init(48000000u, 115200u);
  /* The fakes start with no space to send, so the boot HELLO would wait. */
  R2S_CH32V_TEST_usart1.STATR = R2S_CH32V_USART_TXE;
}

void r2s_conformance_rx_push(uint8_t byte)
{
  /* The ring owns the receive path, so the byte arrives through the
   * interrupt the way hardware delivers it. */
  deliver_byte(byte);
}

uint16_t r2s_conformance_tx_drain(uint8_t *out, uint16_t max)
{
  uint16_t count = R2S_CH32V_TEST_tx_count;
  uint16_t i;

  if (count > max) {
    count = max;
  }
  for (i = 0u; i < count; i++) {
    out[i] = R2S_CH32V_TEST_tx[i];
  }
  R2S_CH32V_TEST_tx_count = 0u;
  return count;
}

void r2s_conformance_tick_advance(uint32_t ms)
{
  R2S_CH32V_TEST_stk.CNT += ms * R2S_CH32V_CNT_PER_MS;
}

void r2s_conformance_tick_near_wrap(void)
{
  uint32_t tick = r2s_port_tick();

  /* One raw step holds 715000 ms, so coarse steps reach the last stretch
   * and 100 ms steps land inside it: past 0xFFFFFA23 the 1500 ms advance
   * below both crosses 2^32 and passes the re-announce interval. */
  while (tick < 0xFFF00000u) {
    R2S_CH32V_TEST_stk.CNT += 4290000000u;
    tick = r2s_port_tick();
  }
  while (tick <= 0xFFFFFA23u) {
    R2S_CH32V_TEST_stk.CNT += 600000u;
    tick = r2s_port_tick();
  }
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
  failures += check_init_enables_clocks_and_usart();
  failures += check_init_maps_pd5_pd6();
  failures += check_write_sends_bytes_in_order();
  failures += check_read_stops_at_empty();
  failures += check_rx_while_tx_busy_loses_nothing();
  failures += check_tick_counts_from_boot();
  failures += check_tick_carries_fractions();
  failures += check_tick_survives_the_systick_wrap();
  failures += check_tick_wraps_at_2_pow_32();
  failures += check_tx_reports_blocking();
  failures += check_handshake_through_the_core();
  if (failures != 0) {
    printf("%d checks failed\n", failures);
    return 1;
  }
  printf("ch32v port ok\n");
  return 0;
}
