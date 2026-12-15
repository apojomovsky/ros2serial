// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The Blue Pill glue's host test: the port contract against fake
 * registers, plus the shared handshake conformance through the core.
 * Fails unless the init enables the clocks and the USART, maps PA9 and
 * PA10, moves bytes both ways through the faked USART, counts SysTick
 * milliseconds across the 2^32 wrap, and carries a full handshake. */
#include <stdint.h>
#include <stdio.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"
#include "r2s_board.h"
#include "r2s_stm32_regs.h"
#include "r2s_handshake_conformance.h"

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

/* The vector the target wires to the USART1 interrupt; the host test
 * calls it to deliver a byte. */
void USART1_IRQHandler(void);

static void reset_all(void)
{
  r2s_stm32_test_regs_reset();
  r2s_rx_test_reset();
}

/* Delivers one byte the way hardware does: the byte waits in DR with
 * RXNE set, then the USART1 interrupt moves it to the ring. */
static void deliver_byte(uint8_t byte)
{
  R2S_STM32_TEST_usart1.DR = (uint32_t)byte;
  R2S_STM32_TEST_usart1.SR |= R2S_STM32_USART_SR_RXNE;
  USART1_IRQHandler();
}

static int check_init_enables_clocks_and_usart(void)
{
  reset_all();
  r2s_board_init();
  /* GPIOA for the pins and USART1 itself leave reset together. */
  CHECK((R2S_STM32_TEST_rcc.APB2ENR & R2S_STM32_RCC_APB2ENR_IOPAEN) != 0u);
  CHECK((R2S_STM32_TEST_rcc.APB2ENR & R2S_STM32_RCC_APB2ENR_USART1EN) != 0u);
  /* The divisor matches the 8 MHz internal clock at 115200 baud. */
  CHECK(R2S_STM32_TEST_usart1.BRR == R2S_STM32_USART1_BRR_VALUE);
  /* Transmitter, receiver and the USART leave reset together. */
  CHECK((R2S_STM32_TEST_usart1.CR1 & R2S_STM32_USART_CR1_UE) != 0u);
  CHECK((R2S_STM32_TEST_usart1.CR1 & R2S_STM32_USART_CR1_TE) != 0u);
  CHECK((R2S_STM32_TEST_usart1.CR1 & R2S_STM32_USART_CR1_RE) != 0u);
  /* The USART1 interrupt feeds the ring, so the init enables it at both
   * ends: RXNEIE in the peripheral and the NVIC line for interrupt 37. */
  CHECK((R2S_STM32_TEST_usart1.CR1 & R2S_STM32_USART_CR1_RXNEIE) != 0u);
  CHECK((R2S_STM32_TEST_nvic_iser1 & R2S_STM32_NVIC_ISER1_USART1) != 0u);
  /* The SysTick reload makes 1 ms, and runs with its interrupt. */
  CHECK(R2S_STM32_TEST_systick.LOAD == R2S_STM32_SYSTICK_RELOAD);
  CHECK(R2S_STM32_TEST_systick.CTRL ==
    (R2S_STM32_SYSTICK_ENABLE | R2S_STM32_SYSTICK_TICKINT));
  return 0;
}

static int check_init_maps_pa9_pa10(void)
{
  reset_all();
  r2s_board_init();
  /* PA9 (TX) is alternate push-pull at 50 MHz, PA10 (RX) floats. */
  CHECK(((R2S_STM32_TEST_gpioa.CRL >> R2S_STM32_GPIOA_CRL_PA9_SHIFT) & 0xFu) ==
    R2S_STM32_GPIOA_CRL_PA9_ALT_PP);
  CHECK(((R2S_STM32_TEST_gpioa.CRL >> R2S_STM32_GPIOA_CRL_PA10_SHIFT) & 0xFu) ==
    R2S_STM32_GPIOA_CRL_PA10_FLOAT);
  return 0;
}

static int check_write_sends_bytes_in_order(void)
{
  const uint8_t out[] = {'o', 'k'};

  reset_all();
  R2S_STM32_TEST_usart1.SR = R2S_STM32_USART_SR_TXE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_STM32_TEST_tx_count == 2u);
  CHECK(R2S_STM32_TEST_tx[0] == (uint8_t)'o');
  CHECK(R2S_STM32_TEST_tx[1] == (uint8_t)'k');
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
  R2S_STM32_TEST_usart1.SR = 0u;
  deliver_byte('a');
  deliver_byte('b');
  deliver_byte('c');
  /* The line frees and the write leaves; all three bytes are still here. */
  R2S_STM32_TEST_usart1.SR = R2S_STM32_USART_SR_TXE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_STM32_TEST_tx_count == 2u);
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
  r2s_stm32_test_tick_advance(10u);
  CHECK(r2s_port_tick() == 10u);
  return 0;
}

static int check_tick_wraps_at_2_pow_32(void)
{
  /* The millisecond count is the tick, so it wraps at 2^32. */
  reset_all();
  r2s_stm32_test_tick_advance(0xFFFFFFFFu);
  CHECK(r2s_port_tick() == 0xFFFFFFFFu);
  r2s_stm32_test_tick_advance(1u);
  CHECK(r2s_port_tick() == 0u);
  r2s_stm32_test_tick_advance(5u);
  CHECK(r2s_port_tick() == 5u);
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
  r2s_board_init();
  /* The fakes start with no space to send, so the boot HELLO would wait. */
  R2S_STM32_TEST_usart1.SR = R2S_STM32_USART_SR_TXE;
}

void r2s_conformance_rx_push(uint8_t byte)
{
  /* The ring owns the receive path, so the byte arrives through the
   * interrupt the way hardware delivers it. */
  deliver_byte(byte);
}

uint16_t r2s_conformance_tx_drain(uint8_t *out, uint16_t max)
{
  uint16_t count = R2S_STM32_TEST_tx_count;
  uint16_t i;

  if (count > max) {
    count = max;
  }
  for (i = 0u; i < count; i++) {
    out[i] = R2S_STM32_TEST_tx[i];
  }
  R2S_STM32_TEST_tx_count = 0u;
  return count;
}

void r2s_conformance_tick_advance(uint32_t ms)
{
  r2s_stm32_test_tick_advance(ms);
}

void r2s_conformance_tick_near_wrap(void)
{
  /* One second short of the 2^32 wrap: the 1500 ms advance below both
   * crosses it and passes the re-announce interval. */
  r2s_stm32_test_tick_advance(0xFFFFFFFFu - 1000u);
}

static int check_handshake_through_the_core(void)
{
  return r2s_conformance_run_handshake();
}

int main(void)
{
  int failures = 0;

  failures += check_init_enables_clocks_and_usart();
  failures += check_init_maps_pa9_pa10();
  failures += check_write_sends_bytes_in_order();
  failures += check_read_stops_at_empty();
  failures += check_rx_while_tx_busy_loses_nothing();
  failures += check_tick_counts_from_boot();
  failures += check_tick_wraps_at_2_pow_32();
  failures += check_tx_reports_blocking();
  failures += check_handshake_through_the_core();
  if (failures != 0) {
    printf("%d checks failed\n", failures);
    return 1;
  }
  printf("stm32 port ok\n");
  return 0;
}
