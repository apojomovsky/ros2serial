// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The Pico glue's host test: the port contract against fake registers,
 * plus the shared handshake conformance through the core. Fails unless
 * the glue maps GP0 and GP1 to UART0 at 115200 8-N-1, enables the port
 * on init, moves bytes both ways through the faked UART, counts
 * milliseconds from boot, and carries a full handshake. */
#include <stdint.h>
#include <stdio.h>

#include "r2s/r2s_port.h"
#include "r2s_board.h"
#include "r2s_rp2040_regs.h"
#include "r2s_handshake_conformance.h"

/* The millisecond interrupt the test drives directly: each call is one
 * millisecond passing on the target. */
void SysTick_Handler(void);

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

static void reset_all(void)
{
  r2s_rp2040_test_regs_reset();
}

static int check_init_maps_gp0_gp1_to_uart0(void)
{
  reset_all();
  r2s_board_init();
  /* UART0 and the pin bank leave reset together. */
  CHECK((R2S_RP2040_TEST_resets.RESET &
    (R2S_RP2040_RESETS_UART0 | R2S_RP2040_RESETS_IO_BANK0)) == 0u);
  /* Function 2 on both pins is UART0. */
  CHECK(R2S_RP2040_TEST_io_bank0.GPIO0_CTRL == R2S_RP2040_FUNCSEL_UART);
  CHECK(R2S_RP2040_TEST_io_bank0.GPIO1_CTRL == R2S_RP2040_FUNCSEL_UART);
  /* Input enable on both pads, so the RX pin reads. */
  CHECK((R2S_RP2040_TEST_pads_bank0.GPIO0 & R2S_RP2040_PADS_IE) != 0u);
  CHECK((R2S_RP2040_TEST_pads_bank0.GPIO1 & R2S_RP2040_PADS_IE) != 0u);
  return 0;
}

static int check_init_starts_uart0_at_115200_8n1(void)
{
  reset_all();
  r2s_board_init();
  /* 125 MHz over 16 times 115200: 67 and 52 sixty-fourths. */
  CHECK(R2S_RP2040_TEST_uart0.IBRD == R2S_RP2040_UART_IBRD_VALUE);
  CHECK(R2S_RP2040_TEST_uart0.FBRD == R2S_RP2040_UART_FBRD_VALUE);
  /* 8 data bits with FIFOs on. */
  CHECK(R2S_RP2040_TEST_uart0.LCR_H ==
    (R2S_RP2040_UART_LCR_WLEN_8 | R2S_RP2040_UART_LCR_FEN));
  /* The UART, transmitter and receiver leave reset together. */
  CHECK((R2S_RP2040_TEST_uart0.CR & R2S_RP2040_UART_CR_UARTEN) != 0u);
  CHECK((R2S_RP2040_TEST_uart0.CR & R2S_RP2040_UART_CR_TXE) != 0u);
  CHECK((R2S_RP2040_TEST_uart0.CR & R2S_RP2040_UART_CR_RXE) != 0u);
  return 0;
}

static int check_init_starts_the_millisecond_tick(void)
{
  reset_all();
  r2s_board_init();
  /* 125 MHz needs 125000 ticks per millisecond. */
  CHECK(R2S_RP2040_TEST_systick.LOAD == R2S_RP2040_SYSTICK_RELOAD);
  CHECK((R2S_RP2040_TEST_systick.CTRL & R2S_RP2040_SYSTICK_ENABLE) != 0u);
  CHECK((R2S_RP2040_TEST_systick.CTRL & R2S_RP2040_SYSTICK_TICKINT) != 0u);
  CHECK((R2S_RP2040_TEST_systick.CTRL & R2S_RP2040_SYSTICK_CLKSOURCE) != 0u);
  CHECK(r2s_port_tick() == 0u);
  return 0;
}

static int check_init_never_hangs_on_a_stuck_peripheral(void)
{
  reset_all();
  /* The reset controller never answers, so the bounded wait gives up. */
  R2S_RP2040_TEST_resets.DONE = 0u;
  r2s_board_init();
  return 0;
}

static int check_write_sends_bytes_in_order(void)
{
  const uint8_t out[] = {'o', 'k'};

  reset_all();
  R2S_RP2040_TEST_uart0.FR = R2S_RP2040_UART_FR_RXFE;
  r2s_port_write(out, sizeof out);
  CHECK(R2S_RP2040_TEST_tx_count == 2u);
  CHECK(R2S_RP2040_TEST_tx[0] == (uint8_t)'o');
  CHECK(R2S_RP2040_TEST_tx[1] == (uint8_t)'k');
  return 0;
}

static int check_read_stops_at_empty(void)
{
  uint8_t buf[8];

  reset_all();
  R2S_RP2040_TEST_uart0.DR = (uint32_t)'a';
  R2S_RP2040_TEST_uart0.FR = 0u;
  CHECK(r2s_port_read(buf, sizeof buf) == 1u);
  CHECK(buf[0] == (uint8_t)'a');
  /* Reading the byte set the empty flag, so the port reports empty now. */
  CHECK((R2S_RP2040_TEST_uart0.FR & R2S_RP2040_UART_FR_RXFE) != 0u);
  CHECK(r2s_port_read(buf, sizeof buf) == 0u);
  CHECK(r2s_port_read(buf, 0u) == 0u);
  return 0;
}

static int check_read_ignores_a_full_flag(void)
{
  uint8_t buf[8];

  reset_all();
  /* TX full must not block a read: the flags are independent. */
  R2S_RP2040_TEST_uart0.DR = (uint32_t)'b';
  R2S_RP2040_TEST_uart0.FR = R2S_RP2040_UART_FR_TXFF;
  CHECK(r2s_port_read(buf, sizeof buf) == 1u);
  CHECK(buf[0] == (uint8_t)'b');
  return 0;
}

static int check_tick_counts_from_boot(void)
{
  uint16_t i;

  reset_all();
  for (i = 0u; i < 10u; i++) {
    SysTick_Handler();
  }
  CHECK(r2s_port_tick() == 10u);
  return 0;
}

static int check_tick_wraps_at_2_pow_32(void)
{
  reset_all();
  r2s_rp2040_test_tick_set(0xFFFFFFFFu);
  CHECK(r2s_port_tick() == 0xFFFFFFFFu);
  SysTick_Handler();
  CHECK(r2s_port_tick() == 0u);
  return 0;
}

static int check_tx_reports_blocking(void)
{
  reset_all();
  /* The polled write never refuses a byte, like the bluepill firmware's. */
  CHECK(r2s_port_tx_free() == 0xFFFFu);
  return 0;
}

void r2s_conformance_hw_reset(void)
{
  reset_all();
  r2s_board_init();
  /* The fakes start with the receive flag clear, which reads as a waiting
   * byte, so mark the receiver empty before the boot HELLO goes out. */
  R2S_RP2040_TEST_uart0.FR = R2S_RP2040_UART_FR_RXFE;
}

void r2s_conformance_rx_push(uint8_t byte)
{
  R2S_RP2040_TEST_uart0.DR = (uint32_t)byte;
  R2S_RP2040_TEST_uart0.FR &= (uint32_t)(~R2S_RP2040_UART_FR_RXFE);
}

uint16_t r2s_conformance_tx_drain(uint8_t *out, uint16_t max)
{
  uint16_t count = R2S_RP2040_TEST_tx_count;
  uint16_t i;

  if (count > max) {
    count = max;
  }
  for (i = 0u; i < count; i++) {
    out[i] = R2S_RP2040_TEST_tx[i];
  }
  R2S_RP2040_TEST_tx_count = 0u;
  return count;
}

void r2s_conformance_tick_advance(uint32_t ms)
{
  uint32_t i;

  for (i = 0u; i < ms; i++) {
    SysTick_Handler();
  }
}

void r2s_conformance_tick_near_wrap(void)
{
  r2s_rp2040_test_tick_set(0xFFFFFF00u);
}

static int check_handshake_through_the_core(void)
{
  return r2s_conformance_run_handshake();
}

int main(void)
{
  int failures = 0;

  failures += check_init_maps_gp0_gp1_to_uart0();
  failures += check_init_starts_uart0_at_115200_8n1();
  failures += check_init_starts_the_millisecond_tick();
  failures += check_init_never_hangs_on_a_stuck_peripheral();
  failures += check_write_sends_bytes_in_order();
  failures += check_read_stops_at_empty();
  failures += check_read_ignores_a_full_flag();
  failures += check_tick_counts_from_boot();
  failures += check_tick_wraps_at_2_pow_32();
  failures += check_tx_reports_blocking();
  failures += check_handshake_through_the_core();
  if (failures != 0) {
    printf("%d checks failed\n", failures);
    return 1;
  }
  printf("rp2040 port ok\n");
  return 0;
}
