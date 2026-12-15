// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Template port: the core's port contract over one UART with a timer
 * interrupt as the millisecond source. Reception runs through the core's
 * ring, fed from the UART interrupt below. Wiring the timer vector to
 * r2s_template_tick_isr() is device-specific and lives in the port. */
#include <stdint.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"

#include "r2s_template_port.h"
#include "r2s_template_regs.h"

#ifndef R2S_WITH_RX_RING
#error "this port feeds the receive ring; build with -DR2S_WITH_RX_RING"
#endif

/* Counts per millisecond at the 1 kHz timer clock the init runs. */
#define R2S_TEMPLATE_COUNTS_PER_MS 1u

#ifdef R2S_TEMPLATE_HOST_TEST
r2s_template_uart_t R2S_TEMPLATE_TEST_uart;
r2s_template_timer_t R2S_TEMPLATE_TEST_timer;
uint8_t R2S_TEMPLATE_TEST_tx[256];
uint16_t R2S_TEMPLATE_TEST_tx_count;
uint8_t R2S_TEMPLATE_TEST_gie;
uint16_t R2S_TEMPLATE_TEST_mask_count;

void r2s_template_test_regs_reset(void)
{
  r2s_template_uart_t uart = {0};
  r2s_template_timer_t timer = {0};
  uint16_t i;

  R2S_TEMPLATE_TEST_uart = uart;
  R2S_TEMPLATE_TEST_timer = timer;
  for (i = 0u; i < sizeof(R2S_TEMPLATE_TEST_tx); i++) {
    R2S_TEMPLATE_TEST_tx[i] = 0u;
  }
  R2S_TEMPLATE_TEST_tx_count = 0u;
  R2S_TEMPLATE_TEST_gie = 1u;
  R2S_TEMPLATE_TEST_mask_count = 0u;
}
#endif

void r2s_template_init(uint32_t clk_hz, uint32_t baud)
{
  /* 8-N-1 with transmitter and receiver on, then the divisor. */
  R2S_TEMPLATE_UART->CTL = (R2S_TEMPLATE_CTL_UE | R2S_TEMPLATE_CTL_TE |
    R2S_TEMPLATE_CTL_RE);
  R2S_TEMPLATE_UART->BRR = r2s_template_brr(clk_hz, baud);
  /* The one-deep FIFO loses bytes that arrive while the core transmits,
   * so the receive interrupt rings each byte instead of waiting for a read. */
  R2S_TEMPLATE_UART->CTL |= R2S_TEMPLATE_CTL_RXNEIE;

  /* Counting from here: the timer interrupt advances CNT, and the tick
   * reads it with that interrupt masked. */
  R2S_TEMPLATE_TIMER->CTL = R2S_TEMPLATE_TIMER_STE;
  R2S_TEMPLATE_TIMER->CNT = 0u;
}

void r2s_template_tick_isr(void)
{
  R2S_TEMPLATE_TIMER->CNT++;
}

/* The core provides r2s_port_read() from the ring with R2S_WITH_RX_RING,
 * so this port defines only the interrupt that feeds it. */
void r2s_template_isr(void)
{
  while ((R2S_TEMPLATE_UART->STAT & R2S_TEMPLATE_STAT_RXNE) != 0u) {
    r2s_rx_push(r2s_template_uart_recv(R2S_TEMPLATE_UART));
  }
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  uint16_t i;

  for (i = 0u; i < len; i++) {
    while ((R2S_TEMPLATE_UART->STAT & R2S_TEMPLATE_STAT_TXE) == 0u) {
    }
    r2s_template_uart_send(R2S_TEMPLATE_UART, buf[i]);
  }
}

/* The write above polls for space, so it never refuses a byte. */
uint16_t r2s_port_tx_free(void)
{
  return 0xFFFFu;
}

uint32_t r2s_port_tick(void)
{
  uint8_t was = r2s_template_irq_mask();
  uint32_t cnt = R2S_TEMPLATE_TIMER->CNT;

  r2s_template_irq_unmask(was);
  return r2s_template_ms(cnt, R2S_TEMPLATE_COUNTS_PER_MS);
}
