// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Template port selection: the UART plus the tick the core reads through
 * the port contract. main() calls r2s_template_init() once at boot. */
#ifndef R2S_TEMPLATE_PORT_H
#define R2S_TEMPLATE_PORT_H

#include <stdint.h>

/// Starts the UART and the tick source.
/**
 * Sets the baud divisor from clk_hz, starts the UART at 8-N-1 with
 * transmitter and receiver on, enables the receive interrupt that feeds
 * the core's ring, and starts the timer whose interrupt advances the
 * counter the tick reads. Wiring that vector to
 * r2s_template_tick_isr() is device-specific and lives in the port.
 *
 * \param[in] clk_hz the clock the init leaves running, for the divisor.
 * \param[in] baud the UART baud rate, for example 115200.
 * \pre clk_hz is nonzero and baud is nonzero.
 */
void r2s_template_init(uint32_t clk_hz, uint32_t baud);

/// Moves waiting UART bytes to the core's receive ring.
/**
 * Drains RXNE into r2s_rx_push() until the FIFO is empty; the UART holds
 * one byte, so one pass usually moves one byte. The target calls this
 * from its UART vector, the host test calls it to deliver a byte.
 */
void r2s_template_isr(void);

/// Advances the millisecond counter by one.
/**
 * The timer interrupt calls it 1000 times per second; the host test calls
 * it to stand in for the interrupt. The tick masks that interrupt around
 * its read, so an 8-bit load never tears mid-write.
 */
void r2s_template_tick_isr(void);

#endif
