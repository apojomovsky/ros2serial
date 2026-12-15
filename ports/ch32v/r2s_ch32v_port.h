// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* CH32V003/CH32V002 port selection: USART1 at 115200 8-N-1 plus the
 * SysTick tick. main() calls r2s_ch32v_init() once at boot; the core
 * reaches the hardware through the port contract after that. Register
 * definitions, startup and clock init come from the vendored ch32fun
 * base; the USART1 plus SysTick glue below stays ours. */
#ifndef R2S_CH32V_PORT_H
#define R2S_CH32V_PORT_H

#include <stdint.h>

/* The vendored header keeps its own style: GNU asm, old-style
 * declarations and feature tests the strict set below would flag, so the
 * include stays wrapped while our own code keeps every warning on. */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wundef"
#pragma GCC diagnostic ignored "-Wstrict-prototypes"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wpedantic"
#include "ch32fun.h"
#pragma GCC diagnostic pop

/* Builds define one part: -DCH32V003 for the V003 firmware and host leg,
 * -DCH32V002 (with -DCH32V00x=1) for the V002 pair. The selected family
 * header provides the register map; a build without a part fails on the
 * undefined peripheral names. */

/* The 48 MHz the ch32fun startup switches on: 24 MHz HSI times the fixed
 * x2 PLL. Matches FUNCONF_SYSTEM_CORE_CLOCK in funconfig.h. */
#define R2S_CH32V_HCLK_HZ 48000000u
/* Counts per millisecond at 48 MHz: 48 MHz divided by 8, per 1000. */
#define R2S_CH32V_CNT_PER_MS 6000u

/* The USART1 vector returns with mret on target. The host compiler
 * targets a core whose interrupt attribute wants another signature,
 * so the host build declares a plain function it can call directly. */
#ifdef R2S_CH32V_HOST_TEST
#define R2S_CH32V_INTERRUPT
#else
#define R2S_CH32V_INTERRUPT INTERRUPT_DECORATOR
#endif

#ifdef R2S_CH32V_HOST_TEST
/* Host tests own the peripherals: the fakes below stand in for them,
 * and the reset zeroes every register. The macros redirect the vendor
 * bases at the fakes, so the glue under test touches no real address. */
extern USART_TypeDef R2S_CH32V_TEST_usart1;
extern GPIO_TypeDef R2S_CH32V_TEST_gpiod;
extern RCC_TypeDef R2S_CH32V_TEST_rcc;
extern SysTick_Type R2S_CH32V_TEST_stk;
extern PFIC_Type R2S_CH32V_TEST_pfic;
extern uint8_t R2S_CH32V_TEST_tx[256];
extern uint16_t R2S_CH32V_TEST_tx_count;

#undef USART1
#define USART1 (&R2S_CH32V_TEST_usart1)
#undef GPIOD
#define GPIOD (&R2S_CH32V_TEST_gpiod)
#undef RCC
#define RCC (&R2S_CH32V_TEST_rcc)
#undef SysTick
#define SysTick (&R2S_CH32V_TEST_stk)
#undef NVIC
#define NVIC (&R2S_CH32V_TEST_pfic)
#undef PFIC
#define PFIC (&R2S_CH32V_TEST_pfic)

/* Zeroes the fakes. */
void r2s_ch32v_test_regs_reset(void);
#endif

/// Starts USART1 plus the tick.
/**
 * Enables GPIOD and USART1, maps TX to PD5 and RX to PD6, enables the
 * USART1 receive interrupt that feeds the core's ring, and starts the
 * SysTick counting free at HCLK/8. The USART runs 8-N-1 with transmitter
 * and receiver on. The clock tree itself is ch32fun's SystemInit, which
 * the startup runs before main.
 *
 * \param[in] hclk_hz the clock the startup leaves running, for the divisor.
 * \param[in] baud the USART baud rate, for example 115200.
 * \pre hclk_hz matches the running clock and baud is nonzero.
 */
void r2s_ch32v_init(uint32_t hclk_hz, uint32_t baud);

/// Moves waiting USART1 bytes to the core's receive ring.
/**
 * Drains RXNE into r2s_rx_push() until the FIFO is empty; the USART
 * holds one byte, so one pass usually moves one byte. ch32fun names this
 * handler weakly in its vector table, so this definition wins on target;
 * the host test calls it to deliver a byte.
 */
void R2S_CH32V_INTERRUPT USART1_IRQHandler(void);

/// Divisor for a baud rate from the given clock.
/**
 * Truncates like the AVR divisor, so the USART runs at most the asked
 * rate; the bridge tolerates the fraction left over.
 *
 * \param[in] hclk_hz the USART clock in hertz.
 * \param[in] baud the asked baud rate, nonzero by contract.
 * \return hclk_hz divided by baud, or 0 when baud is 0.
 */
static inline uint32_t r2s_ch32v_brr(uint32_t hclk_hz, uint32_t baud)
{
  if (baud == 0u) {
    return 0u;
  }
  return hclk_hz / baud;
}

/// Milliseconds from a raw SysTick count.
/**
 * The caller subtracts two counts first, so the 32-bit wraparound lands
 * in the difference the division then converts.
 *
 * \param[in] cnt the SysTick count difference to convert.
 * \param[in] per_ms counts per millisecond at the running clock.
 * \return Whole milliseconds in cnt.
 */
static inline uint32_t r2s_ch32v_ms(uint32_t cnt, uint32_t per_ms)
{
  return cnt / per_ms;
}

#endif
