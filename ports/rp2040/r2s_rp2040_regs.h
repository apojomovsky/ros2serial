// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* RP2040 register map: the addresses and bits the Pico glue touches.
 * Facts follow the RP2040 datasheet; the SDK register headers
 * cross-checked the map on 2026-11-10. Only the used registers appear. */
#ifndef R2S_RP2040_REGS_H
#define R2S_RP2040_REGS_H

#include <stdint.h>

/* Peripheral bases: resets and pin banks on the APB bus, UART0 beside
 * them, the SysTick in the core's private region. */
#define R2S_RP2040_RESETS_BASE 0x4000C000u
#define R2S_RP2040_IO_BANK0_BASE 0x40014000u
#define R2S_RP2040_PADS_BANK0_BASE 0x4001C000u
#define R2S_RP2040_UART0_BASE 0x40034000u

/* The 125 MHz the SDK boot stage leaves running on sys and peri, which
 * the UART divisor below assumes. */
#define R2S_RP2040_SYS_HZ 125000000u
#define R2S_RP2040_UART_BAUD 115200u

/* Resets: control, watchdog select, then the done flags the init polls. */
typedef struct
{
  volatile uint32_t RESET;
  volatile uint32_t WDSEL;
  volatile uint32_t DONE;
} r2s_rp2040_resets_t;

/* Pin bank: one status and one control word per pin. Only GP0 and GP1,
 * the UART0 pair, appear. */
typedef struct
{
  volatile uint32_t GPIO0_STATUS;
  volatile uint32_t GPIO0_CTRL;
  volatile uint32_t GPIO1_STATUS;
  volatile uint32_t GPIO1_CTRL;
} r2s_rp2040_io_bank0_t;

/* Pads: voltage select, then one control word per pin. Only the two
 * UART pins appear. */
typedef struct
{
  volatile uint32_t VOLTAGE_SELECT;
  volatile uint32_t GPIO0;
  volatile uint32_t GPIO1;
} r2s_rp2040_pads_bank0_t;

/* PL011 UART: data, receive status, flag, integer and fractional
 * divisor, line control, then control. The IrDA counter at 0x20 sits
 * between the flag register and the divisor; the glue never touches it,
 * so a second reserved word holds its place. Gaps hold their spacing. */
typedef struct
{
  volatile uint32_t DR;
  volatile uint32_t RSR;
  uint32_t RESERVED0[4];
  volatile uint32_t FR;
  uint32_t RESERVED1[2];
  volatile uint32_t IBRD;
  volatile uint32_t FBRD;
  volatile uint32_t LCR_H;
  volatile uint32_t CR;
} r2s_rp2040_uart_t;

/* SysTick: control, reload, current value, calibration. */
typedef struct
{
  volatile uint32_t CTRL;
  volatile uint32_t LOAD;
  volatile uint32_t VAL;
  volatile uint32_t CALIB;
} r2s_rp2040_systick_t;

/* Reset bits the init clears: UART0 and the pin bank. */
#define R2S_RP2040_RESETS_UART0 (1u << 22u)
#define R2S_RP2040_RESETS_IO_BANK0 (1u << 5u)
/* Function 2 on both pins is UART0. */
#define R2S_RP2040_FUNCSEL_UART 2u
/* Input enable on the pads, so the RX pin reads. */
#define R2S_RP2040_PADS_IE (1u << 6u)
/* Flag bits the port polls: space to send, a byte to read. */
#define R2S_RP2040_UART_FR_TXFF (1u << 5u)
#define R2S_RP2040_UART_FR_RXFE (1u << 4u)
/* Line control: 8 data bits with FIFOs on. */
#define R2S_RP2040_UART_LCR_WLEN_8 (3u << 5u)
#define R2S_RP2040_UART_LCR_FEN (1u << 4u)
/* Control: the UART, transmitter and receiver on. */
#define R2S_RP2040_UART_CR_UARTEN (1u << 0u)
#define R2S_RP2040_UART_CR_TXE (1u << 8u)
#define R2S_RP2040_UART_CR_RXE (1u << 9u)
/* 125 MHz over 16 times 115200 gives 67.82: 67 and 52 sixty-fourths. */
#define R2S_RP2040_UART_IBRD_VALUE 67u
#define R2S_RP2040_UART_FBRD_VALUE 52u
/* SysTick control: enable, interrupt, core clock. */
#define R2S_RP2040_SYSTICK_ENABLE (1u << 0u)
#define R2S_RP2040_SYSTICK_TICKINT (1u << 1u)
#define R2S_RP2040_SYSTICK_CLKSOURCE (1u << 2u)
/* 125 MHz needs 125000 ticks per millisecond. */
#define R2S_RP2040_SYSTICK_RELOAD 124999u

#ifdef R2S_RP2040_HOST_TEST
/* Host tests own the peripherals: the fakes below stand in for settled
 * hardware, and the reset presets the done flags so the init waits pass
 * with no reset controller. */
extern r2s_rp2040_resets_t R2S_RP2040_TEST_resets;
extern r2s_rp2040_io_bank0_t R2S_RP2040_TEST_io_bank0;
extern r2s_rp2040_pads_bank0_t R2S_RP2040_TEST_pads_bank0;
extern r2s_rp2040_uart_t R2S_RP2040_TEST_uart0;
extern r2s_rp2040_systick_t R2S_RP2040_TEST_systick;
extern uint8_t R2S_RP2040_TEST_tx[256];
extern uint16_t R2S_RP2040_TEST_tx_count;

#define R2S_RP2040_RESETS (&R2S_RP2040_TEST_resets)
#define R2S_RP2040_IO_BANK0 (&R2S_RP2040_TEST_io_bank0)
#define R2S_RP2040_PADS_BANK0 (&R2S_RP2040_TEST_pads_bank0)
#define R2S_RP2040_UART0 (&R2S_RP2040_TEST_uart0)
#define R2S_RP2040_SYSTICK (&R2S_RP2040_TEST_systick)

/* Zeroes the fakes and the millisecond tick, then presets the done
 * flags the init waits on. */
void r2s_rp2040_test_regs_reset(void);
/* Parks the millisecond tick at v, so a test can cross the 2^32 wrap. */
void r2s_rp2040_test_tick_set(uint32_t v);
#else
#define R2S_RP2040_RESETS ((r2s_rp2040_resets_t *)R2S_RP2040_RESETS_BASE)
#define R2S_RP2040_IO_BANK0 ((r2s_rp2040_io_bank0_t *)R2S_RP2040_IO_BANK0_BASE)
#define R2S_RP2040_PADS_BANK0 \
  ((r2s_rp2040_pads_bank0_t *)R2S_RP2040_PADS_BANK0_BASE)
#define R2S_RP2040_UART0 ((r2s_rp2040_uart_t *)R2S_RP2040_UART0_BASE)
#define R2S_RP2040_SYSTICK ((r2s_rp2040_systick_t *)0xE000E010u)
#endif

/* Sends one byte: the DR store on target, the capture buffer on host.
 * The host form appends each sent byte, so the test reads them back in
 * send order. */
#ifdef R2S_RP2040_HOST_TEST
static inline void r2s_rp2040_uart_send(r2s_rp2040_uart_t *uart, uint8_t byte)
{
  uart->DR = (uint32_t)byte;
  if (R2S_RP2040_TEST_tx_count < sizeof(R2S_RP2040_TEST_tx)) {
    R2S_RP2040_TEST_tx[R2S_RP2040_TEST_tx_count] = byte;
    R2S_RP2040_TEST_tx_count++;
  }
}
#else
static inline void r2s_rp2040_uart_send(r2s_rp2040_uart_t *uart, uint8_t byte)
{
  uart->DR = (uint32_t)byte;
}
#endif

/* Reads one byte: the DR load on both builds, which the test primes.
 * The host form also sets the empty flag, the way reading DR does in
 * hardware, so a primed byte reads once and the port then reports empty. */
static inline uint8_t r2s_rp2040_uart_recv(r2s_rp2040_uart_t *uart)
{
  uint8_t byte = (uint8_t)uart->DR;
#ifdef R2S_RP2040_HOST_TEST
  uart->FR |= R2S_RP2040_UART_FR_RXFE;
#endif
  return byte;
}

#endif
