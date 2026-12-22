// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Pico glue: UART0 on GP0/GP1 plus a 1 ms SysTick behind the port
 * contract. The SDK boot stage leaves the clocks at 125 MHz sys and
 * peri, which the divisor in r2s_rp2040_regs.h assumes. */
#include <stdint.h>

#include "r2s/r2s_port.h"

#include "r2s_board.h"
#include "r2s_rp2040_regs.h"

#ifndef R2S_RP2040_HOST_TEST
/* The stack top is an address, and the table takes it as one: naming it
 * as a function designator avoids the object-to-function cast. */
extern void _estack(void);
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
#endif

int main(void);

static volatile uint32_t s_ms;

#ifndef R2S_RP2040_HOST_TEST
void Reset_Handler(void);
void Default_Handler(void);
#endif
void SysTick_Handler(void);

#ifdef R2S_RP2040_HOST_TEST
r2s_rp2040_resets_t R2S_RP2040_TEST_resets;
r2s_rp2040_io_bank0_t R2S_RP2040_TEST_io_bank0;
r2s_rp2040_pads_bank0_t R2S_RP2040_TEST_pads_bank0;
r2s_rp2040_uart_t R2S_RP2040_TEST_uart0;
r2s_rp2040_systick_t R2S_RP2040_TEST_systick;
uint8_t R2S_RP2040_TEST_tx[256];
uint16_t R2S_RP2040_TEST_tx_count;

void r2s_rp2040_test_regs_reset(void)
{
  r2s_rp2040_resets_t resets = {0};
  r2s_rp2040_io_bank0_t io_bank0 = {0};
  r2s_rp2040_pads_bank0_t pads_bank0 = {0};
  r2s_rp2040_uart_t uart0 = {0};
  r2s_rp2040_systick_t systick = {0};
  uint16_t i;

  R2S_RP2040_TEST_resets = resets;
  R2S_RP2040_TEST_io_bank0 = io_bank0;
  R2S_RP2040_TEST_pads_bank0 = pads_bank0;
  R2S_RP2040_TEST_uart0 = uart0;
  R2S_RP2040_TEST_systick = systick;
  for (i = 0u; i < sizeof(R2S_RP2040_TEST_tx); i++) {
    R2S_RP2040_TEST_tx[i] = 0u;
  }
  R2S_RP2040_TEST_tx_count = 0u;
  s_ms = 0u;
  /* The host has no reset controller, so the init waits see settled
   * hardware. A check that wants the stuck case clears this after. */
  R2S_RP2040_TEST_resets.DONE =
    (R2S_RP2040_RESETS_UART0 | R2S_RP2040_RESETS_IO_BANK0);
}

void r2s_rp2040_test_tick_set(uint32_t v)
{
  s_ms = v;
}
#endif

#ifndef R2S_RP2040_HOST_TEST
/* Faults and unused interrupts wait here for the debugger. */
void Default_Handler(void)
{
  for (;; ) {
  }
}
#endif

/* Milliseconds since boot: a 32-bit aligned access is atomic on this
 * core, so the reader needs no lock. */
void SysTick_Handler(void)
{
  s_ms++;
}

#ifndef R2S_RP2040_HOST_TEST
/* Copies .data from flash, zeroes .bss, then runs the firmware. */
void Reset_Handler(void)
{
  uint32_t *src = &_sidata;
  uint32_t *dst = &_sdata;

  /* The bounds are linker-script addresses delimiting one RAM image, not
   * separate objects, so each comparison is the copy itself. */
  // cppcheck-suppress comparePointers
  while (dst < &_edata) {
    *dst = *src;
    dst++;
    src++;
  }
  dst = &_sbss;
  // cppcheck-suppress comparePointers
  while (dst < &_ebss) {
    *dst = 0u;
    dst++;
  }
  main();
  for (;; ) {
  }
}

/* The core exceptions plus the 26 RP2040 device interrupts. */
__attribute__((section(".isr_vector"))) void (*const s_vectors[])(void) = {
  _estack,
  Reset_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  SysTick_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
};
#endif

/* Releases UART0 and the pin bank from reset, giving up after a bounded
 * wait: a stuck peripheral leaves the UART idle and the firmware spins
 * without a link instead of hanging boot. */
static void release_resets(void)
{
  uint32_t remaining = 1000000u;

  R2S_RP2040_RESETS->RESET &=
    (uint32_t) ~(R2S_RP2040_RESETS_UART0 | R2S_RP2040_RESETS_IO_BANK0);
  while (((R2S_RP2040_RESETS->DONE &
    (R2S_RP2040_RESETS_UART0 | R2S_RP2040_RESETS_IO_BANK0)) !=
    (R2S_RP2040_RESETS_UART0 | R2S_RP2040_RESETS_IO_BANK0)) &&
    remaining > 0u)
  {
    remaining--;
  }
}

/* Starts UART0 at 115200 8-N-1 on GP0/GP1 and the millisecond tick. */
void r2s_board_init(void)
{
  release_resets();
  R2S_RP2040_IO_BANK0->GPIO0_CTRL = R2S_RP2040_FUNCSEL_UART;
  R2S_RP2040_IO_BANK0->GPIO1_CTRL = R2S_RP2040_FUNCSEL_UART;
  R2S_RP2040_PADS_BANK0->GPIO0 = R2S_RP2040_PADS_IE;
  R2S_RP2040_PADS_BANK0->GPIO1 = R2S_RP2040_PADS_IE;
  R2S_RP2040_UART0->CR = 0u;
  R2S_RP2040_UART0->IBRD = R2S_RP2040_UART_IBRD_VALUE;
  R2S_RP2040_UART0->FBRD = R2S_RP2040_UART_FBRD_VALUE;
  R2S_RP2040_UART0->LCR_H =
    (uint32_t)(R2S_RP2040_UART_LCR_WLEN_8 | R2S_RP2040_UART_LCR_FEN);
  R2S_RP2040_UART0->CR = (uint32_t)(R2S_RP2040_UART_CR_UARTEN |
    R2S_RP2040_UART_CR_TXE | R2S_RP2040_UART_CR_RXE);
  R2S_RP2040_SYSTICK->LOAD = R2S_RP2040_SYSTICK_RELOAD;
  R2S_RP2040_SYSTICK->CTRL = (uint32_t)(R2S_RP2040_SYSTICK_ENABLE |
    R2S_RP2040_SYSTICK_TICKINT | R2S_RP2040_SYSTICK_CLKSOURCE);
}

uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
  uint16_t count = 0u;

  while (count < max &&
    (R2S_RP2040_UART0->FR & R2S_RP2040_UART_FR_RXFE) == 0u)
  {
    buf[count] = r2s_rp2040_uart_recv(R2S_RP2040_UART0);
    count++;
  }
  return count;
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  uint16_t i;

  for (i = 0u; i < len; i++) {
    while ((R2S_RP2040_UART0->FR & R2S_RP2040_UART_FR_TXFF) != 0u) {
    }
    r2s_rp2040_uart_send(R2S_RP2040_UART0, buf[i]);
  }
}

/* The write above polls for space, so it never refuses a byte. */
uint16_t r2s_port_tx_free(void)
{
  return 0xFFFFu;
}

uint32_t r2s_port_tick(void)
{
  return s_ms;
}
