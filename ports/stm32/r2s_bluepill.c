// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Blue Pill glue: USART1 plus a 1 ms SysTick behind the port contract.
 * Runs on the 8 MHz internal oscillator, so no crystal or PLL setup is
 * involved; the baud divisor error stays under a percent, which the
 * bridge tolerates. Register map: RM0008. Product page:
 * https://www.st.com/en/microcontrollers-microprocessors/stm32f103c8.html
 */
#include <stdint.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"

#include "r2s_board.h"
#include "r2s_stm32_regs.h"

#ifndef R2S_WITH_RX_RING
#error "this port feeds the receive ring; build with -DR2S_WITH_RX_RING"
#endif

int main(void);

static volatile uint32_t s_ms;

#ifdef R2S_STM32_HOST_TEST
r2s_stm32_rcc_t R2S_STM32_TEST_rcc;
r2s_stm32_gpio_t R2S_STM32_TEST_gpioa;
r2s_stm32_usart_t R2S_STM32_TEST_usart1;
r2s_stm32_systick_t R2S_STM32_TEST_systick;
uint32_t R2S_STM32_TEST_nvic_iser1;
uint8_t R2S_STM32_TEST_tx[256];
uint16_t R2S_STM32_TEST_tx_count;

void r2s_stm32_test_regs_reset(void)
{
  r2s_stm32_rcc_t rcc = {0};
  r2s_stm32_gpio_t gpioa = {0};
  r2s_stm32_usart_t usart1 = {0};
  r2s_stm32_systick_t systick = {0};
  uint16_t i;

  R2S_STM32_TEST_rcc = rcc;
  R2S_STM32_TEST_gpioa = gpioa;
  R2S_STM32_TEST_usart1 = usart1;
  R2S_STM32_TEST_systick = systick;
  R2S_STM32_TEST_nvic_iser1 = 0u;
  s_ms = 0u;
  for (i = 0u; i < sizeof(R2S_STM32_TEST_tx); i++) {
    R2S_STM32_TEST_tx[i] = 0u;
  }
  R2S_STM32_TEST_tx_count = 0u;
}

void r2s_stm32_test_tick_advance(uint32_t ms)
{
  s_ms += ms;
}
#endif

/* The stack top is an address, and the table takes it as one: naming it
 * as a function designator avoids the object-to-function cast. */
#ifndef R2S_STM32_HOST_TEST
extern void _estack(void);
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
#endif

void Reset_Handler(void);
void Default_Handler(void);
void SysTick_Handler(void);
void USART1_IRQHandler(void);

/* Faults and unused interrupts wait here for the debugger. */
void Default_Handler(void)
{
  for (;; ) {
  }
}

/* Milliseconds since boot: a 32-bit aligned access is atomic on this
 * core, so the reader needs no lock. */
void SysTick_Handler(void)
{
  s_ms++;
}

/* Copies .data from flash, zeroes .bss, then runs the firmware. The host
 * test never links this: its symbols live in the linker script. */
#ifndef R2S_STM32_HOST_TEST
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
#endif

/* The core exceptions plus the 43 medium-density device interrupts. The
 * host test never links this: the stack top lives in the linker script. */
#ifndef R2S_STM32_HOST_TEST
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
  USART1_IRQHandler, /* 53: USART1 receive */
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
  Default_Handler,
};
#endif

/* Starts USART1 at 115200 8-N-1 on PA9/PA10 and the millisecond tick. */
void r2s_board_init(void)
{
  uint32_t crl;

  R2S_STM32_RCC->APB2ENR |=
    (R2S_STM32_RCC_APB2ENR_IOPAEN | R2S_STM32_RCC_APB2ENR_USART1EN);
  crl = R2S_STM32_GPIOA->CRL;
  crl &= ~((uint32_t)(R2S_STM32_GPIOA_CRL_NIBBLE_MASK <<
    R2S_STM32_GPIOA_CRL_PA9_SHIFT) |
    (uint32_t)(R2S_STM32_GPIOA_CRL_NIBBLE_MASK <<
    R2S_STM32_GPIOA_CRL_PA10_SHIFT));
  crl |= (uint32_t)(R2S_STM32_GPIOA_CRL_PA9_ALT_PP <<
    R2S_STM32_GPIOA_CRL_PA9_SHIFT) |
    (uint32_t)(R2S_STM32_GPIOA_CRL_PA10_FLOAT <<
    R2S_STM32_GPIOA_CRL_PA10_SHIFT);
  R2S_STM32_GPIOA->CRL = crl;
  R2S_STM32_USART1->BRR = R2S_STM32_USART1_BRR_VALUE;
  R2S_STM32_USART1->CR1 =
    (R2S_STM32_USART_CR1_UE | R2S_STM32_USART_CR1_TE | R2S_STM32_USART_CR1_RE);
  /* The one-deep FIFO loses bytes that arrive while the core transmits,
   * so the receive interrupt rings each byte instead of waiting for a read. */
  R2S_STM32_USART1->CR1 |= R2S_STM32_USART_CR1_RXNEIE;
  R2S_STM32_NVIC_ISER1 |= R2S_STM32_NVIC_ISER1_USART1;
  R2S_STM32_SYSTICK->LOAD = R2S_STM32_SYSTICK_RELOAD;
  R2S_STM32_SYSTICK->CTRL =
    (R2S_STM32_SYSTICK_ENABLE | R2S_STM32_SYSTICK_TICKINT);
}

/* The core provides r2s_port_read() from the ring with R2S_WITH_RX_RING,
 * so this port defines only the interrupt that feeds it. Reading DR
 * clears RXNE, which ends the drain; the SR read ahead of it clears a
 * latched overrun the same way. */
void USART1_IRQHandler(void)
{
  /* An SR read ahead of DR clears a latched overrun the same way. */
  (void)R2S_STM32_USART1->SR;
  while ((R2S_STM32_USART1->SR & R2S_STM32_USART_SR_RXNE) != 0u) {
    r2s_rx_push(r2s_stm32_usart_recv(R2S_STM32_USART1));
  }
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  uint16_t i;

  for (i = 0u; i < len; i++) {
    while ((R2S_STM32_USART1->SR & R2S_STM32_USART_SR_TXE) == 0u) {
    }
    r2s_stm32_usart_send(R2S_STM32_USART1, buf[i]);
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
