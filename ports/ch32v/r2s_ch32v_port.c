// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* ch32v port: the core's port contract over USART1 (PD5/PD6) with the
 * SysTick as the millisecond source. Reception runs through the core's
 * ring, fed from the USART1 interrupt below. Startup, clock init and the
 * register map come from the vendored ch32fun base. */
#include <stdint.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"

#include "r2s_ch32v_port.h"

#ifndef R2S_WITH_RX_RING
#error "this port feeds the receive ring; build with -DR2S_WITH_RX_RING"
#endif

/* Millisecond tick state: the last count seen, the accumulated tick, and
 * the leftover counts short of a millisecond. The target zeroes these at
 * boot with .bss; the host reset below does the same for each check. */
static uint32_t s_tick_last;
static uint32_t s_tick_ms;
static uint32_t s_tick_frac;

#ifdef R2S_CH32V_HOST_TEST
USART_TypeDef R2S_CH32V_TEST_usart1;
GPIO_TypeDef R2S_CH32V_TEST_gpiod;
RCC_TypeDef R2S_CH32V_TEST_rcc;
SysTick_Type R2S_CH32V_TEST_stk;
PFIC_Type R2S_CH32V_TEST_pfic;
uint8_t R2S_CH32V_TEST_tx[256];
uint16_t R2S_CH32V_TEST_tx_count;

void r2s_ch32v_test_regs_reset(void)
{
  USART_TypeDef usart1 = {0};
  RCC_TypeDef rcc = {0};
  SysTick_Type stk = {0};
  uint16_t i;

  /* The GPIO input register and the PFIC status arrays are read-only, so
   * the reset names each writable field instead of assigning structs. */
  R2S_CH32V_TEST_usart1 = usart1;
  R2S_CH32V_TEST_gpiod.CFGLR = 0u;
  R2S_CH32V_TEST_gpiod.CFGHR = 0u;
  R2S_CH32V_TEST_gpiod.OUTDR = 0u;
  R2S_CH32V_TEST_gpiod.BSHR = 0u;
  R2S_CH32V_TEST_gpiod.BCR = 0u;
  R2S_CH32V_TEST_gpiod.LCKR = 0u;
  R2S_CH32V_TEST_rcc = rcc;
  R2S_CH32V_TEST_stk = stk;
  for (i = 0u; i < 8u; i++) {
    R2S_CH32V_TEST_pfic.IENR[i] = 0u;
  }
  s_tick_last = 0u;
  s_tick_ms = 0u;
  s_tick_frac = 0u;
  for (i = 0u; i < sizeof(R2S_CH32V_TEST_tx); i++) {
    R2S_CH32V_TEST_tx[i] = 0u;
  }
  R2S_CH32V_TEST_tx_count = 0u;
}
#endif

/* Sends one byte: the DATAR store on target, the capture buffer on host.
 * The host form lets the contract test read back the order bytes left in. */
static inline void r2s_ch32v_usart_send(USART_TypeDef *usart, uint8_t byte)
{
  usart->DATAR = (uint32_t)byte;
#ifdef R2S_CH32V_HOST_TEST
  if (R2S_CH32V_TEST_tx_count < sizeof(R2S_CH32V_TEST_tx)) {
    R2S_CH32V_TEST_tx[R2S_CH32V_TEST_tx_count] = byte;
    R2S_CH32V_TEST_tx_count++;
  }
#endif
}

/* Reads one byte: the DATAR load on both builds, which the test primes.
 * The host form also clears RXNE, the way reading DATAR does in hardware,
 * so a primed byte reads once and the port then reports empty. */
static inline uint8_t r2s_ch32v_usart_recv(USART_TypeDef *usart)
{
  uint8_t byte = (uint8_t)usart->DATAR;
#ifdef R2S_CH32V_HOST_TEST
  usart->STATR &= (uint32_t)(~USART_FLAG_RXNE);
#endif
  return byte;
}

void r2s_ch32v_init(uint32_t hclk_hz, uint32_t baud)
{
  uint32_t cfglr;

  /* GPIOD for the pins and USART1 itself leave reset together. */
  RCC->APB2PCENR |= (RCC_APB2Periph_GPIOD | RCC_APB2Periph_USART1);

  /* PD5 alternate push-pull, PD6 floating input: the default mapping. */
  cfglr = GPIOD->CFGLR;
  cfglr &= ~((uint32_t)(0xFu << (4u * 5u)));
  cfglr |= (uint32_t)((GPIO_Speed_10MHz | GPIO_CNF_OUT_PP_AF) << (4u * 5u));
  cfglr &= ~((uint32_t)(0xFu << (4u * 6u)));
  cfglr |= (uint32_t)(GPIO_CNF_IN_FLOATING << (4u * 6u));
  GPIOD->CFGLR = cfglr;

  /* 8-N-1 with transmitter and receiver on, then the divisor. */
  USART1->CTLR1 = (uint32_t)(USART_WordLength_8b | USART_Parity_No |
    USART_Mode_Tx | USART_Mode_Rx);
  USART1->CTLR2 = (uint32_t)USART_StopBits_1;
  USART1->CTLR3 = (uint32_t)USART_HardwareFlowControl_None;
  USART1->BRR = r2s_ch32v_brr(hclk_hz, baud);
  USART1->CTLR1 |= (uint32_t)CTLR1_UE_Set;
  /* The one-deep FIFO loses bytes that arrive while the core transmits,
   * so the USART1 interrupt rings each byte instead of waiting for a read. */
  USART1->CTLR1 |= (uint32_t)USART_CTLR1_RXNEIE;
  /* The PFIC enable words are write-1-to-set: one bit for interrupt 32.
   * Written directly instead of NVIC_EnableIRQ() because that helper is
   * a header inline, expanded at the include before the host-test redirect. */
  PFIC->IENR[USART1_IRQn >> 5u] = (uint32_t)(1u << (USART1_IRQn & 0x1Fu));

  /* Free-running at HCLK/8: the tick reads CNT with no interrupt. The
   * startup already runs at this setting; the write keeps the host test
   * honest, which calls the init without a startup. */
  SysTick->CTLR = (uint32_t)SYSTICK_CTLR_STE;
}

/* The core provides r2s_port_read() from the ring with R2S_WITH_RX_RING,
 * so this port defines only the interrupt that feeds it. */
void R2S_CH32V_INTERRUPT USART1_IRQHandler(void)
{
  while ((USART1->STATR & USART_FLAG_RXNE) != 0u) {
    r2s_rx_push(r2s_ch32v_usart_recv(USART1));
  }
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  uint16_t i;

  for (i = 0u; i < len; i++) {
    while ((USART1->STATR & USART_FLAG_TXE) == 0u) {
    }
    r2s_ch32v_usart_send(USART1, buf[i]);
  }
}

/* The write above polls for space, so it never refuses a byte. */
uint16_t r2s_port_tx_free(void)
{
  return 0xFFFFu;
}

uint32_t r2s_port_tick(void)
{
  uint32_t now = SysTick->CNT;
  uint32_t delta = now - s_tick_last;
  uint32_t frac;

  /* The raw count wraps every 715827 ms, so the tick accumulates count
   * differences instead of converting the raw count. The subtraction
   * stays correct across the wrap, and the 32-bit tick wraps at 2^32. */
  s_tick_last = now;
  s_tick_ms += r2s_ch32v_ms(delta, R2S_CH32V_CNT_PER_MS);
  frac = s_tick_frac + (delta % R2S_CH32V_CNT_PER_MS);
  if (frac >= R2S_CH32V_CNT_PER_MS) {
    frac -= R2S_CH32V_CNT_PER_MS;
    s_tick_ms++;
  }
  s_tick_frac = frac;
  return s_tick_ms;
}
