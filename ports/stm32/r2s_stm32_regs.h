// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* STM32F103 register map: the addresses and bits the Blue Pill glue
 * touches. Facts follow RM0008; only the used registers appear. */
#ifndef R2S_STM32_REGS_H
#define R2S_STM32_REGS_H

#include <stdint.h>

/* Peripheral bases: RCC and GPIOA off APB2, USART1 above them, the
 * SysTick off the core block. */
#define R2S_STM32_RCC_BASE 0x40021000u
#define R2S_STM32_GPIOA_BASE 0x40010800u
#define R2S_STM32_USART1_BASE 0x40013800u
#define R2S_STM32_SYSTICK_BASE 0xE000E010u

/* Reset and clock control: the APB2 enable the port touches, with the
 * enables ahead of it kept so the offset stays honest. */
typedef struct
{
  uint32_t RESERVED0[6];
  volatile uint32_t APB2ENR;
} r2s_stm32_rcc_t;

/* General-purpose I/O: only the low configuration register the init
 * touches; PA9 and PA10 live in its low and middle nibbles. */
typedef struct
{
  volatile uint32_t CRL;
} r2s_stm32_gpio_t;

/* USART: status, data, baud, and the first control register. */
typedef struct
{
  volatile uint32_t SR;
  volatile uint32_t DR;
  volatile uint32_t BRR;
  volatile uint32_t CR1;
} r2s_stm32_usart_t;

/* SysTick: control and reload; the port runs it from the internal
 * clock with its interrupt. */
typedef struct
{
  volatile uint32_t CTRL;
  volatile uint32_t LOAD;
} r2s_stm32_systick_t;

/* APB2 enables: GPIOA for the pins, USART1 for the port. */
#define R2S_STM32_RCC_APB2ENR_IOPAEN (1u << 2u)
#define R2S_STM32_RCC_APB2ENR_USART1EN (1u << 14u)

/* PA9 alternate push-pull at 50 MHz; PA10 floating input. */
#define R2S_STM32_GPIOA_CRL_PA9_SHIFT 4u
#define R2S_STM32_GPIOA_CRL_PA10_SHIFT 8u
#define R2S_STM32_GPIOA_CRL_PA9_ALT_PP 0xBu
#define R2S_STM32_GPIOA_CRL_PA10_FLOAT 0x4u
#define R2S_STM32_GPIOA_CRL_NIBBLE_MASK 0xFu

/* USART bits: transmit empty, receive not empty, USART, transmitter
 * and receiver on. */
#define R2S_STM32_USART_SR_TXE (1u << 7u)
#define R2S_STM32_USART_SR_RXNE (1u << 5u)
#define R2S_STM32_USART_CR1_UE (1u << 13u)
#define R2S_STM32_USART_CR1_TE (1u << 3u)
#define R2S_STM32_USART_CR1_RE (1u << 2u)
/* Receive interrupt enable: the init sets it so each byte reaches the
 * core's ring while the core transmits. */
#define R2S_STM32_USART_CR1_RXNEIE (1u << 5u)
/* NVIC set-enable for USART1: interrupt 37, so ISER1 bit 5. */
#define R2S_STM32_NVIC_ISER1_USART1 (1u << 5u)
#ifdef R2S_STM32_HOST_TEST
#define R2S_STM32_NVIC_ISER1 (R2S_STM32_TEST_nvic_iser1)
#else
#define R2S_STM32_NVIC_ISER1 (*(volatile uint32_t *)0xE000E104u)
#endif
/* 8 MHz over 16 times 115200 gives 4.34: mantissa 4, fraction 5. */
#define R2S_STM32_USART1_BRR_VALUE ((4u << 4u) | 5u)

/* SysTick enable with its interrupt: the internal clock over 8 is
 * 1 MHz, so 1000 ticks make a millisecond. */
#define R2S_STM32_SYSTICK_ENABLE (1u << 0u)
#define R2S_STM32_SYSTICK_TICKINT (1u << 1u)
#define R2S_STM32_SYSTICK_RELOAD 999u

#ifdef R2S_STM32_HOST_TEST
/* Host tests own the peripherals: the fakes below stand in for
 * settled hardware. */
extern r2s_stm32_rcc_t R2S_STM32_TEST_rcc;
extern r2s_stm32_gpio_t R2S_STM32_TEST_gpioa;
extern r2s_stm32_usart_t R2S_STM32_TEST_usart1;
extern r2s_stm32_systick_t R2S_STM32_TEST_systick;
extern uint32_t R2S_STM32_TEST_nvic_iser1;
extern uint8_t R2S_STM32_TEST_tx[256];
extern uint16_t R2S_STM32_TEST_tx_count;

#define R2S_STM32_RCC (&R2S_STM32_TEST_rcc)
#define R2S_STM32_GPIOA (&R2S_STM32_TEST_gpioa)
#define R2S_STM32_USART1 (&R2S_STM32_TEST_usart1)
#define R2S_STM32_SYSTICK (&R2S_STM32_TEST_systick)

/* Zeroes the fakes and the millisecond count, so each check starts
 * from reset values. */
void r2s_stm32_test_regs_reset(void);
/* Moves the millisecond count forward, the way that many SysTick
 * interrupts would on target. */
void r2s_stm32_test_tick_advance(uint32_t ms);
#else
#define R2S_STM32_RCC ((r2s_stm32_rcc_t *)R2S_STM32_RCC_BASE)
#define R2S_STM32_GPIOA ((r2s_stm32_gpio_t *)R2S_STM32_GPIOA_BASE)
#define R2S_STM32_USART1 ((r2s_stm32_usart_t *)R2S_STM32_USART1_BASE)
#define R2S_STM32_SYSTICK ((r2s_stm32_systick_t *)R2S_STM32_SYSTICK_BASE)
#endif

/* Sends one byte: the DR store on target, the capture buffer on host.
 * The host form lets the contract test read back the order bytes left in. */
#ifdef R2S_STM32_HOST_TEST
static inline void r2s_stm32_usart_send(r2s_stm32_usart_t *usart, uint8_t byte)
{
  usart->DR = (uint32_t)byte;
  if (R2S_STM32_TEST_tx_count < sizeof(R2S_STM32_TEST_tx)) {
    R2S_STM32_TEST_tx[R2S_STM32_TEST_tx_count] = byte;
    R2S_STM32_TEST_tx_count++;
  }
}
#else
static inline void r2s_stm32_usart_send(r2s_stm32_usart_t *usart, uint8_t byte)
{
  usart->DR = (uint32_t)byte;
}
#endif

/* Reads one byte: the DR load on both builds, which the test primes.
 * The host form also clears RXNE, the way reading DR does in hardware,
 * so a primed byte reads once and the port then reports empty. */
static inline uint8_t r2s_stm32_usart_recv(r2s_stm32_usart_t *usart)
{
  uint8_t byte = (uint8_t)usart->DR;
#ifdef R2S_STM32_HOST_TEST
  usart->SR &= (uint32_t)(~R2S_STM32_USART_SR_RXNE);
#endif
  return byte;
}

#endif
