// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* Minimal CMake example firmware: the generated pair on an ATmega328P at
 * 16 MHz, publishing battery and counting cmd_vel frames. Receive runs
 * through the RX-complete interrupt into the core ring, since a publish
 * busy-waits on the transmitter while host bytes keep arriving. */
#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdint.h>

#include "r2s/r2s.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_rx.h"
#include "r2s/r2s_session.h"
#include "r2s_generated.h"

/* 115200 baud from the 16 MHz crystal: the divisor truncates, keeping the
 * rate error under a percent, which the bridge tolerates. */
#define UBRR_VALUE (16000000UL / 16UL / 115200UL - 1UL)

/* Timer0 compare value for a 1 ms tick: 16 MHz / 64 / 250. */
#define TIMER0_TOP 249u

/* Milliseconds since boot, advanced by the Timer0 compare interrupt. */
static volatile uint32_t s_ms;

/* Timer0 compare interrupt: the firmware's millisecond source. */
ISR(TIMER0_COMPA_vect)
{
    s_ms++;
}

/* Starts UART0 at 115200 8-N-1 and the millisecond tick. */
static void hardware_init(void)
{
  UBRR0 = (uint16_t)UBRR_VALUE;
  UCSR0B = (uint8_t)((1 << RXEN0) | (1 << TXEN0));
#ifdef R2S_WITH_RX_RING
  UCSR0B |= (uint8_t)(1 << RXCIE0);
#endif
  UCSR0C = (uint8_t)((1 << UCSZ01) | (1 << UCSZ00));
  TCCR0A = (uint8_t)(1 << WGM01);
  TCCR0B = (uint8_t)((1 << CS01) | (1 << CS00));
  OCR0A = (uint8_t)TIMER0_TOP;
  TIMSK0 = (uint8_t)(1 << OCIE0A);
  sei();
}

#ifdef R2S_WITH_RX_RING
/* The UART holds two bytes and a publish busy-waits on the transmitter,
 * so bytes arriving mid-publish would overrun a polled reader. The
 * interrupt pushes each byte into the core ring, which r2s_spin_some()
 * drains, so no transmit window loses a receive byte. Parts with several
 * USARTs number their vectors, so the name follows the part and the same
 * source builds for the Uno and the Mega. */
#ifdef USART0_RX_vect
ISR(USART0_RX_vect)
#else
ISR(USART_RX_vect)
#endif
{
  r2s_rx_push(UDR0);
}
#else
/* Host test builds compile without the ring, so the port polls UDR0. */
uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
  uint16_t count = 0u;

  while (count < max && (UCSR0A & (uint8_t)(1 << RXC0)) != 0u) {
    buf[count] = UDR0;
    count++;
  }
  return count;
}
#endif

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  uint16_t i;

  for (i = 0u; i < len; i++) {
    while ((UCSR0A & (uint8_t)(1 << UDRE0)) == 0u) {
    }
    UDR0 = buf[i];
  }
}

/* The write above polls for space, so it never refuses a byte. */
uint16_t r2s_port_tx_free(void)
{
  return 0xFFFFu;
}

/* The tick as milliseconds: read with interrupts off, since a 32-bit load
 * on AVR runs as four 8-bit loads that an interrupt could split. */
uint32_t r2s_port_tick(void)
{
  uint8_t flags = SREG;
  uint32_t now;

  cli();
  now = s_ms;
  SREG = flags;
  return now;
}

static uint32_t s_cmd_vel_count;

/* Handles cmd_vel; dispatch calls it from r2s_spin_some(). */
void r2s_on_cmd_vel(const geometry_msgs__msg__Twist *msg)
{
  (void)msg;
  s_cmd_vel_count++;
}

static uint32_t s_last_pub;
static uint32_t s_sent;

/* One loop step, broken out so the host test drives it directly. */
void loop_once(void);

/* An example publishes a fresh reading, so a missed interval is dropped,
 * not replayed: the deadline moves one period per publish and resyncs to
 * now when more than one period late, and the offline branch resets it
 * the same way. A stall then skips its frames instead of bursting them;
 * the posix test firmware owes every tick, which its count needs. */
void loop_once(void)
{
  uint32_t now;

  r2s_spin_some();
  now = r2s_port_tick();
  if (r2s_connected() == 0u) {
    s_last_pub = now;
    return;
  }
  if ((uint32_t)(now - s_last_pub) >= 100u) {
    std_msgs__msg__Float32 msg;

    msg.data = (float)s_sent;
    if (r2s_publish_battery(&msg) == R2S_OK) {
      s_sent++;
      s_last_pub += 100u;
      if ((uint32_t)(now - s_last_pub) >= 100u) {
        s_last_pub = now;
      }
    }
  }
}

int main(void)
{
  hardware_init();
  if (r2s_session_configure("hello_cmake", r2s_topics, R2S_TOPIC_COUNT) != R2S_OK) {
    return 1;
  }
  r2s_init();
  s_last_pub = r2s_port_tick();
  for (;; ) {
    loop_once();
  }
}
