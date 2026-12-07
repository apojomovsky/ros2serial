// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* PIC18F4550 port: EUSART1 bytes in and out, Timer1 as the tick. The
 * serial path polls; the Timer1 overflow interrupt counts the wraps a
 * 16-bit timer cannot hold, so a long frame keeps the tick. */
#include <stdint.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_session.h"

#include "r2s_pic18f4550_port.h"
#include "r2s_pic18f4550_regs.h"

/* The instruction clock is clk_hz / 4, and Timer1 runs at 1:1, so one
 * tick of the core's R2S_TICK_HZ is that many counts. At 20 MHz a
 * millisecond is 5000 counts and a microsecond is 5, both inside the
 * 16-bit timer; the 1:8 prescaler would round a microsecond to zero. */
#define R2S_PIC18F4550_INSTRUCTION_DIVISOR 4u

/* The 8-bit SPBRG with BRGH high and BRG16 low divides the clock by 16. */
#define R2S_PIC18F4550_SPBRG_DIVISOR 16u

/* Timer1 overflow generations the interrupt has counted since init.
 * The tick pairs this with the timer, so wraps that pass between two
 * reads still move the tick instead of vanishing with the hardware. */
static volatile uint16_t s_overflow;

#ifdef R2S_PIC18F4550_HOST_TEST
r2s_pic18f4550_regs_t R2S_PIC18F4550_TEST_regs;

void r2s_pic18f4550_test_regs_reset(void)
{
  r2s_pic18f4550_regs_t regs = {0};

  R2S_PIC18F4550_TEST_regs = regs;
  s_overflow = 0u;
}

void r2s_pic18f4550_test_rx_queue(const uint8_t *bytes, uint16_t count)
{
  uint16_t i;

  R2S_PIC18F4550_TEST_regs.rx_count = count;
  R2S_PIC18F4550_TEST_regs.rx_taken = 0u;
  for (i = 0u; i < count; i++) {
    R2S_PIC18F4550_TEST_regs.rx[i] = bytes[i];
  }
}

void r2s_pic18f4550_test_timer_advance(uint32_t counts)
{
  while (counts > 0u) {
    uint32_t room = (uint32_t)0xFFFFu -
      (uint32_t)r2s_pic18f4550_tmr1_read();

    if (counts <= room) {
      r2s_pic18f4550_tmr1_write((uint16_t)(
          (uint32_t)r2s_pic18f4550_tmr1_read() + counts));
      break;
    }
    counts -= room + 1u;
    r2s_pic18f4550_tmr1_write(0u);
    r2s_pic18f4550_pir1_write((uint8_t)(r2s_pic18f4550_pir1_read() |
      R2S_PIC18F4550_PIR1_TMR1IF));
    /* The hardware runs the handler only when the whole chain lets
     * the interrupt through. */
    if (((r2s_pic18f4550_pie1_read() &
      R2S_PIC18F4550_PIE1_TMR1IE) != 0u) &&
      ((r2s_pic18f4550_intcon_read() &
      R2S_PIC18F4550_INTCON_PEIE) != 0u) &&
      ((r2s_pic18f4550_intcon_read() &
      R2S_PIC18F4550_INTCON_GIE) != 0u))
    {
      r2s_pic18f4550_timer1_isr();
    }
  }
}

#endif

void r2s_pic18f4550_timer1_isr(void)
{
  /* A latched overflow is one generation the tick has not seen yet;
   * clearing the flag keeps the next wrap visible. */
  if ((r2s_pic18f4550_pir1_read() & R2S_PIC18F4550_PIR1_TMR1IF) != 0u) {
    s_overflow++;
    r2s_pic18f4550_pir1_write((uint8_t)(r2s_pic18f4550_pir1_read() &
      (uint8_t) ~R2S_PIC18F4550_PIR1_TMR1IF));
  }
}

/* The tick the core reads. Timer1 is 16 bits, so the overflow
 * interrupt counts each wrap into s_overflow and the tick pairs that
 * generation with the timer: wraps that pass between two reads move the
 * tick instead of vanishing with the hardware. last_ext is the previous
 * pairing, elapsed the counts short of a whole tick. */
static struct
{
  uint32_t count;
  uint32_t last_ext;
  uint32_t elapsed;
  uint16_t per_tick;
} tick;

#ifdef R2S_PIC18F4550_HOST_TEST
void r2s_pic18f4550_test_tick_set(uint32_t value)
{
  uint8_t gie;
  uint16_t gen;
  uint16_t now;

  /* Pair the new count with the current hardware, the way the tick read
   * pairs a generation with its timer value, so later reads accumulate
   * from here instead of replaying the counts since init. */
  gie = (uint8_t)(r2s_pic18f4550_intcon_read() &
    R2S_PIC18F4550_INTCON_GIE);
  r2s_pic18f4550_intcon_write((uint8_t)(r2s_pic18f4550_intcon_read() &
    (uint8_t) ~R2S_PIC18F4550_INTCON_GIE));
  gen = s_overflow;
  now = r2s_pic18f4550_tmr1_read();
  if (gie != 0u) {
    r2s_pic18f4550_intcon_write((uint8_t)(r2s_pic18f4550_intcon_read() |
      R2S_PIC18F4550_INTCON_GIE));
  }
  tick.last_ext = ((uint32_t)gen << 16u) | (uint32_t)now;
  tick.elapsed = 0u;
  tick.count = value;
}
#endif

uint8_t r2s_pic18f4550_spbrg(uint32_t clk_hz, uint32_t baud)
{
  uint32_t divisor;

  if (baud == 0u) {
    return 0u;
  }
  divisor = clk_hz / (R2S_PIC18F4550_SPBRG_DIVISOR * baud);
  /* The register is 8 bits, so a divisor that does not fit reports 0
   * rather than wrapping into a wrong baud rate. */
  if (divisor == 0u || divisor > 255u) {
    return 0u;
  }
  return (uint8_t)(divisor - 1u);
}

uint16_t r2s_pic18f4550_cycles_per_tick(uint32_t clk_hz)
{
  uint32_t counts;

  if (clk_hz == 0u) {
    return 0u;
  }
  /* The divisor is widened before the multiply: on a 16-bit int target
   * (this part) the product would otherwise wrap for a tick rate between
   * 16384 and 65535, which the core accepts. */
  counts = clk_hz / ((uint32_t)R2S_PIC18F4550_INSTRUCTION_DIVISOR *
    (uint32_t)R2S_TICK_HZ);
  if (counts == 0u) {
    return 1u;
  }
  if (counts > 0xFFFFu) {
    return 0xFFFFu;
  }
  return (uint16_t)counts;
}

void r2s_pic18f4550_init(uint32_t clk_hz, uint32_t baud)
{
  /* RC6 drives the line and RC7 listens, so the UART owns both. */
  r2s_pic18f4550_trisc_write((uint8_t)((r2s_pic18f4550_trisc_read() |
    R2S_PIC18F4550_TRISC_RX) & (uint8_t) ~R2S_PIC18F4550_TRISC_TX));

  r2s_pic18f4550_spbrg_write(r2s_pic18f4550_spbrg(clk_hz, baud));
  /* Asynchronous, 8-bit, transmit on, high-speed divisor. */
  r2s_pic18f4550_txsta_write((uint8_t)(R2S_PIC18F4550_TXSTA_TXEN |
    R2S_PIC18F4550_TXSTA_BRGH));
  /* Serial port on, continuous receive on. */
  r2s_pic18f4550_rcsta_write((uint8_t)(R2S_PIC18F4550_RCSTA_SPEN |
    R2S_PIC18F4550_RCSTA_CREN));

  /* Timer1 from zero at 1:1, which is the rate the tick conversion
   * divides by. RD16 buffers the 16-bit access, so the tick reads one
   * value instead of two bytes that straddle a wrap. */
  r2s_pic18f4550_tmr1_write(0u);
  r2s_pic18f4550_pir1_write((uint8_t)(r2s_pic18f4550_pir1_read() &
    (uint8_t) ~R2S_PIC18F4550_PIR1_TMR1IF));
  r2s_pic18f4550_t1con_write((uint8_t)(R2S_PIC18F4550_T1CON_RD16 |
    R2S_PIC18F4550_T1CON_TMR1ON | R2S_PIC18F4550_T1CON_T1_1_1));
  /* The overflow interrupt counts each wrap, so a long blocking write
   * keeps every wrap instead of losing the whole ones. */
  r2s_pic18f4550_pie1_write((uint8_t)(r2s_pic18f4550_pie1_read() |
    R2S_PIC18F4550_PIE1_TMR1IE));
  r2s_pic18f4550_intcon_write((uint8_t)(r2s_pic18f4550_intcon_read() |
    R2S_PIC18F4550_INTCON_PEIE | R2S_PIC18F4550_INTCON_GIE));
  s_overflow = 0u;
  tick.count = 0u;
  tick.last_ext = 0u;
  tick.elapsed = 0u;
  tick.per_tick = r2s_pic18f4550_cycles_per_tick(clk_hz);
}

uint16_t r2s_port_read(uint8_t *buf, uint16_t max)
{
  uint16_t count = 0u;

  while (count < max) {
    if (r2s_pic18f4550_rcif() == 0u) {
      break;
    }
    /* Reading the receive register clears RCIF. An overrun latches OERR,
     * and the receiver stays deaf until CREN is cycled, so clear it here
     * rather than lose every later byte. */
    if ((r2s_pic18f4550_rcsta_read() & R2S_PIC18F4550_RCSTA_OERR) != 0u) {
      r2s_pic18f4550_rcsta_write((uint8_t)(r2s_pic18f4550_rcsta_read() &
        (uint8_t) ~R2S_PIC18F4550_RCSTA_CREN));
      r2s_pic18f4550_rcsta_write((uint8_t)(r2s_pic18f4550_rcsta_read() |
        R2S_PIC18F4550_RCSTA_CREN));
    }
    buf[count] = r2s_pic18f4550_rcreg_read();
    count++;
  }
  return count;
}

void r2s_port_write(const uint8_t *buf, uint16_t len)
{
  uint16_t i;

  for (i = 0u; i < len; i++) {
    /* The core asks tx_free() before writing, but the register empties on
     * its own schedule, so the glue still waits for it: one byte at
     * 115200 costs under 90 us of polling. */
    while (r2s_pic18f4550_txif() == 0u) {
    }
    r2s_pic18f4550_txreg_write(buf[i]);
  }
}

uint16_t r2s_port_tx_free(void)
{
  /* The write polls the transmit register for space, so the port never
   * refuses a byte: it reports 0xFFFF and the core reserves whole
   * frames, the boot HELLO included. */
  return 0xFFFFu;
}

uint32_t r2s_port_tick(void)
{
  uint8_t gie;
  uint16_t gen;
  uint16_t now;
  uint32_t ext;
  uint32_t delta;

  /* Pair one generation with its timer value: the mask keeps the
   * interrupt from counting a wrap between the two reads, and the
   * pending flag counts a wrap that beat the mask. */
  gie = (uint8_t)(r2s_pic18f4550_intcon_read() &
    R2S_PIC18F4550_INTCON_GIE);
  r2s_pic18f4550_intcon_write((uint8_t)(r2s_pic18f4550_intcon_read() &
    (uint8_t) ~R2S_PIC18F4550_INTCON_GIE));
  gen = s_overflow;
  now = r2s_pic18f4550_tmr1_read();
  if (((r2s_pic18f4550_pir1_read() & R2S_PIC18F4550_PIR1_TMR1IF) != 0u) &&
    ((r2s_pic18f4550_pie1_read() & R2S_PIC18F4550_PIE1_TMR1IE) != 0u))
  {
    gen++;
    s_overflow = gen;
    r2s_pic18f4550_pir1_write((uint8_t)(r2s_pic18f4550_pir1_read() &
      (uint8_t) ~R2S_PIC18F4550_PIR1_TMR1IF));
    now = r2s_pic18f4550_tmr1_read();
  }
  if (gie != 0u) {
    r2s_pic18f4550_intcon_write((uint8_t)(r2s_pic18f4550_intcon_read() |
      R2S_PIC18F4550_INTCON_GIE));
  }

  /* The subtraction stays correct across the 32-bit wrap, so the tick
   * wraps at 2^32 as the core expects. */
  ext = ((uint32_t)gen << 16u) | (uint32_t)now;
  delta = ext - tick.last_ext;
  tick.last_ext = ext;
  if (tick.per_tick == 0u) {
    return tick.count;
  }
  tick.elapsed += delta;
  while (tick.elapsed >= tick.per_tick) {
    tick.elapsed -= tick.per_tick;
    tick.count++;
  }
  return tick.count;
}

#ifndef R2S_PIC18F4550_HOST_TEST
/* High-priority vector: the overflow is the only interrupt this glue
 * enables. XC8 spells the vector __interrupt(high_priority). */
void __interrupt(high_priority) r2s_pic18f4550_high_isr(void)
{
  r2s_pic18f4550_timer1_isr();
}
#endif
