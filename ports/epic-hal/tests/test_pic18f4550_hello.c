// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The PIC18F4550 boot HELLO through the core: r2s_init() on the
 * host-test build puts the flush delimiter and one complete HELLO on
 * the fake transmit register. Fails while the port reports the
 * one-byte register, because the core then sends only the flush and
 * refuses the HELLO with R2S_ERR_TX_BUSY. */
#include <stdint.h>
#include <stdio.h>

#include "r2s/r2s.h"
#include "r2s/r2s_port.h"
#include "r2s/r2s_session.h"
#include "r2s/r2s_tx.h"
#include "r2s_pic18f4550_port.h"
#include "r2s_pic18f4550_regs.h"

/* The HELLO payload for node "demo" with no topics: 17 fixed bytes,
 * one varint length byte and the four name bytes, the same sum the
 * session bind checks before it announces. */
#define HELLO_PAYLOAD_LEN 22u

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

static int check_init_puts_a_complete_hello(void)
{
  uint16_t bound = r2s_tx_wire_bound(HELLO_PAYLOAD_LEN);

  r2s_pic18f4550_test_regs_reset();
  r2s_pic18f4550_init(20000000u, 115200u);
  CHECK(r2s_session_configure_ram("demo", NULL, 0u) == R2S_OK);
  r2s_init();
  /* One flush delimiter ahead of the HELLO, both whole. */
  CHECK(R2S_PIC18F4550_TEST_regs.tx_count == (uint16_t)(1u + bound));
  CHECK(R2S_PIC18F4550_TEST_regs.tx[0] == 0x00u);
  CHECK(R2S_PIC18F4550_TEST_regs.tx[bound] == 0x00u);
  return 0;
}

int main(void)
{
  return check_init_puts_a_complete_hello();
}
