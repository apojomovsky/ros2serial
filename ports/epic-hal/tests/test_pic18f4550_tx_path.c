// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

/* The PIC18F4550 glue's transmit path through the core: a frame the tx
 * module opens must reach the fake transmit register whole. Fails while
 * the port reports the one-byte register instead of blocking, because
 * the core then refuses every frame with R2S_ERR_TX_BUSY. */
#include <stdint.h>
#include <stdio.h>

#include "r2s/r2s_port.h"
#include "r2s/r2s_tx.h"
#include "r2s_pic18f4550_port.h"
#include "r2s_pic18f4550_regs.h"

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("fail line %d: %s\n", __LINE__, #cond); \
      return 1; \
    } \
  } while (0)

static int check_frame_leaves_through_the_core(void)
{
  uint16_t i;
  uint16_t bound = r2s_tx_wire_bound(20u);

  r2s_pic18f4550_test_regs_reset();
  r2s_pic18f4550_init(20000000u, 115200u);
  r2s_tx_test_reset();
  /* Twenty payload bytes need more than the one-byte register, so a
   * port that reports the register refuses the frame here. */
  CHECK(r2s_tx_begin(0x02u, 0u, 20u) == R2S_OK);
  for (i = 0u; i < 20u; i++) {
    CHECK(r2s_tx_byte((uint8_t)(i & 0xFFu)) == R2S_OK);
  }
  CHECK(r2s_tx_end() == R2S_OK);
  /* The wire image lands whole and ends on the frame delimiter. The
   * bound is an upper bound, so the image fits inside it. */
  CHECK(R2S_PIC18F4550_TEST_regs.tx_count <= bound);
  CHECK(R2S_PIC18F4550_TEST_regs.tx_count >= (uint16_t)(20u + 2u));
  CHECK(R2S_PIC18F4550_TEST_regs.tx[R2S_PIC18F4550_TEST_regs.tx_count - 1u] ==
    0x00u);
  return 0;
}

static int check_max_frame_leaves_without_busy(void)
{
  uint16_t payload = (uint16_t)(R2S_MAX_FRAME - R2S_TX_OVERHEAD);
  uint16_t bound = r2s_tx_wire_bound(payload);
  uint16_t i;

  r2s_pic18f4550_test_regs_reset();
  r2s_pic18f4550_init(20000000u, 115200u);
  r2s_tx_test_reset();
  /* The longest frame the core accepts still goes out in one pass. */
  CHECK(r2s_tx_begin(0x03u, 0u, payload) == R2S_OK);
  for (i = 0u; i < payload; i++) {
    CHECK(r2s_tx_byte((uint8_t)(i & 0xFFu)) == R2S_OK);
  }
  CHECK(r2s_tx_end() == R2S_OK);
  CHECK(R2S_PIC18F4550_TEST_regs.tx_count <= bound);
  CHECK(R2S_PIC18F4550_TEST_regs.tx_count >= (uint16_t)(payload + 2u));
  CHECK(R2S_PIC18F4550_TEST_regs.tx[R2S_PIC18F4550_TEST_regs.tx_count - 1u] ==
    0x00u);
  return 0;
}

int main(void)
{
  int rc = 0;

  rc |= check_frame_leaves_through_the_core();
  rc |= check_max_frame_leaves_without_busy();
  return rc;
}
