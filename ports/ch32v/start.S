/* CH32V003 reset: stack, trap table, BSS and data, then main.
 * QingKe V2A enters here from the flash base; the trap table below vectors
 * the USART1 receive interrupt to the port, and every other trap parks in
 * one loop. */
  .section .text.Reset_Handler, "ax"
  .global Reset_Handler
  .type Reset_Handler, @function
Reset_Handler:
  .option push
  .option norelax
  la gp, __global_pointer$
  .option pop
  la sp, _estack
  /* The CSR control below needs the extension named on old drivers. */
  .option arch, +zicsr
  /* Machine mode with global interrupts on: no source is enabled until
   * the port init sets RXNEIE and the PFIC line, so nothing fires early. */
  li a0, 0x1880
  csrw mstatus, a0
  li a0, 0x88
  csrs mstatus, a0
  /* Vectored through the table below: the QingKe core loads the handler
   * address from entry N for interrupt N (mtvec MODE=3). */
  la a0, r2s_ch32v_vectors
  ori a0, a0, 3
  csrw mtvec, a0
  /* Clear BSS. */
  la a0, _sbss
  la a1, _ebss
  li a2, 0
  bge a0, a1, 2f
1:
  sw a2, 0(a0)
  addi a0, a0, 4
  blt a0, a1, 1b
2:
  /* Copy initialized data from flash to RAM. */
  la a0, _data_lma
  la a1, _data_vma
  la a2, _edata
1:
  beq a1, a2, 2f
  lw a3, 0(a0)
  sw a3, 0(a1)
  addi a0, a0, 4
  addi a1, a1, 4
  bne a1, a2, 1b
2:
  call main
  /* main never returns; a return parks beside the traps. */
  j trap_park
trap_park:
  j trap_park

/* Trap table: one handler address per interrupt, with USART1 at 32 and
 * every other entry parking beside the traps, so a stray source waits
 * for the debugger instead of jumping somewhere unmapped. */
  .balign 4
r2s_ch32v_vectors:
  .word trap_park            /* 0: reserved */
  .rept 31
  .word trap_park            /* 1 to 31: exceptions and lower interrupts */
  .endr
  .word USART1_IRQHandler    /* 32: USART1 receive */
  .rept 6
  .word trap_park            /* 33 to 38: the remaining device interrupts */
  .endr
  .size Reset_Handler, .-Reset_Handler
