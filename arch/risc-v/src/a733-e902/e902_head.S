#include <nuttx/config.h>
  .section .start,"ax"
  .global __start
__start:
  csrw mie, zero
  csrci mstatus, 8
  la sp, _ebss
  li t0, CONFIG_IDLETHREAD_STACKSIZE
  add sp, sp, t0
  .option push
  .option norelax
  la gp, __global_pointer$
  .option pop
  la t0, __trap_vec
  ori t0, t0, 3
  csrw mtvec, t0
  la t0, _sbss
  la t1, _ebss
1:
  bgeu t0, t1, 2f
  sw zero, 0(t0)
  addi t0, t0, 4
  j 1b
2:
  li t0, 0x40033000
  li t1, 0x4e555458
  sw t1, 0(t0)
  li t1, 1
  sw t1, 4(t0)
  call nx_start
3:
  j 3b
