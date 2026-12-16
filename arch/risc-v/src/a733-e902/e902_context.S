#include <nuttx/config.h>
#include <arch/irq.h>
  .section .text
  .macro save_e902 base
  sw ra, REG_X1(\base)
  sw gp, REG_X3(\base)
  sw tp, REG_X4(\base)
  sw t0, REG_X5(\base)
  sw t1, REG_X6(\base)
  sw t2, REG_X7(\base)
  sw s0, REG_X8(\base)
  sw s1, REG_X9(\base)
  sw a0, REG_X10(\base)
  sw a1, REG_X11(\base)
  sw a2, REG_X12(\base)
  sw a3, REG_X13(\base)
  sw a4, REG_X14(\base)
  sw a5, REG_X15(\base)
  .endm
  .global exception_common
  .balign 64
exception_common:
  addi sp, sp, -144
  save_e902 sp
  addi t0, sp, 144
  sw t0, REG_SP(sp)
  csrr t0, mepc
  sw t0, REG_EPC(sp)
  csrr t0, mstatus
  sw t0, REG_INT_CTX(sp)
  csrr a0, mcause
  mv a1, sp
  call e902_dispatch
  mv sp, a0
  lw t0, REG_EPC(sp)
  csrw mepc, t0
  lw t0, REG_INT_CTX(sp)
  csrw mstatus, t0
  lw ra, REG_X1(sp)
  .option push
  .option norelax
  la gp, __global_pointer$
  .option pop
  lw tp, REG_X4(sp)
  lw t0, REG_X5(sp)
  lw t1, REG_X6(sp)
  lw t2, REG_X7(sp)
  lw s0, REG_X8(sp)
  lw s1, REG_X9(sp)
  lw a0, REG_X10(sp)
  lw a1, REG_X11(sp)
  lw a2, REG_X12(sp)
  lw a3, REG_X13(sp)
  lw a4, REG_X14(sp)
  lw a5, REG_X15(sp)
  lw sp, REG_SP(sp)
  mret
  .global up_saveusercontext
up_saveusercontext:
  save_e902 a0
  sw sp, REG_SP(a0)
  sw ra, REG_EPC(a0)
  csrr a1, mstatus
  sw a1, REG_INT_CTX(a0)
  li a0, 0
  ret
