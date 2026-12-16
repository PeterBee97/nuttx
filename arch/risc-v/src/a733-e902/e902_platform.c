/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/irq.h>
#include <nuttx/arch.h>
#include <nuttx/timers/arch_alarm.h>
#include <arch/irq.h>
#include "riscv_internal.h"
#include "riscv_mtimer.h"
#include <arch/chip/e902_bell.h>

#define MAILBOX ((volatile uint32_t *)0x40033000)
#define CLIC_IE(id) (*(volatile uint8_t *)(0xe0801001 + 4 * (id)))
#define CLIC_ATTR(id) (*(volatile uint8_t *)(0xe0801002 + 4 * (id)))
#define CLIC_CTL(id) (*(volatile uint8_t *)(0xe0801003 + 4 * (id)))
#define REG(a) (*(volatile uint32_t *)(a))
#define MSGBOX 0x07094000

static xcpt_t callbacks[2];
static void *arguments[2];

static int msgbox_interrupt(int irq, void *ctx, void *arg)
{
  (void)arg;
  MAILBOX[3]++;
  for (unsigned ch = 0; ch < 2; ch++)
    {
      if (!(REG(MSGBOX + 0x24) & (1u << (ch * 2))))
        {
          continue;
        }
      while (REG(MSGBOX + 0x60 + ch * 4))
        {
          (void)REG(MSGBOX + 0x70 + ch * 4);
        }
      REG(MSGBOX + 0x24) = 1u << (ch * 2);
      __asm__ volatile("fence iorw, iorw" ::: "memory");
      if (callbacks[ch])
        {
          callbacks[ch](irq, ctx, arguments[ch]);
        }
    }
  return 0;
}

int e902_bell_attach(unsigned ch, xcpt_t callback, void *arg)
{
  if (ch >= 2) return -1;
  irqstate_t flags = up_irq_save();
  REG(MSGBOX + 0x20) &= ~(1u << (ch * 2));
  while (REG(MSGBOX + 0x60 + ch * 4))
    (void)REG(MSGBOX + 0x70 + ch * 4);
  REG(MSGBOX + 0x24) = 1u << (ch * 2);
  callbacks[ch] = callback;
  arguments[ch] = arg;
  if (callback) REG(MSGBOX + 0x20) |= 1u << (ch * 2);
  up_irq_restore(flags);
  return 0;
}

void up_irqinitialize(void)
{
  WRITE_CSR(CSR_IE, 0);
  for (unsigned id = 0; id < 80; id++)
    {
      CLIC_IE(id) = 0;
      CLIC_ATTR(id) = 0;
      CLIC_CTL(id) = 0x80;
    }
  riscv_exception_attach();
  REG(MSGBOX + 0x20) = 0;
  REG(MSGBOX + 0x30) = 0;
  for (unsigned ch = 0; ch < 4; ch++)
    while (REG(MSGBOX + 0x60 + ch * 4))
      (void)REG(MSGBOX + 0x70 + ch * 4);
  REG(MSGBOX + 0x24) = 0x55;
  REG(MSGBOX + 0x34) = 0xaa;
  irq_attach(E902_IRQ_MSGBOX, msgbox_interrupt, NULL);
  up_enable_irq(E902_IRQ_MSGBOX);
  up_irq_enable();
}

irqstate_t up_irq_enable(void)
{
  return READ_AND_SET_CSR(CSR_STATUS, STATUS_IE);
}

void up_enable_irq(int irq)
{
  if (irq >= RISCV_IRQ_ASYNC && irq < NR_IRQS)
    CLIC_IE(irq - RISCV_IRQ_ASYNC) = 1;
}

void up_disable_irq(int irq)
{
  if (irq >= RISCV_IRQ_ASYNC && irq < NR_IRQS)
    CLIC_IE(irq - RISCV_IRQ_ASYNC) = 0;
}

uintreg_t *e902_dispatch(uintreg_t cause, uintreg_t *regs)
{
  int irq = cause & 0xfff;
  MAILBOX[11] = cause;
  if (cause & RISCV_IRQ_BIT)
    {
      if (irq == 7) MAILBOX[2]++;
      irq += RISCV_IRQ_ASYNC;
    }
  else if (irq != RISCV_IRQ_ECALLM)
    {
      MAILBOX[1] = 0xdead0000 | irq;
      MAILBOX[8] = regs[REG_EPC];
      MAILBOX[9] = READ_CSR(CSR_TVAL);
    }
  return riscv_doirq(irq, regs);
}

void up_timer_initialize(void)
{
  struct oneshot_lowerhalf_s *lower =
    riscv_mtimer_initialize(0xe000bff8, 0xe0004000,
                           RISCV_IRQ_MTIMER, CONFIG_A733_E902_TIMER_FREQ);
  up_alarm_set_lowerhalf(lower);
}
