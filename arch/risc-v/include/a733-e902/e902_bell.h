/* SPDX-License-Identifier: Apache-2.0 */
#ifndef E902_BELL_H
#define E902_BELL_H
#include <nuttx/irq.h>
#define E902_IRQ_MSGBOX (RISCV_IRQ_ASYNC + 39)
int e902_bell_attach(unsigned ch, xcpt_t callback, void *arg);
void e902_console_initialize(void);
#endif
