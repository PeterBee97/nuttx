/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <errno.h>
#include <nuttx/irq.h>
#include <nuttx/board.h>
#include <arch/syscall.h>

#ifdef CONFIG_A733_REMOTEPROC
int board_power_off(int status)
{
  struct arm64_smccc_res result;
  irqstate_t flags = up_irq_save();

  /* BOARDIOC_POWEROFF already flushed the data cache. This is CPU_OFF,
   * never SYSTEM_OFF or SYSTEM_RESET: Linux and the board remain running.
   */
  arm64_smccc_smc(0x84000002, 0, 0, 0, 0, 0, 0, 0, &result);
  up_irq_restore(flags);
  return result.a0 == -1 ? -ENOTSUP : -EIO;
}
#endif
