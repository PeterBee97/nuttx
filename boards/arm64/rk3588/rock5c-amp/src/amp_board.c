/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <stdint.h>
#include <errno.h>
#include <syslog.h>
#include <nuttx/arch.h>
#include <nuttx/board.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/wdog.h>
#include <nuttx/fs/fs.h>
#include <arch/chip/chip.h>
#include <arch/syscall.h>

static struct wdog_s g_heartbeat;
#ifdef CONFIG_ROCK5C_RKNPU
int rock5c_rknpu_initialize(void);
#endif

static void heartbeat(wdparm_t arg)
{
  volatile uint32_t *info = (void *)AMP_SHARED_BASE;
  info[4]++;
  info[5] = clock_systime_ticks();
  wd_start(&g_heartbeat, MSEC2TICK(1000), heartbeat, 0);
}

void board_late_initialize(void)
{
  volatile uint32_t *info = (void *)AMP_SHARED_BASE;
#ifdef CONFIG_FS_PROCFS
  int ret = nx_mount(NULL, "/proc", "procfs", 0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "procfs mount failed: %d\n", ret);
    }
#endif
  info[1] = 3;
  wd_start(&g_heartbeat, MSEC2TICK(1000), heartbeat, 0);
#ifdef CONFIG_ROCK5C_RKNPU
  int npu_ret = rock5c_rknpu_initialize();
  if (npu_ret < 0) syslog(LOG_ERR, "RKNPU registration failed: %d\n", npu_ret);
#endif
}

int board_power_off(int status)
{
  struct arm64_smccc_res result;
  irqstate_t flags = up_irq_save();
  volatile uint32_t *info = (void *)AMP_SHARED_BASE;
  info[1] = 4;
  UP_DSB();
  /* Stop this A55 only. BOARDIOC_POWEROFF flushes cached private RAM. */
  arm64_smccc_smc(0x84000002, 0, 0, 0, 0, 0, 0, 0, &result);
  up_irq_restore(flags);
  return result.a0 == -1 ? -ENOTSUP : -EIO;
}
