/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/clock.h>
#include <nuttx/wdog.h>
#include <arch/chip/chip.h>

static struct wdog_s g_heartbeat;
#if defined(CONFIG_A733_VIP9000) && !defined(CONFIG_AIE_ERPC_NUTTX_OWNER)
int a733_vip9000_register(void);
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
  info[1] = 3;
#if defined(CONFIG_A733_VIP9000) && !defined(CONFIG_AIE_ERPC_NUTTX_OWNER)
  a733_vip9000_register();
#endif
  wd_start(&g_heartbeat, MSEC2TICK(1000), heartbeat, 0);
}
