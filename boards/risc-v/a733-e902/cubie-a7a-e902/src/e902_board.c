/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <stdint.h>
#include <sys/mount.h>

void board_initialize(void) {}

void board_late_initialize(void)
{
  mount(NULL, "/proc", "procfs", 0, NULL);
  ((volatile uint32_t *)0x40033000)[1] = 3;
}
