/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <arch/chip/chip.h>
#include "arm64_arch.h"
#include "arm64_internal.h"
#include "arm64_mmu.h"
#ifdef CONFIG_A733_VIP9000
#include <arch/board/a733_npu_package.h>
_Static_assert(CONFIG_RAM_SIZE == 0x6000000,
               "VIP9000 requires 96 MiB private RAM and 30 MiB DMA");
#endif
static const struct arm_mmu_region g_regions[] =
{
  MMU_REGION_FLAT_ENTRY("GIC", 0x03400000, 0x200000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
#ifdef CONFIG_A733_E902_IPC
  MMU_REGION_FLAT_ENTRY("E902-SHARED", 0x6f000, 0x4000,
                       MT_NORMAL_NC | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("ARM-MSGBOX", 0x03004000, 0x1000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("E902-MSGBOX", 0x07094000, 0x1000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
#endif
#ifdef CONFIG_A733_VIP9000
  MMU_REGION_FLAT_ENTRY("NPU", 0x03600000, 0x1000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("PRIVATE", CONFIG_RAM_START, 0x6000000,
                       MT_NORMAL | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("NPU-DMA", A733_NPU_POOL_BASE, 0x1e00000,
                       MT_NORMAL_NC | MT_RW | MT_NS),
#else
  MMU_REGION_FLAT_ENTRY("PRIVATE", CONFIG_RAM_START, 0x7e00000,
                       MT_NORMAL | MT_RW | MT_NS),
#endif
  MMU_REGION_FLAT_ENTRY("SHARED", AMP_SHARED_BASE, 0x200000,
                       MT_NORMAL_NC | MT_RW | MT_NS)
};
const struct arm_mmu_config g_mmu_config =
{
  .num_regions = nitems(g_regions),
  .mmu_regions = g_regions
};
void arm64_el_init(void)
{
}
void arm64_chip_boot(void)
{
  volatile uint32_t *info = (void *)AMP_SHARED_BASE;
  info[0] = 0x4137334e;
  info[1] = 1;
  info[2] = read_sysreg(mpidr_el1);
  info[3] = read_sysreg(midr_el1);
  info[6] = read_sysreg(CurrentEL);
#ifdef CONFIG_A733_VIP9000
  info[7] = A733_NPU_MAGIC;
  info[8] = A733_NPU_POOL_BASE;
  info[9] = A733_NPU_POOL_SIZE;
#endif
  UP_DSB();
  arm64_mmu_init(true);
  info[1] = 2;
  UP_DSB();
}
