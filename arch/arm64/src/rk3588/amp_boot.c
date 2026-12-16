/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <arch/chip/chip.h>
#include "arm64_arch.h"
#include "arm64_internal.h"
#include "arm64_mmu.h"

static const struct arm_mmu_region g_regions[] =
{
  MMU_REGION_FLAT_ENTRY("GIC", 0xfe600000, 0x200000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
#ifdef CONFIG_ROCK5C_RKNPU
  MMU_REGION_FLAT_ENTRY("RKNPU", 0xfdab0000, 0x10000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("RK3588_PMU", 0xfd8d8000, 0x1000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("RK3588_CRU", 0xfd7c0000, 0x5c000,
                       MT_DEVICE_NGNRNE | MT_RW | MT_NS),
#endif
  MMU_REGION_FLAT_ENTRY("PRIVATE", CONFIG_RAM_START, CONFIG_RAM_SIZE,
                       MT_NORMAL | MT_RW | MT_NS),
  MMU_REGION_FLAT_ENTRY("SHARED", AMP_SHARED_BASE, AMP_SHARED_SIZE,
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
  info[0] = AMP_MAGIC;
  info[1] = 1;
  info[2] = read_sysreg(mpidr_el1);
  info[3] = read_sysreg(midr_el1);
  info[6] = read_sysreg(CurrentEL);
  UP_DSB();
  arm64_mmu_init(true);
  info[1] = 2;
  UP_DSB();
}
