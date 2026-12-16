/* SPDX-License-Identifier: Apache-2.0 */
#ifndef A733_NPU_PACKAGE_H
#define A733_NPU_PACKAGE_H
#include <stdint.h>

#define A733_NPU_POOL_BASE (CONFIG_RAM_START + 0x06000000u)
#define A733_NPU_POOL_SIZE 0x01e00000u
#define A733_NPU_MAGIC     0x39504956u
#define A733_NPU_MAX_BUFS  32
#define A733_NPU_CONTROL   0x8000
#define A733_NPU_AUX       (A733_NPU_POOL_SIZE - 0x40000)

struct a733_npu_buffer
{
  uint32_t address;
  uint32_t offset;
  uint32_t size;
  uint32_t flags;
};

struct a733_npu_package
{
  uint32_t magic;
  uint32_t version;
  uint32_t bytes;
  uint32_t count;
  uint32_t command;
  uint32_t command_bytes;
  uint32_t chip;
  uint32_t revision;
  struct a733_npu_buffer buffers[A733_NPU_MAX_BUFS];
};

/* A host lease precedes access. Only RELEASED permits normal power teardown. */
enum a733_npu_owner
{
  A733_NPU_IDLE,
  A733_NPU_HOST,
  A733_NPU_RUNNING,
  A733_NPU_DONE,
  A733_NPU_RELEASED
};

struct a733_npu_control
{
  volatile uint32_t owner;
  volatile uint32_t status;
  volatile uint32_t irq;
  volatile uint32_t cycles;
  volatile uint32_t elapsed_us;
};
#endif
