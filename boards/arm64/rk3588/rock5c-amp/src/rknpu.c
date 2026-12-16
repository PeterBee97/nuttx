/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/clock.h>
#include <nuttx/aie/ai_engine.h>
#include <errno.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>
#include "arm64_arch.h"
#include "rknpu_plan.h"

#define NPU_BASE 0xfdab0000UL
#define NPU_IRQ 142
#define GICD 0xfe600000UL
#define ROUTER (GICD + 0x6000 + 8 * NPU_IRQ)

struct rock5c_npu {
  struct aie_lowerhalf_s lower;
  struct rknpu_lease lease;
  struct rknpu_plan plan;
  struct rknpu_result result;
  sem_t done;
  uint64_t router;
  uint32_t next;
  bool loaded, fed, running, poisoned, enabled;
};
static struct rock5c_npu g_npu;

static uint64_t now_ns(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static uint32_t fuzz(uint32_t status)
{
  uint32_t result = 0;
  unsigned shift;
  for (shift = 0; shift < 12; shift += 2)
    if (status & (3U << shift)) result |= 3U << shift;
  return result;
}

static int npu_irq(int irq, void *context, void *arg)
{
  struct rock5c_npu *n = arg;
  uint32_t status = getreg32(NPU_BASE + 0x28);
  putreg32(0x1ffff, NPU_BASE + 0x24);
  UP_DSB();
  n->result.irqs++;
  if (n->running)
    {
      n->result.status = status;
      n->result.task_counter = getreg32(NPU_BASE + 0x3c) & 0xfff;
      n->running = false;
      nxsem_post(&n->done);
    }
  return 0;
}

static int load(struct aie_lowerhalf_s *lower, uintptr_t arg)
{
  struct rock5c_npu *n = (void *)lower;
  const struct rknpu_lease *lease = (void *)arg;
  if (!lease || lease->abi != RKNPU_PLAN_ABI || !lease->epoch ||
      !lease->command_size || !lease->task_size ||
      lease->command_size > UINT32_MAX - lease->command_base ||
      lease->task_size > UINT32_MAX - lease->task_base) return -EINVAL;
  if (n->loaded || n->poisoned) return -EBUSY;
  n->lease = *lease;
  n->next = 1;
  n->fed = false;
  n->router = getreg64(ROUTER);
  n->enabled = !!(getreg32(GICD + 0x100 + 4 * (NPU_IRQ / 32)) &
                 (1U << (NPU_IRQ % 32)));
  /* The Linux controller has acquired power and pinned domain 0 beforehand. */
  putreg32(0x1ffff, NPU_BASE + 0x24);
  up_enable_irq(NPU_IRQ);
  n->loaded = true;
  return 1;
}

static int unload(struct aie_lowerhalf_s *lower, int id)
{
  struct rock5c_npu *n = (void *)lower;
  if (id != 1 || !n->loaded) return -EINVAL;
  if (n->running || n->poisoned) return -EBUSY;
  putreg32(0, NPU_BASE + 0x20);
  putreg32(0x1ffff, NPU_BASE + 0x24);
  up_disable_irq(NPU_IRQ);
  putreg64(n->router, ROUTER);
  if (n->enabled)
    putreg32(1U << (NPU_IRQ % 32), GICD + 0x100 + 4 * (NPU_IRQ / 32));
  UP_DSB();
  n->loaded = n->fed = false;
  return 0;
}

static int feed(struct aie_lowerhalf_s *lower, int id, uintptr_t arg)
{
  struct rock5c_npu *n = (void *)lower;
  const struct rknpu_plan *p = (void *)arg;
  uint64_t bytes;
  if (id != 1 || !n->loaded || !p) return -EINVAL;
  if (n->poisoned || n->running) return -EBUSY;
  n->fed = false; /* A rejected FEED invalidates the preceding plan. */
  bytes = ((uint64_t)p->command_amount + 4) * 8;
  if (p->epoch != n->lease.epoch || p->sequence != n->next ||
      p->core_mask != 1 || (p->flags != 1 && p->flags != 5) ||
      !p->task_number || p->task_number > 4095 ||
      !p->first_mask || !p->last_mask || (p->last_mask & ~0xfffU) ||
      p->command_addr < n->lease.command_base ||
      bytes > (uint64_t)n->lease.command_base + n->lease.command_size -
              p->command_addr ||
      p->command_addr >= n->lease.command_base + n->lease.command_size ||
      p->task_base < n->lease.task_base ||
      p->task_base >= n->lease.task_base + n->lease.task_size)
    return -EINVAL;
  n->plan = *p;
  memset(&n->result, 0, sizeof(n->result));
  n->result.sequence = p->sequence;
  n->fed = true;
  return 0;
}

static int get(struct aie_lowerhalf_s *lower, int id, uintptr_t arg)
{
  struct rock5c_npu *n = (void *)lower;
  if (id != 1 || !n->loaded || !arg) return -EINVAL;
  if (n->fed || n->running || n->poisoned || !n->result.status) return -EAGAIN;
  memcpy((void *)arg, &n->result, sizeof(n->result));
  return 0;
}

static int control(struct aie_lowerhalf_s *lower, int id, int cmd,
                   unsigned long arg)
{
  struct rock5c_npu *n = (void *)lower;
  struct rknpu_plan *p = &n->plan;
  uint64_t start;
  int ret;
  if (cmd == RKNPU_QUERY) return RKNPU_PLAN_ABI;
  if (cmd != RKNPU_RUN) return -ENOTTY;
  if (id != 1 || !n->loaded || !n->fed) return -EINVAL;
  if (n->poisoned || n->running) return -EBUSY;
  while (nxsem_trywait(&n->done) == 0) {}
  n->running = true;
  start = now_ns();
  /* RK3588 PC register programming; matches the v0.9.6 Linux driver.
   * DMA and command buffers are synchronized by the Linux RKNN runtime. */
  UP_DSB();
  putreg32(1, NPU_BASE + 0x10);
  putreg32(0xe, NPU_BASE + 0x1004);
  putreg32(0xe, NPU_BASE + 0x3004);
  putreg32(p->command_addr, NPU_BASE + 0x10);
  putreg32((p->command_amount + 5) / 2 - 1, NPU_BASE + 0x14);
  putreg32(p->last_mask, NPU_BASE + 0x20);
  putreg32(p->first_mask, NPU_BASE + 0x24);
  putreg32(((6U | ((p->flags & 4) ? 1 : 0)) << 12) | p->task_number,
           NPU_BASE + 0x30);
  putreg32(p->task_base, NPU_BASE + 0x34);
  putreg32(1, NPU_BASE + 0x08);
  putreg32(0, NPU_BASE + 0x08);
  UP_DSB();
  ret = nxsem_tickwait_uninterruptible(&n->done, MSEC2TICK(2000));
  n->result.elapsed_ns = now_ns() - start;
  n->fed = false;
  if (ret < 0 || fuzz(n->result.status) != p->last_mask)
    {
      n->poisoned = true; /* Keep mappings and power until controller reset. */
      return ret < 0 ? ret : -EIO;
    }
  n->next++;
  return 0;
}

static const struct aie_ops_s g_ops = {load, unload, feed, get, control};

int rock5c_rknpu_initialize(void)
{
  int ret;
  g_npu.lower.ops = &g_ops;
  nxsem_init(&g_npu.done, 0, 0);
  ret = irq_attach(NPU_IRQ, npu_irq, &g_npu);
  if (!ret) ret = aie_register("/dev/aie0", &g_npu.lower);
  return ret;
}
