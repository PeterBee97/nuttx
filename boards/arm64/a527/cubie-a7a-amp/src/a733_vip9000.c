/* SPDX-License-Identifier: MIT */
/*
 * Copyright (c) 2017-2024 Vivante Corporation
 * Copyright (c) 2026 A733 board-port contributors
 *
 * Reset and NN initialization sequences follow the MIT licensed VIPLite
 * vip_drv_hardware.c / vip_drv_device.c. No vendor Linux code runs here.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/clock.h>
#include <nuttx/aie/ai_engine.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <arch/board/a733_npu_package.h>
#include <arch/board/a733_aie.h>
#include <crypto/sha2.h>
#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "arm64_arch.h"

#define NPU_BASE 0x03600000
#define NPU_IRQ  97
#define GIC_BASE 0x03400000
#define GIC_ROUTE (GIC_BASE + 0x6000 + NPU_IRQ * 8)

static sem_t g_done = SEM_INITIALIZER(0);
static volatile uint32_t g_irq;
static uint64_t g_route;

enum aie_state_e
{
  AIE_IDLE,
  AIE_LOADED,
  AIE_INPUT_READY,
  AIE_OUTPUT_READY,
  AIE_FAILED
};

/* All callbacks are serialized by the unchanged AIE upper-half mutex.
 * Snapshot metadata after admission; never use caller-modified mappings.
 * The AMP host transfers the whole pool until RELEASED. This is a trusted
 * flat build, not a protected userspace memory isolation mechanism.
 */

static enum aie_state_e g_state;
static int g_session;
static struct a733_npu_package g_model;
static const struct a733_aie_profile_s g_profile =
{
  A733_AIE_PROFILE, A733_AIE_CHIP, A733_AIE_REVISION, 1, A733_AIE_BYTES
};
static const uint8_t g_digest[SHA256_DIGEST_LENGTH] =
{
  0x26, 0x40, 0x33, 0xf4, 0xef, 0x1e, 0x90, 0x8c,
  0xe4, 0xb1, 0x83, 0x5b, 0xe3, 0xf2, 0x10, 0xf9,
  0x07, 0xb0, 0xfe, 0x63, 0x01, 0x7f, 0xf6, 0x8b,
  0xd8, 0x40, 0x87, 0x3b, 0xac, 0x6d, 0xda, 0x66
};

static bool g_llm;
#ifdef CONFIG_A733_VIP9000_LLM
static const struct a733_aie_profile_s g_llm_profile =
{
  A733_LLM_PROFILE, A733_AIE_CHIP, A733_AIE_REVISION, 1, A733_LLM_BYTES
};
static const uint8_t g_llm_digest[SHA256_DIGEST_LENGTH] =
{
  0x44, 0x8e, 0xf8, 0xea, 0xc5, 0x85, 0x38, 0x05,
  0x8f, 0xe4, 0x8d, 0x2f, 0xff, 0x58, 0x5f, 0x85,
  0xe4, 0x9d, 0x62, 0xe9, 0xd1, 0xaf, 0xd8, 0x05,
  0x36, 0x64, 0xed, 0xa0, 0xc6, 0xae, 0x41, 0xf9
};
#endif

static struct a733_npu_control *control(void)
{
  return (void *)(uintptr_t)(A733_NPU_POOL_BASE + A733_NPU_CONTROL);
}

static uint32_t rd(unsigned int offset)
{
  return getreg32(NPU_BASE + offset);
}

static void wr(unsigned int offset, uint32_t value)
{
  putreg32(value, NPU_BASE + offset);
  __asm__ volatile("dsb sy" ::: "memory");
}

static uint64_t microseconds(void)
{
  struct timespec now;
  clock_gettime(CLOCK_MONOTONIC, &now);
  return (uint64_t)now.tv_sec * 1000000 + now.tv_nsec / 1000;
}

static int reset(void)
{
  wr(0, 0x00070900);
  for (int pass = 0; pass < 2; pass++)
    {
      wr(0x104, 0);
      wr(0x10c, 0x015a0881);
      wr(0x10c, 0x015a0880);
      wr(0, 0x00070b00);
      up_udelay(5);
      wr(0, 0x00070900);
      up_udelay(20);
      wr(0, 0x000f0900);
      wr(0x3a8, 1);
      up_udelay(20);
      wr(0x3a8, 0);
      up_udelay(40);
      wr(0, 0x000f0900);
      wr(0, 0x00070900);
      up_udelay(50);
      if (rd(4) != 0x7fffffff || (rd(0) & 0x30000) != 0x30000 ||
          (rd(0x388) & 1) != 0)
        {
          return -EIO;
        }
    }

  wr(0x55c, 0xffffff);
  wr(0x90, rd(0x90) & ~0x40);
  return 0;
}

static void trigger(uint32_t address, uint32_t bytes)
{
  __asm__ volatile("dsb sy" ::: "memory");
  wr(0x654, address);
  wr(0x3a4, 0x10000 | ((bytes + 7) >> 3));
}

static int interrupt(int irq, void *context, void *arg)
{
  uint32_t value = rd(0x10); /* Reading ACK removes the level assertion. */
  g_irq |= value;
  if (value)
    {
      nxsem_post(&g_done);
    }

  return 0;
}

static int validate(struct a733_npu_package *p)
{
  bool command = false;
  if (p->magic != A733_NPU_MAGIC || p->version != 1 ||
      p->bytes > A733_NPU_AUX || !p->count ||
      p->count > A733_NPU_MAX_BUFS || p->chip != 0x1000003b ||
      p->revision != 0x9000 || !p->command_bytes ||
      p->command_bytes > 512 * 1024)
    {
      return -EINVAL;
    }

  for (unsigned int i = 0; i < p->count; i++)
    {
      struct a733_npu_buffer *b = &p->buffers[i];
      uint64_t end = (uint64_t)b->address + b->size;
      uint64_t page_end = ((uint64_t)b->size + 4095) & ~4095ull;
      if (!b->size || (b->offset & 4095) || (b->address & 4095) ||
          b->offset < 0x10000 || (uint64_t)b->offset + page_end > p->bytes ||
          end > 0x05000000)
        {
          return -EINVAL;
        }

      for (unsigned int j = 0; j < i; j++)
        {
          struct a733_npu_buffer *a = &p->buffers[j];
          uint64_t a_end = ((uint64_t)a->address + a->size + 4095) & ~4095ull;
          if ((uint64_t)b->address < a_end && end > a->address)
            {
              return -EINVAL;
            }
        }

      if (p->command == b->address && p->command_bytes <= b->size)
        {
          command = true;
        }
    }

  return command ? 0 : -EINVAL;
}

static void map_page(uint32_t *mtlb, uint32_t address, uint32_t physical)
{
  unsigned int master = address >> 24;
  uint32_t table_address = A733_NPU_POOL_BASE + A733_NPU_AUX +
                           4096 + master * 16384;
  uint32_t *table = (void *)(uintptr_t)table_address;
  mtlb[master] = table_address | 1;
  table[(address >> 12) & 4095] = physical | 5;
}

static int initialize(struct a733_npu_package *p)
{
  uint32_t *mtlb = (void *)(uintptr_t)(A733_NPU_POOL_BASE + A733_NPU_AUX);
  uint32_t scratch = A733_NPU_POOL_BASE + A733_NPU_AUX + 0x30000;
  uint32_t *stream = (void *)(uintptr_t)scratch;
  static const uint32_t init_commands[] =
  {
    0x0801028a, 0x11, 0x08010e13, 2, 0x08010e12, 0x18010000,
    0x08010e55, 0x03010000, 0x08010e55, 0x03010001,
    0x08010e55, 0x03010002, 0x08010e55, 0x03010003,
    0x08010e55, 0x03010004, 0x08010e55, 0x03010005,
    0x08010e55, 0x03010006, 0x08010e55, 0x03010007,
    0x08010e21, 0x00020000, 0x08010e02, 0x701, 0x48000000, 0x701,
    0x0801022c, 0x1f, 0x08010e4e, 0x00400000,
    0x08010e02, 0x30000701, 0x48000000, 0x30000701,
    0x10000000, 0
  };
  int ret = reset();
  if (ret < 0)
    {
      return ret;
    }

  memset(mtlb, 0, 0x30000);
  for (unsigned int i = 0; i < p->count; i++)
    {
      struct a733_npu_buffer *b = &p->buffers[i];
      for (uint32_t offset = 0; offset < b->size; offset += 4096)
        {
          map_page(mtlb, b->address + offset,
                   A733_NPU_POOL_BASE + b->offset + offset);
        }
    }

  memcpy(stream, init_commands, sizeof(init_commands));
  map_page(mtlb, 0x01002000, scratch);
  wr(0, 0x00070100);
  wr(0x3a8, 2);
  wr(0x3c, 0xffffffff);
  wr(0x3c, 0);
  wr(0x100, 0x00140021);
  wr(0x104, 0);
  wr(0x10c, (rd(0x10c) & ~(1u << 16)) | (1u << 17));
  wr(0x90, rd(0x90) | 0x40);
  wr(0x414, rd(0x414));
  __asm__ volatile("dsb sy" ::: "memory");
  wr(0x3b4, (((uintptr_t)mtlb >> 12) << 4) | 1);
  wr(0x388, 0x21);
  trigger(0x01002000, sizeof(init_commands));
  up_udelay(100);
  for (int retry = 0; retry < 100; retry++)
    {
      if (rd(4) & 1)
        {
          return 0;
        }

      up_udelay(100);
    }

  return -ETIMEDOUT;
}

static int execute(void)
{
  struct a733_npu_control *c = control();
  struct a733_npu_package *p = &g_model;
  uint64_t start;
  uint32_t cycles;
  uint32_t idle;
  int ret;

  __asm__ volatile("dsb sy" ::: "memory");
  if (c->owner != A733_NPU_RUNNING)
    {
      return -EBUSY;
    }

  if (rd(0x30) != p->chip || rd(0x20) != p->revision ||
      rd(0x24) != 0x9202)
    {
      ret = -ENODEV;
      goto finish;
    }

  ret = initialize(p);
  if (ret < 0)
    {
      goto finish;
    }

  up_disable_irq(NPU_IRQ);
  g_route = getreg64(GIC_ROUTE);
  putreg64(0x500, GIC_ROUTE);
  ret = irq_attach(NPU_IRQ, interrupt, NULL);
  if (ret < 0)
    {
      putreg64(g_route, GIC_ROUTE);
      goto finish;
    }
  rd(0x10);
  g_irq = 0;
  nxsem_reset(&g_done, 0);
  wr(0x14, 0xffffffff);
  up_enable_irq(NPU_IRQ);
  cycles = rd(0x78);
  idle = rd(0x7c);
  start = microseconds();
  trigger(p->command, p->command_bytes);
  ret = nxsem_tickwait_uninterruptible(&g_done, MSEC2TICK(2000));
  c->elapsed_us = microseconds() - start;
  c->cycles = (rd(0x78) - cycles) - (rd(0x7c) - idle);
  c->irq = g_irq;
  if (ret == 0 && (g_irq != 0x10 || !(rd(4) & 1)))
    {
      ret = -EIO;
    }

  wr(0x14, 0);
  up_disable_irq(NPU_IRQ);
  irq_detach(NPU_IRQ);
  putreg64(g_route, GIC_ROUTE);
finish:
  c->status = ret < 0 ? -ret : 0;
  c->owner = A733_NPU_DONE;
  __asm__ volatile("dsb sy" ::: "memory");
  return ret;
}

static int owner(int id)
{
  if (id <= 0 || id != g_session || g_state == AIE_IDLE)
    {
      return -EPERM;
    }

  return g_state == AIE_FAILED ? -EIO : 0;
}

static void release(int ret)
{
  struct a733_npu_control *c = control();
  c->status = ret < 0 ? -ret : 0;
  __asm__ volatile("dsb sy" ::: "memory");
  c->owner = A733_NPU_RELEASED;
  __asm__ volatile("dsb sy" ::: "memory");
}

static int npu_load(struct aie_lowerhalf_s *lower, uintptr_t arg)
{
  const struct a733_aie_profile_s *request = (const void *)arg;
  const uint8_t *pool = (const void *)(uintptr_t)A733_NPU_POOL_BASE;
  static const struct a733_npu_control zero;
  uint8_t digest[SHA256_DIGEST_LENGTH];
  SHA2_CTX sha;
  const struct a733_aie_profile_s *profile = &g_profile;
  const uint8_t *expected = g_digest;
  int ret;

  if (g_state == AIE_FAILED)
    {
      return -EIO;
    }

  if (g_state != AIE_IDLE || control()->owner != A733_NPU_HOST)
    {
      return -EBUSY;
    }

  if (!request)
    {
      return -EINVAL;
    }

#ifdef CONFIG_A733_VIP9000_LLM
  if (request->profile == A733_LLM_PROFILE)
    {
      profile = &g_llm_profile;
      expected = g_llm_digest;
    }
#endif

  if (request->profile != profile->profile)
    {
      return -EINVAL;
    }

  if (request->chip != profile->chip ||
      request->revision != profile->revision ||
      request->format_version != profile->format_version)
    {
      return -ENOTSUP;
    }

  if (request->model_bytes != profile->model_bytes)
    {
      return -EMSGSIZE;
    }

  if (g_session == INT_MAX)
    {
      return -EOVERFLOW;
    }

  __asm__ volatile("dsb sy" ::: "memory");
  memcpy(&g_model, pool, sizeof(g_model));
  ret = validate(&g_model);
  if (ret == 0 && g_model.bytes != profile->model_bytes)
    {
      ret = -EMSGSIZE;
    }

  if (ret == 0)
    {
      /* The transport control slot is not part of the model identity.
       * Normalize it to its original zero value while hashing the package.
       */

      sha256init(&sha);
      sha256update(&sha, pool, A733_NPU_CONTROL);
      sha256update(&sha, &zero, sizeof(zero));
      sha256update(&sha, pool + A733_NPU_CONTROL + sizeof(zero),
                   g_model.bytes - A733_NPU_CONTROL - sizeof(zero));
      sha256final(digest, &sha);
      ret = memcmp(digest, expected, sizeof(digest)) ? -EBADMSG : 0;
    }

  if (ret == 0 && (rd(0x30) != g_profile.chip ||
                  rd(0x20) != g_profile.revision || rd(0x24) != 0x9202))
    {
      ret = -ENODEV;
    }

  if (ret < 0)
    {
      release(ret); /* No DMA has been submitted. */
      return ret;
    }

  control()->owner = A733_NPU_RUNNING;
  g_llm = profile != &g_profile;
  __asm__ volatile("dsb sy" ::: "memory");
  g_state = AIE_LOADED;
  return ++g_session;
}

static int npu_close(struct aie_lowerhalf_s *lower, int id)
{
  int ret;
  if (id <= 0 || id != g_session || g_state == AIE_IDLE)
    {
      return -EPERM;
    }

  if (g_state == AIE_FAILED)
    {
      return -EIO; /* Retain the lease if quiescence could not be confirmed. */
    }

  ret = control()->status ? -(int)control()->status : 0;
  release(ret);
  g_state = AIE_IDLE;
  memset(&g_model, 0, sizeof(g_model));
  return 0;
}

static int npu_feed(struct aie_lowerhalf_s *lower, int id, uintptr_t arg)
{
  const struct a733_aie_buffer_s *buf = (const void *)arg;
  int ret = owner(id);
  if (ret < 0)
    {
      return ret;
    }

  if (g_state != AIE_LOADED)
    {
      return -EBUSY;
    }

#ifdef CONFIG_A733_VIP9000_LLM
  if (g_llm)
    {
      const struct a733_llm_input_s *in = (const void *)arg;
      if (!in || in->embedding.data !=
          (void *)(uintptr_t)(A733_NPU_POOL_BASE + 864256) ||
          in->position.data !=
          (void *)(uintptr_t)(A733_NPU_POOL_BASE + 880640))
        {
          return -EINVAL;
        }

      if (in->embedding.bytes != 8192 || in->position.bytes != 128)
        {
          return -EMSGSIZE;
        }

      __asm__ volatile("dsb sy" ::: "memory");
      g_state = AIE_INPUT_READY;
      return 0;
    }
#endif

  if (!buf || buf->data !=
      (void *)(uintptr_t)(A733_NPU_POOL_BASE + 0x4eb000))
    {
      return -EINVAL;
    }

  if (buf->bytes != A733_AIE_INPUT)
    {
      return -EMSGSIZE;
    }

  __asm__ volatile("dsb sy" ::: "memory");
  g_state = AIE_INPUT_READY;
  return 0;
}

static int npu_output(struct aie_lowerhalf_s *lower, int id, uintptr_t arg)
{
  struct a733_aie_output_s *out = (void *)arg;
  static const size_t sizes[] = {6528000, 1632000, 408000};
  static const uint32_t offsets[] = {0x618000, 0xc52000, 0xde1000};
  int ret = owner(id);
  if (ret < 0)
    {
      return ret;
    }

  if (g_state != AIE_OUTPUT_READY)
    {
      return -EAGAIN;
    }

#ifdef CONFIG_A733_VIP9000_LLM
  if (g_llm)
    {
      if (!out || out->count != 1 || out->buffers[0].bytes != 1024 ||
          out->buffers[0].data !=
          (void *)(uintptr_t)(A733_NPU_POOL_BASE + 876544))
        {
          return -EMSGSIZE;
        }

      __asm__ volatile("dsb sy" ::: "memory");
      g_state = AIE_LOADED;
      return 0;
    }
#endif

  if (!out || out->count != A733_AIE_OUTPUTS)
    {
      return -EINVAL;
    }

  for (unsigned int i = 0; i < A733_AIE_OUTPUTS; i++)
    {
      if (out->buffers[i].bytes != sizes[i] || out->buffers[i].data !=
          (void *)(uintptr_t)(A733_NPU_POOL_BASE + offsets[i]))
        {
          return -EMSGSIZE;
        }
    }

  __asm__ volatile("dsb sy" ::: "memory");
  g_state = AIE_LOADED;
  return 0; /* Buffers are now CPU owned; no intermediate copies. */
}

static int npu_control(struct aie_lowerhalf_s *lower, int id, int cmd,
                       unsigned long arg)
{
  struct a733_aie_caps_s *caps = (void *)(uintptr_t)arg;
  struct a733_npu_control *c = control();
  int ret;

#ifdef CONFIG_A733_VIP9000_LLM
  if (cmd == A733_LLM_QUERY)
    {
      if (!caps)
        {
          return -EINVAL;
        }

      memset(caps, 0, sizeof(*caps));
      caps->model = g_llm_profile;
      caps->input.data = (void *)(uintptr_t)(A733_NPU_POOL_BASE + 864256);
      caps->input.bytes = 8192;
      caps->output[0].data =
        (void *)(uintptr_t)(A733_NPU_POOL_BASE + 876544);
      caps->output[0].bytes = 1024;
      if (id > 0 && id == g_session && g_state != AIE_IDLE && g_llm)
        {
          caps->elapsed_us = c->elapsed_us;
          caps->cycles = c->cycles;
          caps->irq = c->irq;
        }

      return 0;
    }
#endif

  if (cmd == A733_AIE_QUERY)
    {
      if (!caps)
        {
          return -EINVAL;
        }

      memset(caps, 0, sizeof(*caps));
      caps->model = g_profile;
      caps->input.data = (void *)(uintptr_t)(A733_NPU_POOL_BASE + 0x4eb000);
      caps->input.bytes = A733_AIE_INPUT;
      caps->output[0].data =
        (void *)(uintptr_t)(A733_NPU_POOL_BASE + 0x618000);
      caps->output[1].data =
        (void *)(uintptr_t)(A733_NPU_POOL_BASE + 0xc52000);
      caps->output[2].data =
        (void *)(uintptr_t)(A733_NPU_POOL_BASE + 0xde1000);
      caps->output[0].bytes = 6528000;
      caps->output[1].bytes = 1632000;
      caps->output[2].bytes = 408000;
      if (id > 0 && id == g_session && g_state != AIE_IDLE)
        {
          caps->elapsed_us = c->elapsed_us;
          caps->cycles = c->cycles;
          caps->irq = c->irq;
        }

      return 0;
    }

  if (cmd != A733_AIE_RUN)
    {
      return -ENOTTY;
    }

  ret = owner(id);
  if (ret < 0)
    {
      return ret;
    }

  if (g_state != AIE_INPUT_READY)
    {
      return -EAGAIN;
    }

  /* The verified package has three output allocations and one workspace.
   * Clear these before every execution so a failed run cannot reuse output.
   */

  for (unsigned int i = 5; i < (g_llm ? 6u : 9u); i++)
    {
      memset((void *)(uintptr_t)(A733_NPU_POOL_BASE +
             g_model.buffers[i].offset), 0, g_model.buffers[i].size);
    }

  c->irq = 0;
  c->cycles = 0;
  c->elapsed_us = 0;
  c->owner = A733_NPU_RUNNING;
  __asm__ volatile("dsb sy" ::: "memory");
  ret = execute();
  wr(0x14, 0);
  int stopped = reset();
  if (stopped < 0)
    {
      g_state = AIE_FAILED;
      c->status = -stopped;
      return ret < 0 ? ret : stopped;
    }

  /* Reset confirms idle before any CPU buffer ownership is returned. */

  c->owner = A733_NPU_RUNNING;
  g_state = ret < 0 ? AIE_LOADED : AIE_OUTPUT_READY;
  return ret;
}

static const struct aie_ops_s g_ops =
{
  .init = npu_load,
  .deinit = npu_close,
  .feed_input = npu_feed,
  .get_output = npu_output,
  .control = npu_control
};

static struct aie_lowerhalf_s g_lower =
{
  .ops = &g_ops
};

int a733_vip9000_register(void)
{
  return aie_register(A733_AIE_DEV, &g_lower);
}
