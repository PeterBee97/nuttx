/* SPDX-License-Identifier: Apache-2.0 */
#ifndef A733_AIE_H
#define A733_AIE_H

#include <stddef.h>
#include <stdint.h>
#include <nuttx/fs/ioctl.h>

/* Product ABI through the existing AIE control callback, as in Apex P0.
 * These commands are not additions to the public AIE framework ABI.
 */

#define A733_AIE_DEV       "/dev/aie0"
#define A733_AIE_QUERY     _DIOC(0xe0)
#define A733_AIE_RUN       _DIOC(0xe1)
#define A733_AIE_PROFILE   1
#define A733_AIE_CHIP      0x1000003bu
#define A733_AIE_REVISION  0x9000u
#define A733_AIE_BYTES     19894272u
#define A733_AIE_INPUT     1228800u
#define A733_AIE_OUTPUTS   3

#ifdef CONFIG_A733_VIP9000_LLM
#define A733_LLM_QUERY     _DIOC(0xe2)
#define A733_LLM_PROFILE   2
#define A733_LLM_BYTES     1003520u
#define A733_LLM_EMBED     0x100000u
#define A733_LLM_TOKENIZER 0x120000u
#define A733_LLM_TRACE     0x124000u
#define A733_LLM_TOKENS    0x144000u
#endif

struct a733_aie_buffer_s
{
  void *data;
  size_t bytes;
};

struct a733_aie_profile_s
{
  uint32_t profile;
  uint32_t chip;
  uint32_t revision;
  uint32_t format_version;
  size_t model_bytes;
};

struct a733_aie_caps_s
{
  struct a733_aie_profile_s model;
  struct a733_aie_buffer_s input;
  struct a733_aie_buffer_s output[A733_AIE_OUTPUTS];
  uint32_t elapsed_us;
  uint32_t cycles;
  uint32_t irq;
};

struct a733_aie_output_s
{
  unsigned int count;
  struct a733_aie_buffer_s buffers[A733_AIE_OUTPUTS];
};

#ifdef CONFIG_A733_VIP9000_LLM
struct a733_llm_input_s
{
  struct a733_aie_buffer_s embedding;
  struct a733_aie_buffer_s position;
};
#endif

#endif
