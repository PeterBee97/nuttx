/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ROCK5C_RKNPU_PLAN_H
#define ROCK5C_RKNPU_PLAN_H
#include <stdint.h>

/* Board-private ABI. Linux owns these live IOVA mappings and the power lease.
 * NuttX never dereferences an IOVA as a CPU address. Core 0 only. */
#define RKNPU_PLAN_ABI 1U
#define RKNPU_QUERY 0x5200
#define RKNPU_RUN   0x5201
struct rknpu_lease {
  uint32_t abi, epoch, command_base, command_size, task_base, task_size;
};
struct rknpu_plan {
  uint32_t epoch, sequence, flags, core_mask, task_number;
  uint32_t command_addr, command_amount, task_base, first_mask, last_mask;
};
struct rknpu_result {
  uint32_t sequence, status, task_counter, irqs;
  uint64_t elapsed_ns;
};
#endif
