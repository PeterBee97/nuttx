/****************************************************************************
 * arch/arm64/include/a527/irq.h
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/* This file should never be included directly but, rather,
 * only indirectly through nuttx/irq.h
 */

#ifndef __ARCH_ARM64_INCLUDE_A527_IRQ_H
#define __ARCH_ARM64_INCLUDE_A527_IRQ_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Total number of interrupts */

#ifdef CONFIG_A733_AMP
#  ifdef CONFIG_A733_NEX_L1
#    define NR_IRQS       288
#  elif defined(CONFIG_A733_VIP9000)
#    define NR_IRQS       98
#  else
#    define NR_IRQS       32
#  endif
#else
#  define NR_IRQS           220
#endif

/* Map CPU MPID to Core ID */

#ifdef CONFIG_A733_AMP
#  define MPID_TO_CORE(mpid) (0)
#else
#  define MPID_TO_CORE(mpid) (((mpid) >> MPIDR_AFF0_SHIFT) & MPIDR_AFFLVL_MASK)
#endif

#endif /* __ARCH_ARM64_INCLUDE_A527_IRQ_H */
