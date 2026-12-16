############################################################################
# boards/arm64/a527/cubie-a7a-amp/src/Makefile
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
############################################################################

include $(TOPDIR)/Make.defs

CSRCS = amp_board.c
ifeq ($(CONFIG_A733_VIP9000),y)
ifneq ($(CONFIG_AIE_ERPC_NUTTX_OWNER),y)
CSRCS += a733_vip9000.c
endif
CFLAGS += -I$(TOPDIR)/arch/arm64/src/common
endif

ifeq ($(CONFIG_A733_REMOTEPROC),y)
CSRCS += a733_remoteproc_power.c
endif

include $(TOPDIR)/boards/Board.mk
