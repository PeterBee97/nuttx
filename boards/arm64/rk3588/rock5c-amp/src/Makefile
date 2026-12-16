# SPDX-License-Identifier: Apache-2.0
include $(TOPDIR)/Make.defs
CSRCS = amp_board.c
ifeq ($(CONFIG_ROCK5C_RKNPU),y)
CSRCS += rknpu.c
endif
include $(TOPDIR)/boards/Board.mk
