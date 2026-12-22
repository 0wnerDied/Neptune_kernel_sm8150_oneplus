# SPDX-License-Identifier: GPL-2.0
ccflags-y += -O3 \
	-DLZ4_FREESTANDING=1 \
	-DLZ4_FAST_DEC_LOOP=1

obj-y += lz4.o lz4hc.o
ifeq ($(CONFIG_ARM64),y)
obj-$(CONFIG_KERNEL_MODE_NEON) += lz4armv8.o
endif
