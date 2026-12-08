/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __VENUS_SECURE_H__
#define __VENUS_SECURE_H__

#include <linux/dma-mapping.h>

struct venus_core;
struct venus_inst;
struct venus_secure_buffer;

int venus_secure_enable(struct venus_inst *inst);
bool venus_secure_codec(u32 format);
bool venus_secure_usable(struct venus_inst *inst);
void venus_secure_close(struct venus_inst *inst);
int venus_secure_configure(struct venus_inst *inst);
void venus_secure_fail(struct venus_inst *inst);
void venus_secure_reclaim(struct venus_core *core);

struct venus_secure_buffer *
venus_secure_alloc(struct venus_inst *inst, u32 buftype, size_t size,
		   dma_addr_t *iova);
void venus_secure_release(struct venus_secure_buffer *buf);

#endif
