/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_DMA_BUF_ION_CDSP_H
#define _LINUX_DMA_BUF_ION_CDSP_H

#include <linux/err.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct dma_buf;

/*
 * Only the QSEECom and CDSP firmware transports may consume this address.
 * Validate the target before use and hold a dma-buf reference until the
 * firmware has finished. Never return the address to userspace.
 */
#if IS_ENABLED(CONFIG_DMABUF_HEAPS_QCOM_CDSP)
int ion_cdsp_get_phys(struct dma_buf *dmabuf, phys_addr_t *addr, size_t *len);
#else
static inline int ion_cdsp_get_phys(struct dma_buf *dmabuf, phys_addr_t *addr,
				    size_t *len)
{
	return -EOPNOTSUPP;
}
#endif

#endif
