/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAMSS_LRME_H
#define QCOM_CAMSS_LRME_H

#include <linux/types.h>

struct camss_lrme;
struct device;

#define CAMSS_LRME_CLC_FIRST	0x60
#define CAMSS_LRME_CLC_LAST	0xbc
#define CAMSS_LRME_CLC_REGS	23
#define CAMSS_LRME_VERSIONS	5

enum camss_lrme_port_id {
	CAMSS_LRME_TARGET,
	CAMSS_LRME_REFERENCE,
	CAMSS_LRME_RESULT,
	CAMSS_LRME_DS2,
	CAMSS_LRME_PORTS,
};

struct camss_lrme_port {
	u32 address;
	u16 width;
	u16 height;
	u16 stride;
	u8 unpack;
};

struct camss_lrme_frame {
	struct camss_lrme_port ports[CAMSS_LRME_PORTS];
	struct {
		u32 offset;
		u32 value;
	} regs[CAMSS_LRME_CLC_REGS];
	unsigned int num_regs;
};

struct camss_lrme *camss_lrme_get(struct device *consumer);
struct device *camss_lrme_dma_device(struct camss_lrme *lrme);
int camss_lrme_power_get(struct camss_lrme *lrme);
void camss_lrme_power_put(struct camss_lrme *lrme);
int camss_lrme_read_versions(struct camss_lrme *lrme, u32 versions[CAMSS_LRME_VERSIONS]);
int camss_lrme_run(struct camss_lrme *lrme, const struct camss_lrme_frame *frame,
		  const bool *cancelled);
void camss_lrme_wake(struct camss_lrme *lrme);

#endif
