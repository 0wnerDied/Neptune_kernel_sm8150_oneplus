/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAMSS_JPEG_H
#define QCOM_CAMSS_JPEG_H

#include <linux/types.h>

struct camss_jpeg;
struct device;

enum camss_jpeg_engine {
	CAMSS_JPEG_ENCODER,
	CAMSS_JPEG_DMA,
	CAMSS_JPEG_ENGINES,
};

/* The scaled encoder path includes both 64-entry quantization tables. */
#define CAMSS_JPEG_MAX_WRITES	197
#define CAMSS_JPEG_MAX_PLANES	3
#define CAMSS_JPEG_MAX_DIM	8192
#define CAMSS_JPEG_MAX_SCALE	32

struct camss_jpeg_write {
	u32 reg;
	u32 value;
};

struct camss_jpeg_plane {
	u32 address;
	u32 width;
	u32 height;
	u32 stride;
	u32 x;
	u32 y;
};

struct camss_jpeg_frame {
	struct camss_jpeg_write writes[CAMSS_JPEG_MAX_WRITES];
	struct camss_jpeg_plane input[CAMSS_JPEG_MAX_PLANES];
	struct camss_jpeg_plane output[CAMSS_JPEG_MAX_PLANES];
	unsigned int num_writes;
	unsigned int num_inputs;
	u32 output_limit;
};

struct camss_jpeg *camss_jpeg_get(struct device *consumer);
struct device *camss_jpeg_dma_device(struct camss_jpeg *jpeg);
int camss_jpeg_run(struct camss_jpeg *jpeg, enum camss_jpeg_engine kind,
		  const struct camss_jpeg_frame *frame, const bool *cancelled,
		  u32 *size);

#endif
