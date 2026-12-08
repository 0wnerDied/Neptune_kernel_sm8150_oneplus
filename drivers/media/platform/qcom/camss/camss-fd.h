/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef CAMSS_FD_H
#define CAMSS_FD_H

#include <linux/types.h>

struct camss_fd;
struct device;

#define CAMSS_FD_MAX_FACES	35
#define CAMSS_FD_FACE_WORDS	4
#define CAMSS_FD_RAW_WORDS	512
#define CAMSS_FD_MAX_CLOCK	600000000
#define CAMSS_FD_MAX_BANDWIDTH	19200000000ULL

enum camss_fd_setting {
	CAMSS_FD_CONDITION,
	CAMSS_FD_REGION_X,
	CAMSS_FD_REGION_Y,
	CAMSS_FD_THRESHOLD,
	CAMSS_FD_IMAGE,
	CAMSS_FD_STRIDE,
	CAMSS_FD_WIDTH,
	CAMSS_FD_HEIGHT,
	CAMSS_FD_SETTINGS,
};

extern const u32 camss_fd_settings[CAMSS_FD_SETTINGS];

struct camss_fd_caps {
	u32 core;
	u32 wrapper;
};

struct camss_fd_frame {
	u32 settings[CAMSS_FD_SETTINGS];
	u32 input;
	u32 work;
	u32 output;
	u32 clock;
	u64 bandwidth;
};

struct camss_fd_results {
	__le32 faces[CAMSS_FD_MAX_FACES][CAMSS_FD_FACE_WORDS];
	__le32 count;
	__le32 reserved[3];
};

struct camss_fd *camss_fd_get(struct device *consumer);
struct device *camss_fd_dma_device(struct camss_fd *fd);
int camss_fd_get_caps(struct camss_fd *fd, struct camss_fd_caps *caps);
int camss_fd_process(struct camss_fd *fd, const struct camss_fd_frame *frame,
		     const bool *cancelled, struct camss_fd_results *results, __le32 *raw);

#endif
