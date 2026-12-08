/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_CAM_SYNC_H
#define QCOM_CAM_SYNC_H

struct dma_fence;

struct dma_fence *cam_sync_output_fence_get(int id);
struct dma_fence *cam_sync_input_fence_get(int id);
int cam_sync_fence_signal(struct dma_fence *fence, int error);

#endif
