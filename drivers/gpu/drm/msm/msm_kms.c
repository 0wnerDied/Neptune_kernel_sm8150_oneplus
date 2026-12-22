// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2018, 2020-2021 The Linux Foundation. All rights reserved.
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/aperture.h>
#include <linux/iommu.h>
#include <linux/kthread.h>
#include <linux/oneplus/guacamole.h>
#include <linux/sched/mm.h>
#include <linux/sched/vip.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <uapi/linux/sched/types.h>

#include <drm/drm_drv.h>
#include <drm/drm_mode_config.h>
#include <drm/drm_vblank.h>
#include <drm/clients/drm_client_setup.h>

#include "disp/msm_disp_snapshot.h"
#include "msm_drv.h"
#include "msm_gem.h"
#include "msm_kms.h"
#include "msm_mmu.h"

static const struct drm_mode_config_funcs mode_config_funcs = {
	.fb_create = msm_framebuffer_create,
	.atomic_check = msm_atomic_check,
	.atomic_commit = msm_atomic_commit,
};

static const struct drm_mode_config_helper_funcs mode_config_helper_funcs = {
	.atomic_commit_tail = msm_atomic_commit_tail,
};

static irqreturn_t msm_irq(int irq, void *arg)
{
	struct drm_device *dev = arg;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;

	BUG_ON(!kms);

	return kms->funcs->irq(kms);
}

static void msm_irq_preinstall(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;

	BUG_ON(!kms);

	kms->funcs->irq_preinstall(kms);
}

static int msm_irq_postinstall(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;

	BUG_ON(!kms);

	if (kms->funcs->irq_postinstall)
		return kms->funcs->irq_postinstall(kms);

	return 0;
}

static int msm_irq_install(struct drm_device *dev, unsigned int irq)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	int ret;

	if (irq == IRQ_NOTCONNECTED)
		return -ENOTCONN;

	msm_irq_preinstall(dev);

	ret = request_irq(irq, msm_irq,
			  oneplus_sm8150_machine() ? 0 : IRQF_PERF_AFFINE,
			  dev->driver->name, dev);
	if (ret)
		return ret;

	ret = msm_irq_postinstall(dev);
	if (ret) {
		free_irq(irq, dev);
		return ret;
	}

	kms->irq_requested = true;
	msm_mdss_enable_boot_irq(dev->dev);
	return 0;
}

static void msm_irq_uninstall(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	int ret;

	if (!kms->irq_requested)
		return;

	ret = pm_runtime_resume_and_get(dev->dev);
	if (!ret)
		kms->funcs->irq_uninstall(kms);

	free_irq(kms->irq, dev);
	kms->irq_requested = false;
	if (!ret)
		pm_runtime_put_sync(dev->dev);
}

struct msm_vblank_work {
	struct work_struct work;
	struct drm_crtc *crtc;
	bool enable;
	struct msm_drm_private *priv;
};

static void vblank_ctrl_worker(struct work_struct *work)
{
	struct msm_vblank_work *vbl_work = container_of(work,
						struct msm_vblank_work, work);
	struct msm_drm_private *priv = vbl_work->priv;
	struct msm_kms *kms = priv->kms;

	if (vbl_work->enable)
		kms->funcs->enable_vblank(kms, vbl_work->crtc);
	else
		kms->funcs->disable_vblank(kms,	vbl_work->crtc);

	kfree(vbl_work);
}

static int vblank_ctrl_queue_work(struct msm_drm_private *priv,
				  struct drm_crtc *crtc, bool enable)
{
	struct msm_vblank_work *vbl_work;

	/* The work item is fully initialized before it reaches the queue. */
	vbl_work = kmalloc_obj(*vbl_work, GFP_ATOMIC);
	if (!vbl_work)
		return -ENOMEM;

	INIT_WORK(&vbl_work->work, vblank_ctrl_worker);

	vbl_work->crtc = crtc;
	vbl_work->enable = enable;
	vbl_work->priv = priv;

	queue_work(priv->kms->wq, &vbl_work->work);

	return 0;
}

int msm_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	if (!kms)
		return -ENXIO;
	drm_dbg_vbl(dev, "crtc=%u\n", crtc->base.id);
	return vblank_ctrl_queue_work(priv, crtc, true);
}

void msm_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	if (!kms)
		return;
	drm_dbg_vbl(dev, "crtc=%u\n", crtc->base.id);
	vblank_ctrl_queue_work(priv, crtc, false);
}

static int msm_kms_fault_handler(void *arg, unsigned long iova, int flags, void *data)
{
	struct msm_kms *kms = arg;

	if (atomic_read(&kms->fault_snapshot_capture) == 0) {
		msm_disp_snapshot_state(kms->dev);
		atomic_inc(&kms->fault_snapshot_capture);
	}

	return -ENOSYS;
}

struct drm_gpuvm *msm_kms_init_vm(struct drm_device *dev, struct device *mdss_dev)
{
	struct drm_gpuvm *vm;
	struct msm_gem_vm *msm_vm;
	struct msm_mmu *mmu;
	struct device *mdp_dev = dev->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct device *iommu_dev;
	struct iommu_resv_region *entry;
	LIST_HEAD(resv_regions);

	/*
	 * IOMMUs can be a part of MDSS device tree binding, or the
	 * MDP/DPU device.
	 */
	if (device_iommu_mapped(mdp_dev))
		iommu_dev = mdp_dev;
	else if (mdss_dev && device_iommu_mapped(mdss_dev))
		iommu_dev = mdss_dev;
	else {
		drm_info(dev, "no IOMMU, bailing out\n");
		return ERR_PTR(-ENODEV);
	}

	mmu = msm_iommu_disp_new(iommu_dev, 0);
	if (IS_ERR(mmu))
		return ERR_CAST(mmu);

	vm = msm_gem_vm_create(dev, mmu, "mdp_kms",
			       0x1000, 0x100000000 - 0x1000, true);
	if (IS_ERR(vm)) {
		dev_err(mdp_dev, "vm create, error %pe\n", vm);
		mmu->funcs->destroy(mmu);
		return vm;
	}

	msm_vm = to_msm_vm(vm);
	iommu_get_resv_regions(iommu_dev, &resv_regions);
	mutex_lock(&msm_vm->mmu_lock);
	list_for_each_entry(entry, &resv_regions, list) {
		u64 start = max_t(u64, ALIGN_DOWN(entry->start, SZ_4K), 0x1000ULL);
		u64 end = min_t(u64, ALIGN((u64)entry->start + entry->length, SZ_4K),
				0x100000000ULL);
		struct msm_gem_resv_node *resv;

		if (end <= start)
			continue;

		resv = kzalloc(sizeof(*resv), GFP_KERNEL);
		if (!resv)
			continue;

		resv->node.start = start;
		resv->node.size = end - start;
		if (drm_mm_reserve_node(&msm_vm->mm, &resv->node))
			kfree(resv);
		else
			list_add_tail(&resv->list, &msm_vm->resv_nodes);
	}
	mutex_unlock(&msm_vm->mmu_lock);
	iommu_put_resv_regions(iommu_dev, &resv_regions);

	msm_mmu_set_fault_handler(msm_vm->mmu, kms, msm_kms_fault_handler);

	return vm;
}

void msm_drm_kms_unregister(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct msm_drm_private *priv = platform_get_drvdata(pdev);
	struct drm_device *ddev = priv->dev;

	drm_atomic_helper_shutdown(ddev);
}

void msm_drm_kms_uninit(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct msm_drm_private *priv = platform_get_drvdata(pdev);
	struct drm_device *ddev = priv->dev;
	struct msm_kms *kms = priv->kms;
	int i;

	BUG_ON(!kms);

	/* Drain nonblocking atomic commits before tearing down timers and IRQs. */
	for (i = 0; i < MAX_CRTCS; i++) {
		if (!kms->commit_thread[i].worker)
			continue;

		kthread_destroy_worker(kms->commit_thread[i].worker);
		kms->commit_thread[i].worker = NULL;
	}

	for (i = 0; i < ARRAY_SIZE(kms->pending_timers); i++)
		msm_atomic_destroy_pending_timer(&kms->pending_timers[i]);

	/* We must cancel and cleanup any pending vblank enable/disable
	 * work before msm_irq_uninstall() to avoid work re-enabling an
	 * irq after uninstall has disabled it.
	 */

	if (kms->wq)
		flush_workqueue(kms->wq);

	/* clean up event worker threads */
	for (i = 0; i < MAX_CRTCS; i++) {
		if (!kms->event_thread[i].worker)
			continue;

		kthread_destroy_worker(kms->event_thread[i].worker);
		kms->event_thread[i].worker = NULL;
	}

	drm_kms_helper_poll_fini(ddev);

	msm_disp_snapshot_destroy(ddev);

	msm_irq_uninstall(ddev);

	if (kms && kms->funcs)
		kms->funcs->destroy(kms);
}

int msm_drm_kms_init(struct device *dev, const struct drm_driver *drv)
{
	struct msm_drm_private *priv = dev_get_drvdata(dev);
	struct drm_device *ddev = priv->dev;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc *crtc;
	int ret;

	/* the fw fb could be anywhere in memory */
	ret = aperture_remove_all_conflicting_devices(drv->name);
	if (ret)
		return ret;

	ret = msm_disp_snapshot_init(ddev);
	if (ret) {
		DRM_DEV_ERROR(dev, "msm_disp_snapshot_init failed ret = %d\n", ret);
		return ret;
	}

	ret = priv->kms_init(ddev);
	if (ret) {
		DRM_DEV_ERROR(dev, "failed to load kms\n");
		goto err_msm_uninit;
	}

	/* Enable normalization of plane zpos */
	ddev->mode_config.normalize_zpos = true;

	ddev->mode_config.funcs = &mode_config_funcs;
	ddev->mode_config.helper_private = &mode_config_helper_funcs;

	kms->dev = ddev;
	ret = kms->funcs->hw_init(kms);
	if (ret) {
		DRM_DEV_ERROR(dev, "kms hw init failed: %d\n", ret);
		goto err_msm_uninit;
	}

	drm_helper_move_panel_connectors_to_head(ddev);

	drm_for_each_crtc(crtc, ddev) {
		struct msm_drm_thread *commit_thread;
		struct msm_drm_thread *ev_thread;
		unsigned int crtc_idx = drm_crtc_index(crtc);

		/* initialize commit thread */
		commit_thread = &kms->commit_thread[crtc_idx];
		commit_thread->dev = ddev;
		commit_thread->worker = kthread_create_worker(0,
							      "crtc_commit:%d",
							      crtc->base.id);
		if (IS_ERR(commit_thread->worker)) {
			ret = PTR_ERR(commit_thread->worker);
			DRM_DEV_ERROR(dev, "failed to create crtc_commit kthread\n");
			commit_thread->worker = NULL;
			goto err_msm_uninit;
		}
		sched_set_fifo(commit_thread->worker->task);
		commit_thread->worker->task->flags |= PF_PERF_CRITICAL;
		vip_set_static(commit_thread->worker->task, true);
		wake_up_process(commit_thread->worker->task);
		if (!cpumask_empty(cpu_perf_mask))
			kthread_worker_set_cpus_allowed(commit_thread->worker,
							cpu_perf_mask);

		/* initialize event thread */
		ev_thread = &kms->event_thread[crtc_idx];
		ev_thread->dev = ddev;
		ev_thread->worker = kthread_create_worker(0, "crtc_event:%d",
							  crtc->base.id);
		if (IS_ERR(ev_thread->worker)) {
			ret = PTR_ERR(ev_thread->worker);
			DRM_DEV_ERROR(dev, "failed to create crtc_event kthread\n");
			ev_thread->worker = NULL;
			goto err_msm_uninit;
		}

		sched_set_fifo(ev_thread->worker->task);
		ev_thread->worker->task->flags |= PF_PERF_CRITICAL;
		vip_set_static(ev_thread->worker->task, true);
		wake_up_process(ev_thread->worker->task);
		if (!cpumask_empty(cpu_perf_mask))
			kthread_worker_set_cpus_allowed(ev_thread->worker,
							cpu_perf_mask);
	}

	ret = drm_vblank_init(ddev, ddev->mode_config.num_crtc);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "failed to initialize vblank\n");
		goto err_msm_uninit;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		DRM_DEV_ERROR(dev, "failed to power on for IRQ setup: %d\n",
			      ret);
		goto err_msm_uninit;
	}

	ret = msm_irq_install(ddev, kms->irq);
	pm_runtime_put_sync(dev);
	if (ret < 0) {
		DRM_DEV_ERROR(dev, "failed to install IRQ handler\n");
		goto err_msm_uninit;
	}

	drm_mode_config_reset(ddev);

	return 0;

err_msm_uninit:
	return ret;
}

int msm_kms_pm_prepare(struct device *dev)
{
	struct msm_drm_private *priv = dev_get_drvdata(dev);
	struct drm_device *ddev = priv ? priv->dev : NULL;

	if (!priv || !priv->kms)
		return 0;

	return drm_mode_config_helper_suspend(ddev);
}

void msm_kms_pm_complete(struct device *dev)
{
	struct msm_drm_private *priv = dev_get_drvdata(dev);
	struct drm_device *ddev = priv ? priv->dev : NULL;

	if (!priv || !priv->kms)
		return;

	drm_mode_config_helper_resume(ddev);
}

void msm_kms_shutdown(struct platform_device *pdev)
{
	struct msm_drm_private *priv = platform_get_drvdata(pdev);
	struct drm_device *drm = priv ? priv->dev : NULL;

	/*
	 * Shutdown the hw if we're far enough along where things might be on.
	 * If we run this too early, we'll end up panicking in any variety of
	 * places. Since we don't register the drm device until late in
	 * msm_drm_init, drm_dev->registered is used as an indicator that the
	 * shutdown will be successful.
	 */
	if (drm && drm->registered && priv->kms)
		drm_atomic_helper_shutdown(drm);
}

void msm_drm_kms_post_init(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct msm_drm_private *priv = platform_get_drvdata(pdev);
	struct drm_device *ddev = priv->dev;

	drm_kms_helper_poll_init(ddev);
	drm_client_setup(ddev, NULL);
}
