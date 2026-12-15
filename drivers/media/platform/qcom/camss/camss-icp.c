// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM8150 Image Control Processor
 * Copyright (c) 2017-2019, The Linux Foundation. All rights reserved.
 */

#include <dt-bindings/power/qcom,rpmhpd.h>

#include <linux/clk.h>
#include <linux/cleanup.h>
#include <linux/dma-mapping.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/genalloc.h>
#include <linux/interconnect.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/pstore_ram.h>
#include <linux/property.h>
#include <linux/refcount.h>
#include <linux/reset.h>
#include <linux/time64.h>
#include <linux/unaligned.h>

#include "camss-icp.h"
#include "camss-icp-hfi.h"

#define ICP_FW_IOVA		0
#define ICP_FW_SIZE		(SZ_4M + SZ_1M)
#define ICP_BOOT_AHB_PEAK	150000
#define ICP_BOOT_AXI_BW		40000
#define ICP_MIN_CAMNOC_PEAK	GBps_to_icc(3)
#define ICP_MAX_CORE_HZ		600000000
#define ICP_MAX_BPS		19200000000ULL

enum camss_icp_pd {
	ICP_PD_TITAN,
	ICP_PD_BPS,
	ICP_PD_IPE0,
	ICP_PD_IPE1,
	ICP_PD_MMCX,
	ICP_PD_COUNT,
};

struct camss_icp {
	struct device *dev;
	struct clk_bulk_data *clocks;
	int num_clocks;
	struct clk *ipe_clock;
	struct clk *bps_clock;
	unsigned long ipe_boot_rate;
	unsigned long bps_boot_rate;
	unsigned long ipe_rate;
	unsigned long bps_rate;
	u32 mmcx_level;
	struct dev_pm_domain_list *pds;
	struct icc_bulk_data paths[3];
	struct reset_control *reset;
	struct iommu_domain *domain;
	struct gen_pool *shared;
	struct resource fw_region;
	void __iomem *fw_image;
	const char *fw_name;
	void *hfi_mem;
	dma_addr_t hfi_dma;
	u32 ubwc[2];
	struct camss_icp_hfi hfi;
	struct camss_icp_caps caps;
	bool caps_valid;

	/* Serialize boot, shutdown and changes to the open count. */
	struct mutex lock;
	refcount_t users;
	bool running;
};

struct camss_icp *camss_icp_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct camss_icp *icp;
	struct device_node *node;

	node = of_parse_phandle(consumer->of_node, "qcom,icp", 0);
	if (!node)
		return NULL;

	if (!of_device_is_compatible(node, "qcom,sm8150-cam-icp")) {
		of_node_put(node);
		return ERR_PTR(-EINVAL);
	}

	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	device_lock(&pdev->dev);
	if (!device_is_bound(&pdev->dev))
		icp = ERR_PTR(-EPROBE_DEFER);
	else if (!device_link_add(consumer, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		icp = ERR_PTR(-ENODEV);
	else
		icp = platform_get_drvdata(pdev);
	device_unlock(&pdev->dev);
	platform_device_put(pdev);

	return icp;
}

struct device *camss_icp_dma_device(struct camss_icp *icp)
{
	return icp ? icp->dev : NULL;
}

struct gen_pool *camss_icp_shared_pool(struct camss_icp *icp)
{
	return icp ? icp->shared : NULL;
}

static int camss_icp_load_elf(const struct firmware *fw, void __iomem *image,
			      size_t image_size)
{
	const struct elf32_hdr *ehdr = (const struct elf32_hdr *)fw->data;
	size_t headers, image_end = 0;
	u32 phoff;
	u16 phnum;
	unsigned int i;

	if (fw->size < sizeof(*ehdr) ||
	    memcmp(ehdr->e_ident, ELFMAG, SELFMAG) ||
	    ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_ident[EI_DATA] != ELFDATA2LSB ||
	    ehdr->e_ident[EI_VERSION] != EV_CURRENT ||
	    get_unaligned_le16(&ehdr->e_type) != ET_EXEC ||
	    get_unaligned_le16(&ehdr->e_machine) != EM_ARM ||
	    get_unaligned_le32(&ehdr->e_version) != EV_CURRENT ||
	    get_unaligned_le32(&ehdr->e_entry) ||
	    get_unaligned_le16(&ehdr->e_ehsize) != sizeof(*ehdr) ||
	    get_unaligned_le16(&ehdr->e_phentsize) != sizeof(struct elf32_phdr))
		return -ENOEXEC;

	phoff = get_unaligned_le32(&ehdr->e_phoff);
	phnum = get_unaligned_le16(&ehdr->e_phnum);
	headers = array_size(phnum, sizeof(struct elf32_phdr));
	if (!phnum || phoff < sizeof(*ehdr) || phoff > fw->size ||
	    headers > fw->size - phoff)
		return -ENOEXEC;

	memset_io(image, 0, image_size);
	for (i = 0; i < phnum; i++) {
		const struct elf32_phdr *ph = (const struct elf32_phdr *)(fw->data + phoff +
							   i * sizeof(*ph));
		u32 addr = get_unaligned_le32(&ph->p_vaddr);
		u32 offset = get_unaligned_le32(&ph->p_offset);
		u32 filesz = get_unaligned_le32(&ph->p_filesz);
		u32 memsz = get_unaligned_le32(&ph->p_memsz);

		if (get_unaligned_le32(&ph->p_type) != PT_LOAD)
			continue;
		if (addr != get_unaligned_le32(&ph->p_paddr) ||
		    addr < image_end || addr > image_size || !memsz ||
		    memsz > image_size - addr || filesz > memsz ||
		    offset > fw->size || filesz > fw->size - offset)
			return -ENOEXEC;
		if (!image_end && (addr || filesz < sizeof(u32) ||
				   !(get_unaligned_le32(&ph->p_flags) & PF_X)))
			return -ENOEXEC;

		if (filesz)
			memcpy_toio(image + addr, fw->data + offset, filesz);
		image_end = addr + (size_t)memsz;
	}

	return image_end ? 0 : -ENOEXEC;
}

static int camss_icp_map_memory(struct camss_icp *icp)
{
	struct device *dev = icp->dev;
	struct sg_table sgt;
	ssize_t mapped;
	int ret;

	ret = iommu_map(icp->domain, ICP_FW_IOVA, icp->fw_region.start, ICP_FW_SIZE,
			IOMMU_READ | IOMMU_WRITE | IOMMU_PRIV, GFP_KERNEL);
	if (ret)
		return ret;

	icp->hfi_mem = dma_alloc_coherent(dev, ICP_HFI_REGION_SIZE, &icp->hfi_dma,
					  GFP_KERNEL);
	if (!icp->hfi_mem) {
		ret = -ENOMEM;
		goto unmap_firmware;
	}

	/* The A5 uses the original shared-memory and heap aperture. */
	ret = dma_get_sgtable(dev, &sgt, icp->hfi_mem, icp->hfi_dma,
			      ICP_HFI_REGION_SIZE);
	if (ret)
		goto free_hfi;

	mapped = iommu_map_sgtable(icp->domain, ICP_HFI_REGION_IOVA, &sgt,
				   IOMMU_READ | IOMMU_WRITE | IOMMU_NOEXEC);
	sg_free_table(&sgt);
	if (mapped == ICP_HFI_REGION_SIZE)
		return 0;

	if (mapped > 0)
		iommu_unmap(icp->domain, ICP_HFI_REGION_IOVA, mapped);
	ret = mapped < 0 ? mapped : -EIO;
free_hfi:
	dma_free_coherent(dev, ICP_HFI_REGION_SIZE, icp->hfi_mem, icp->hfi_dma);
unmap_firmware:
	iommu_unmap(icp->domain, ICP_FW_IOVA, ICP_FW_SIZE);
	return ret;
}

static void camss_icp_unmap_memory(struct camss_icp *icp)
{
	iommu_unmap(icp->domain, ICP_HFI_REGION_IOVA, ICP_HFI_REGION_SIZE);
	dma_free_coherent(icp->dev, ICP_HFI_REGION_SIZE, icp->hfi_mem, icp->hfi_dma);
	iommu_unmap(icp->domain, ICP_FW_IOVA, ICP_FW_SIZE);
}

static void camss_icp_shutdown(struct camss_icp *icp)
{
	int ret;

	ramoops_boot_progress("A5 shutdown start\n");
	/*
	 * Holding the engine resets also stalls other CAMNOC clients.
	 * Reset all bus masters once the running A5 has entered WFI and
	 * stopped, even on recovery. Keep the HFI fault for the caller.
	 */
	if (camss_icp_hfi_stop(&icp->hfi) && icp->running) {
		ret = reset_control_reset(icp->reset);
		ramoops_boot_progress("A5 cleanup: block reset pulse %d\n", ret);
	} else {
		ret = reset_control_assert(icp->reset);
		ramoops_boot_progress("A5 cleanup: block reset held %d\n", ret);
	}
	if (ret) {
		dev_err(icp->dev, "failed to reset camera blocks: %d\n", ret);
		pm_runtime_put_sync_suspend(icp->dev);
	} else {
		/* The following engine queries share the CAMNOC paths. */
		pm_runtime_put_autosuspend(icp->dev);
	}
	camss_icp_unmap_memory(icp);
	ramoops_boot_progress("A5 cleanup: memory released\n");
	icp->running = false;
}

int camss_icp_open(struct camss_icp *icp, struct camss_icp_caps *caps)
{
	const struct firmware *fw;
	int ret = 0;

	mutex_lock(&icp->lock);
	if (refcount_read(&icp->users)) {
		ret = READ_ONCE(icp->hfi.fault);
		if (!ret)
			refcount_inc(&icp->users);
		goto out;
	}

	ret = request_firmware(&fw, icp->fw_name, icp->dev);
	if (ret)
		goto out;

	ret = camss_icp_load_elf(fw, icp->fw_image, ICP_FW_SIZE);
	release_firmware(fw);
	if (ret)
		goto out;

	/* Complete the image writes before releasing the A5 from reset. */
	wmb();
	ramoops_boot_progress("A5 map start\n");
	ret = camss_icp_map_memory(icp);
	if (ret)
		goto out;

	ret = pm_runtime_resume_and_get(icp->dev);
	if (ret)
		goto unmap;

	ret = reset_control_reset(icp->reset);
	ramoops_boot_progress("A5 reset issued\n");
	if (ret)
		goto put_pm;

	ret = camss_icp_hfi_start(&icp->hfi, icp->hfi_mem, icp->ubwc, &icp->caps);
	if (ret) {
		dev_err(icp->dev, "A5 startup failed: %d, host IRQ %s\n",
			ret, icp->hfi.irq_enabled ? "enabled" : "disabled");
		ramoops_boot_progress("A5 cleanup: start error=%d\n", ret);
		camss_icp_shutdown(icp);
		dev_notice(icp->dev, "A5 startup cleanup complete\n");
		goto out;
	}

	refcount_set(&icp->users, 1);
	ramoops_boot_progress("A5 HFI online\n");
	icp->caps_valid = true;
	icp->running = true;
out:
	if (!ret && caps)
		*caps = icp->caps;
	mutex_unlock(&icp->lock);
	return ret;

put_pm:
	pm_runtime_put_sync_suspend(icp->dev);
unmap:
	camss_icp_unmap_memory(icp);
	goto out;
}

int camss_icp_query_caps(struct camss_icp *icp, struct camss_icp_caps *caps)
{
	int ret;

	scoped_guard(mutex, &icp->lock) {
		if (icp->caps_valid) {
			*caps = icp->caps;
			return 0;
		}
	}

	ret = camss_icp_open(icp, caps);
	if (!ret)
		camss_icp_close(icp);

	return ret;
}

void camss_icp_close(struct camss_icp *icp)
{
	mutex_lock(&icp->lock);
	if (refcount_dec_and_test(&icp->users) && icp->running)
		camss_icp_shutdown(icp);
	mutex_unlock(&icp->lock);
}

static int camss_icp_check_fault(struct camss_icp *icp, int ret)
{
	int fault = READ_ONCE(icp->hfi.fault);

	if (fault)
		camss_icp_shutdown(icp);

	return ret ?: fault;
}

int camss_icp_session_create(struct camss_icp *icp, enum camss_icp_engine engine,
			     struct camss_icp_session *session)
{
	int ret;

	guard(mutex)(&icp->lock);
	if (!icp->running)
		return -EIO;

	ret = camss_icp_hfi_create(&icp->hfi, engine, session);
	return camss_icp_check_fault(icp, ret);
}

int camss_icp_session_configure(struct camss_icp *icp,
				const struct camss_icp_session *session,
				const union camss_icp_config *config,
				struct camss_icp_config_result *result)
{
	int ret;

	guard(mutex)(&icp->lock);
	if (!icp->running)
		return -EIO;

	ret = camss_icp_hfi_configure(&icp->hfi, session, config, result);
	if (ret)
		camss_icp_hfi_invalidate(&icp->hfi, ret);
	return camss_icp_check_fault(icp, ret);
}

static void camss_icp_boot_bw(struct camss_icp *icp)
{
	icp->paths[1].avg_bw = ICP_BOOT_AXI_BW;
	icp->paths[1].peak_bw = ICP_BOOT_AXI_BW;
	icp->paths[2].peak_bw = ICP_MIN_CAMNOC_PEAK;
}

static int camss_icp_set_bw(struct icc_bulk_data *path, u32 avg, u32 peak)
{
	int ret;

	if (avg == path->avg_bw && peak == path->peak_bw)
		return 0;

	ret = icc_set_bw(path->path, avg, peak);
	if (ret)
		return ret;

	path->avg_bw = avg;
	path->peak_bw = peak;
	return 0;
}

static int camss_icp_apply_vote(struct camss_icp *icp, enum camss_icp_engine engine,
				const struct camss_icp_vote *vote)
{
	bool bps = engine == CAMSS_ICP_BPS;
	struct clk *clock = bps ? icp->bps_clock : icp->ipe_clock;
	unsigned long boot_rate = bps ? icp->bps_boot_rate : icp->ipe_boot_rate;
	unsigned long *cached_rate = bps ? &icp->bps_rate : &icp->ipe_rate;
	unsigned long other_rate = bps ? icp->ipe_rate : icp->bps_rate;
	unsigned long other_boot = bps ? icp->ipe_boot_rate : icp->bps_boot_rate;
	unsigned long target_rate;
	u32 avg_bw, peak_bw, target_level;
	u64 rate;
	int ret;

	if (!vote->budget_ns)
		return 0;
	if (vote->peak_bps > ICP_MAX_BPS || vote->average_bps > vote->peak_bps)
		return -ERANGE;

	rate = div64_u64((u64)vote->frame_cycles * NSEC_PER_SEC, vote->budget_ns);
	/* The frame budget is a performance target, not a clock table entry. */
	target_rate = clamp_t(u64, rate, boot_rate, ICP_MAX_CORE_HZ);
	target_level = (target_rate > boot_rate || other_rate > other_boot) ?
		       RPMH_REGULATOR_LEVEL_NOM : RPMH_REGULATOR_LEVEL_SVS;

	if (target_level > icp->mmcx_level) {
		ret = dev_pm_genpd_set_performance_state(icp->pds->pd_devs[ICP_PD_MMCX],
							 target_level);
		if (ret)
			return ret;
		icp->mmcx_level = target_level;
	}

	if (target_rate != *cached_rate) {
		ret = clk_set_rate(clock, target_rate);
		if (ret)
			return ret;
		*cached_rate = target_rate;
	}

	if (target_level < icp->mmcx_level) {
		ret = dev_pm_genpd_set_performance_state(icp->pds->pd_devs[ICP_PD_MMCX],
							 target_level);
		if (ret)
			return ret;
		icp->mmcx_level = target_level;
	}

	avg_bw = max_t(u32, Bps_to_icc(vote->average_bps), ICP_BOOT_AXI_BW);
	peak_bw = max_t(u32, Bps_to_icc(vote->peak_bps), ICP_BOOT_AXI_BW);
	ret = camss_icp_set_bw(&icp->paths[1], avg_bw, peak_bw);
	if (ret)
		return ret;

	/* CAMNOC carries uncompressed pixels even when DDR uses UBWC. */
	return camss_icp_set_bw(&icp->paths[2], 0, max(peak_bw, ICP_MIN_CAMNOC_PEAK));
}

int camss_icp_session_process(struct camss_icp *icp,
			      const struct camss_icp_session *session,
			      const union camss_icp_frame *frame, u64 request_id,
			      const struct camss_icp_vote *vote)
{
	int ret;

	guard(mutex)(&icp->lock);
	if (!icp->running)
		return -EIO;

	ret = camss_icp_apply_vote(icp, session->engine, vote);
	if (ret)
		return ret;

	ret = camss_icp_hfi_process(&icp->hfi, session, frame, request_id);
	return camss_icp_check_fault(icp, ret);
}

int camss_icp_session_map(struct camss_icp *icp,
			  const struct camss_icp_session *session,
			  u32 address, u32 length, bool map)
{
	int ret;

	guard(mutex)(&icp->lock);
	if (!icp->running)
		return -EIO;

	ret = camss_icp_hfi_map(&icp->hfi, session, address, length, map);
	if (ret)
		camss_icp_hfi_invalidate(&icp->hfi, ret);

	return camss_icp_check_fault(icp, ret);
}

int camss_icp_session_abort(struct camss_icp *icp,
			    const struct camss_icp_session *session)
{
	int ret;

	guard(mutex)(&icp->lock);
	if (!icp->running)
		return -EIO;

	ret = camss_icp_hfi_abort(&icp->hfi, session);
	if (ret)
		camss_icp_hfi_invalidate(&icp->hfi, ret);

	return camss_icp_check_fault(icp, ret);
}

int camss_icp_session_destroy(struct camss_icp *icp,
			      struct camss_icp_session *session)
{
	int ret = 0;

	guard(mutex)(&icp->lock);
	if (icp->running) {
		ret = camss_icp_hfi_destroy(&icp->hfi, session);
		if (ret)
			camss_icp_hfi_invalidate(&icp->hfi, ret);
		camss_icp_check_fault(icp, ret);
	}
	session->firmware_handle = 0;

	return ret;
}

static int camss_icp_runtime_resume(struct device *dev)
{
	struct camss_icp *icp = dev_get_drvdata(dev);
	u32 perf = RPMH_REGULATOR_LEVEL_SVS;
	int ret;

	if (icp->ipe_rate > icp->ipe_boot_rate || icp->bps_rate > icp->bps_boot_rate)
		perf = RPMH_REGULATOR_LEVEL_NOM;

	ret = dev_pm_genpd_set_performance_state(icp->pds->pd_devs[ICP_PD_MMCX],
						 perf);
	if (ret)
		return ret;
	icp->mmcx_level = perf;

	ret = icc_bulk_set_bw(ARRAY_SIZE(icp->paths), icp->paths);
	if (ret)
		goto clear_perf;

	ret = icc_bulk_enable(ARRAY_SIZE(icp->paths), icp->paths);
	if (ret)
		goto clear_perf;

	ret = clk_bulk_prepare_enable(icp->num_clocks, icp->clocks);
	if (!ret)
		return 0;

	icc_bulk_disable(ARRAY_SIZE(icp->paths), icp->paths);
clear_perf:
	dev_pm_genpd_set_performance_state(icp->pds->pd_devs[ICP_PD_MMCX], 0);
	icp->mmcx_level = 0;
	return ret;
}

static int camss_icp_runtime_suspend(struct device *dev)
{
	struct camss_icp *icp = dev_get_drvdata(dev);

	ramoops_boot_progress("A5 runtime suspend enter ipe=%lu bps=%lu\n",
			      icp->ipe_rate, icp->bps_rate);
	if (icp->ipe_rate != icp->ipe_boot_rate &&
	    !clk_set_rate(icp->ipe_clock, icp->ipe_boot_rate))
		icp->ipe_rate = icp->ipe_boot_rate;
	if (icp->bps_rate != icp->bps_boot_rate &&
	    !clk_set_rate(icp->bps_clock, icp->bps_boot_rate))
		icp->bps_rate = icp->bps_boot_rate;

	ramoops_boot_progress("A5 clock disable ipe=%lu bps=%lu\n",
			      icp->ipe_rate, icp->bps_rate);
	clk_bulk_disable_unprepare(icp->num_clocks, icp->clocks);
	ramoops_boot_progress("A5 clocks off\n");
	camss_icp_boot_bw(icp);
	icc_bulk_disable(ARRAY_SIZE(icp->paths), icp->paths);
	ramoops_boot_progress("A5 interconnects off\n");
	dev_pm_genpd_set_performance_state(icp->pds->pd_devs[ICP_PD_MMCX], 0);
	icp->mmcx_level = 0;
	ramoops_boot_progress("A5 runtime suspend done\n");

	return 0;
}

static int camss_icp_suspend(struct device *dev)
{
	struct camss_icp *icp = dev_get_drvdata(dev);

	if (refcount_read(&icp->users))
		return -EBUSY;

	return pm_runtime_force_suspend(dev);
}

static int camss_icp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camss_icp *icp;
	void __iomem *base;
	int num_paths = ARRAY_SIZE(icp->paths);
	int irq, ret;

	icp = devm_kzalloc(dev, sizeof(*icp), GFP_KERNEL);
	if (!icp)
		return -ENOMEM;

	icp->dev = dev;
	mutex_init(&icp->lock);
	platform_set_drvdata(pdev, icp);

	icp->domain = iommu_get_domain_for_dev(dev);
	if (!icp->domain || !iommu_is_dma_domain(icp->domain))
		return dev_err_probe(dev, -ENODEV, "translated IOMMU domain required\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Keep userspace buffers clear of the HFI queues and secondary heap. */
	icp->shared = devm_gen_pool_create(dev, PAGE_SHIFT, dev_to_node(dev), NULL);
	if (IS_ERR(icp->shared))
		return PTR_ERR(icp->shared);

	ret = gen_pool_add(icp->shared, ICP_HFI_SHARED_IOVA,
			   ICP_HFI_REGION_IOVA - ICP_HFI_SHARED_IOVA, dev_to_node(dev));
	if (ret)
		return ret;

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "firmware",
							&icp->fw_region);
	if (ret)
		return ret;
	if (resource_size(&icp->fw_region) != ICP_FW_SIZE ||
	    !PAGE_ALIGNED(icp->fw_region.start))
		return -EINVAL;

	icp->fw_image = devm_ioremap_wc(dev, icp->fw_region.start, ICP_FW_SIZE);
	if (!icp->fw_image)
		return -ENOMEM;

	ret = device_property_read_string(dev, "firmware-name", &icp->fw_name);
	if (ret)
		return ret;
	ret = device_property_read_u32_array(dev, "qcom,ubwc-config", icp->ubwc,
					     ARRAY_SIZE(icp->ubwc));
	if (ret)
		return ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	icp->reset = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(icp->reset))
		return dev_err_probe(dev, PTR_ERR(icp->reset), "camera resets unavailable\n");

	icp->num_clocks = devm_clk_bulk_get_all(dev, &icp->clocks);
	if (icp->num_clocks <= 0)
		return dev_err_probe(dev, icp->num_clocks ?: -EINVAL,
				     "camera clocks unavailable\n");
	icp->ipe_clock = devm_clk_get(dev, "ipe0");
	if (IS_ERR(icp->ipe_clock))
		return PTR_ERR(icp->ipe_clock);
	icp->bps_clock = devm_clk_get(dev, "bps");
	if (IS_ERR(icp->bps_clock))
		return PTR_ERR(icp->bps_clock);
	icp->ipe_boot_rate = clk_get_rate(icp->ipe_clock);
	icp->bps_boot_rate = clk_get_rate(icp->bps_clock);
	icp->ipe_rate = icp->ipe_boot_rate;
	icp->bps_rate = icp->bps_boot_rate;

	ret = devm_pm_domain_attach_list(dev, NULL, &icp->pds);
	if (ret != ICP_PD_COUNT)
		return dev_err_probe(dev, ret < 0 ? ret : -EINVAL,
				     "camera power domains unavailable\n");

	icp->paths[0].name = "ahb";
	icp->paths[0].peak_bw = ICP_BOOT_AHB_PEAK;
	icp->paths[1].name = "axi";
	icp->paths[2].name = "camnoc";
	camss_icp_boot_bw(icp);

	/* Older device trees only describe the configuration and DDR paths. */
	if (of_property_match_string(dev->of_node, "interconnect-names",
				     icp->paths[2].name) == -ENODATA)
		num_paths--;
	ret = devm_of_icc_bulk_get(dev, num_paths, icp->paths);
	if (ret)
		return dev_err_probe(dev, ret, "camera interconnects unavailable\n");

	icc_bulk_disable(ARRAY_SIZE(icp->paths), icp->paths);
	ret = icc_bulk_set_bw(ARRAY_SIZE(icp->paths), icp->paths);
	if (ret)
		return ret;

	ret = camss_icp_hfi_probe(&icp->hfi, dev, base, irq);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	return devm_pm_runtime_enable(dev);
}

static const struct dev_pm_ops camss_icp_pm_ops = {
	RUNTIME_PM_OPS(camss_icp_runtime_suspend, camss_icp_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(camss_icp_suspend, pm_runtime_force_resume)
};

static const struct of_device_id camss_icp_of_match[] = {
	{ .compatible = "qcom,sm8150-cam-icp" },
	{ .compatible = "" }
};

static struct platform_driver camss_icp_driver = {
	.probe = camss_icp_probe,
	.driver = {
		.name = "qcom-sm8150-cam-icp",
		.of_match_table = camss_icp_of_match,
		.pm = pm_ptr(&camss_icp_pm_ops),
	},
};
builtin_platform_driver(camss_icp_driver);
