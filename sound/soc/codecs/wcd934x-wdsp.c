// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2016-2018, The Linux Foundation. All rights reserved. */
/* Hardware sequencing derived from Qualcomm's WCD934x DSP controller. */

#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/kobject.h>
#include <linux/kref.h>
#include <linux/mfd/wcd934x/registers.h>
#include <linux/mfd/wcd934x/wcd934x.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rpmsg/qcom_glink_spi.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "wcd934x-wdsp.h"

#define WCD_DSP_FW_NAME		"cpe_9340.mdt"
#define WCD_DSP_ENTRY		0x20100000
#define WCD_DSP_SPI_RAM		0x100000
#define WCD_DSP_RAM_SIZE	(SZ_1M - 128)
#define WCD_DSP_AON_SIZE	SZ_512K
#define WCD_DSP_FLL_LOCK	BIT(0)
#define WCD_DSP_WDOG_BITE	BIT(0)
#define WCD_DSP_BOOT_MS		3000

struct wcd934x_wdsp {
	struct device *dev;
	struct regmap *regmap;
	struct wcd934x_wdsp_spi *spi;
	struct qcom_glink_spi *glink;
	struct completion boot_done;
	struct work_struct fault_work;
	struct mutex lock; /* Firmware state and consumer votes. */
	struct kref ref;
	struct miscdevice control;
	struct kobject boot_kobj;
	unsigned int users;
	unsigned int boot_votes;
	int ipc_irq;
	int err_irq;
	bool clocked;
	bool irq_enabled;
	bool irq_wake;
	bool running;
	bool fault;
	bool removed;
};

struct wcd934x_wdsp_file {
	struct wcd934x_wdsp *dsp;
	unsigned int votes;
};

struct wcd_dsp_reg {
	unsigned int reg;
	u8 mask;
	u8 value;
};

static int wcd_dsp_apply(struct regmap *map, const struct wcd_dsp_reg *seq,
			 size_t count, bool shutdown)
{
	int err = 0;
	int ret;

	for (size_t i = 0; i < count; i++) {
		if (seq[i].mask == U8_MAX)
			ret = regmap_write(map, seq[i].reg, seq[i].value);
		else
			ret = regmap_write_bits(map, seq[i].reg, seq[i].mask,
						seq[i].value);
		if (ret) {
			if (!shutdown)
				return ret;
			err = ret;
		}
	}

	return err;
}

static int wcd_dsp_enable_fll(struct regmap *map)
{
	static const struct wcd_dsp_reg init[] = {
		{ WCD934X_CODEC_CPR_SVS_CX_VDD, 0xff, 0x7c },
		{ WCD934X_CODEC_CPR_SVS2_CX_VDD, 0xff, 0x58 },
		{ WCD934X_CODEC_CPR_SVS2_MIN_CX_VDD, 0xff, 0x2c },
		{ WCD934X_CPE_SS_PWR_SYS_PSTATE_CTL_0, 0x01, 0x01 },
		{ WCD934X_CPE_SS_CPAR_CTL, 0x04, 0x00 },
		{ WCD934X_CPE_SS_CPE_CTL, 0x07, 0x00 },
		{ WCD934X_CLK_SYS_MCLK2_PRG1, 0x80, 0x80 },
		{ WCD934X_CPE_FLL_USER_CTL_5, 0xf3, 0x13 },
		{ WCD934X_CPE_FLL_L_VAL_CTL_0, 0xff, 0x50 },
		{ WCD934X_CPE_SS_CPAR_CTL, 0x02, 0x02 },
		{ WCD934X_CPE_FLL_USER_CTL_6, 0xff, 0x6d },
		{ WCD934X_CPE_FLL_USER_CTL_7, 0xff, 0x00 },
		{ WCD934X_CPE_FLL_FLL_MODE, 0xe0, 0x80 },
		{ WCD934X_CPE_SS_CPAR_CFG, 0x04, 0x04 },
	};
	static const struct wcd_dsp_reg enable[] = {
		{ WCD934X_CPE_FLL_FLL_MODE, 0x60, 0x20 },
		{ WCD934X_CPE_SS_CPAR_CFG, 0x04, 0x00 },
		{ WCD934X_TEST_DEBUG_LVAL_NOM_LOW, 0xff, 0x90 },
		{ WCD934X_TEST_DEBUG_LVAL_NOM_HIGH, 0xff, 0x00 },
		{ WCD934X_TEST_DEBUG_LVAL_SVS_SVS2_LOW, 0xff, 0x50 },
		{ WCD934X_TEST_DEBUG_LVAL_SVS_SVS2_HIGH, 0xff, 0x00 },
		{ WCD934X_CPE_SS_PWR_CPEFLL_CTL, 0x03, 0x03 },
		{ WCD934X_CPE_SS_CPE_CTL, 0x05, 0x05 },
		{ WCD934X_CODEC_RPM_CLK_GATE, 0x10, 0x00 },
		{ WCD934X_CPE_SS_CPAR_CTL, 0x03, 0x03 },
	};
	unsigned int status;
	int ret;

	ret = wcd_dsp_apply(map, init, ARRAY_SIZE(init), false);
	if (ret)
		return ret;

	/* The lock indication is valid after the first calibration interval. */
	usleep_range(1000, 1100);
	ret = regmap_read_poll_timeout(map, WCD934X_CPE_FLL_STATUS_3, status,
				       status & WCD_DSP_FLL_LOCK, 1000, 5000);
	if (ret)
		return ret;

	return wcd_dsp_apply(map, enable, ARRAY_SIZE(enable), false);
}

static int wcd_dsp_enable_ram(struct regmap *map, bool switchable)
{
	static const struct wcd_dsp_reg power[] = {
		{ WCD934X_CPE_SS_SOC_SW_COLLAPSE_CTL, 0x04, 0x00 },
		{ WCD934X_TEST_DEBUG_MEM_CTRL, 0x80, 0x80 },
		{ WCD934X_CPE_SS_SOC_SW_COLLAPSE_CTL, 0x01, 0x01 },
	};
	unsigned int status;
	unsigned int first = WCD934X_CPE_SS_PWR_CPE_SYSMEM_SHUTDOWN_0;
	int ret;

	if (switchable) {
		ret = wcd_dsp_apply(map, power, ARRAY_SIZE(power), false);
		if (ret)
			return ret;

		usleep_range(100, 150);
		ret = regmap_read_poll_timeout(map, WCD934X_CPE_SS_SOC_SW_COLLAPSE_CTL,
					       status, status & BIT(1), 100, 3000);
		if (ret)
			return ret;

		first = WCD934X_CPE_SS_PWR_CPE_SYSMEM_SHUTDOWN_2;
	}

	/* Bring up one memory bank at a time to limit the inrush current. */
	for (unsigned int reg = first; reg < first + 2; reg++) {
		for (unsigned int mask = 0xfe; mask; mask = (mask << 1) & 0xff) {
			ret = regmap_write(map, reg, mask);
			if (ret)
				return ret;
		}
		ret = regmap_write(map, reg, 0);
		if (ret)
			return ret;
	}

	if (switchable) {
		ret = regmap_write(map, WCD934X_CPE_SS_PWR_CPE_DRAM1_SHUTDOWN, 0x05);
		if (ret)
			return ret;
	}

	ret = regmap_write(map, WCD934X_CPE_SS_PWR_CPE_SYSMEM_DEEPSLP_0, 0xff);
	if (ret)
		return ret;
	return regmap_write(map, WCD934X_CPE_SS_PWR_CPE_SYSMEM_DEEPSLP_1, 0x0f);
}

static void wcd_dsp_power_down(struct wcd934x_wdsp *dsp)
{
	static const struct wcd_dsp_reg power_off[] = {
		{ WCD934X_CPE_SS_SS_ERROR_INT_MASK_0A, 0xff, 0xff },
		{ WCD934X_CPE_SS_WDOG_CFG, 0x3f, 0x01 },
		{ WCD934X_CPE_SS_CPE_CTL, 0x02, 0x00 },
		{ WCD934X_CPE_SS_PWR_SYS_PSTATE_CTL_0, 0x01, 0x01 },
		{ WCD934X_CPE_SS_PWR_CPE_SYSMEM_SHUTDOWN_3, 0xff, 0xff },
		{ WCD934X_CPE_SS_PWR_CPE_SYSMEM_SHUTDOWN_2, 0xff, 0xff },
		{ WCD934X_CPE_SS_PWR_CPE_DRAM1_SHUTDOWN, 0xff, 0x07 },
		{ WCD934X_CPE_SS_SOC_SW_COLLAPSE_CTL, 0x01, 0x00 },
		{ WCD934X_TEST_DEBUG_MEM_CTRL, 0x80, 0x00 },
		{ WCD934X_CPE_SS_PWR_CPE_SYSMEM_SHUTDOWN_1, 0xff, 0xff },
		{ WCD934X_CPE_SS_PWR_CPE_SYSMEM_SHUTDOWN_0, 0xff, 0xff },
		{ WCD934X_CPE_SS_PWR_CPE_SYSMEM_DEEPSLP_0, 0xff, 0xff },
		{ WCD934X_CPE_SS_PWR_CPE_SYSMEM_DEEPSLP_1, 0xff, 0x0f },
		{ WCD934X_CPE_SS_CPAR_CTL, 0x03, 0x00 },
		{ WCD934X_CODEC_RPM_CLK_GATE, 0x10, 0x10 },
		{ WCD934X_CPE_SS_CPE_CTL, 0x05, 0x00 },
		{ WCD934X_CPE_FLL_FLL_MODE, 0xff, 0x20 },
		{ WCD934X_CPE_SS_CPAR_CFG, 0x04, 0x00 },
		{ WCD934X_CLK_SYS_MCLK2_PRG1, 0x80, 0x00 },
		{ WCD934X_CPE_SS_CPAR_CTL, 0x04, 0x04 },
	};
	int ret;

	lockdep_assert_held(&dsp->lock);
	if (dsp->irq_wake) {
		disable_irq_wake(dsp->ipc_irq);
		dsp->irq_wake = false;
	}
	if (dsp->irq_enabled) {
		disable_irq(dsp->ipc_irq);
		disable_irq(dsp->err_irq);
		dsp->irq_enabled = false;
	}

	qcom_glink_spi_stop(dsp->glink);
	dsp->running = false;
	if (!dsp->clocked)
		return;

	wcd934x_wdsp_spi_unprepare(dsp->spi);
	ret = wcd_dsp_apply(dsp->regmap, power_off, ARRAY_SIZE(power_off), true);
	if (ret)
		dev_warn(dsp->dev, "WDSP shutdown register write failed: %d\n", ret);
	wcd934x_wdsp_rco_put(dsp->dev);
	dsp->clocked = false;
}

static bool wcd_dsp_validate_elf(const struct firmware *fw)
{
	const struct elf32_hdr *ehdr = (const void *)fw->data;
	const struct elf32_phdr *phdr;
	u32 prev_end = WCD_DSP_ENTRY;
	bool entry = false;
	bool data = false;

	if (fw->size < sizeof(*ehdr) ||
	    memcmp(ehdr->e_ident, ELFMAG, SELFMAG) ||
	    ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_ident[EI_DATA] != ELFDATA2LSB ||
	    ehdr->e_ident[EI_VERSION] != EV_CURRENT ||
	    ehdr->e_type != ET_EXEC || ehdr->e_machine != EM_XTENSA ||
	    ehdr->e_version != EV_CURRENT || ehdr->e_entry != WCD_DSP_ENTRY ||
	    ehdr->e_ehsize != sizeof(*ehdr) || ehdr->e_phoff != sizeof(*ehdr) ||
	    ehdr->e_phentsize != sizeof(*phdr) || ehdr->e_phnum > 100 ||
	    ehdr->e_phnum > (fw->size - sizeof(*ehdr)) / sizeof(*phdr))
		return false;

	phdr = (const void *)(fw->data + ehdr->e_phoff);
	for (unsigned int i = 0; i < ehdr->e_phnum; i++, phdr++) {
		u32 end;

		if (!phdr->p_memsz && !phdr->p_filesz)
			continue;

		if (phdr->p_type != PT_LOAD || phdr->p_filesz > phdr->p_memsz ||
		    !phdr->p_flags || (phdr->p_flags & ~(PF_R | PF_W | PF_X)) ||
		    phdr->p_filesz > U32_MAX - phdr->p_offset ||
		    phdr->p_vaddr != phdr->p_paddr || phdr->p_paddr < prev_end ||
		    !IS_ALIGNED(phdr->p_paddr | phdr->p_memsz | phdr->p_filesz, 4) ||
		    check_add_overflow(phdr->p_paddr, phdr->p_memsz, &end) ||
		    end > WCD_DSP_ENTRY + WCD_DSP_RAM_SIZE ||
		    (!(phdr->p_flags & PF_W) && end > WCD_DSP_ENTRY + WCD_DSP_AON_SIZE))
			return false;

		prev_end = end;
		if (phdr->p_flags & PF_W)
			data = true;
		else if (phdr->p_paddr == WCD_DSP_ENTRY &&
			 (phdr->p_flags & PF_X) && phdr->p_filesz)
			entry = true;
	}

	return entry && data;
}

static int wcd_dsp_load_ram(struct wcd934x_wdsp *dsp,
			    const struct firmware *fw, const u8 *image,
			    bool writable)
{
	const struct elf32_hdr *ehdr = (const void *)fw->data;
	const struct elf32_phdr *phdr = (const void *)(fw->data + ehdr->e_phoff);
	unsigned int offset;
	int ret;

	for (unsigned int i = 0; i < ehdr->e_phnum; i++, phdr++) {
		if (!phdr->p_memsz || !!(phdr->p_flags & PF_W) != writable)
			continue;

		offset = phdr->p_paddr - WCD_DSP_ENTRY;
		ret = wcd934x_wdsp_spi_write(dsp->spi, WCD_DSP_SPI_RAM + offset,
					     image + offset, phdr->p_memsz);
		if (ret)
			return ret;
	}

	return 0;
}

static int wcd_dsp_start(struct wcd934x_wdsp *dsp,
			 const struct firmware *fw, const u8 *image)
{
	static const struct wcd_dsp_reg prepare_boot[] = {
		{ WCD934X_CPE_SS_WDOG_CFG, 0x3f, 0x21 },
		{ WCD934X_CPE_SS_SS_ERROR_INT_CLEAR_0A, 0xff, 0xff },
		{ WCD934X_CPE_SS_SS_ERROR_INT_CLEAR_0B, 0xff, 0xff },
		{ WCD934X_CPE_SS_SS_ERROR_INT_MASK_0A, 0xff, 0xfe },
		{ WCD934X_CPE_SS_SS_ERROR_INT_MASK_0B, 0xff, 0xff },
		{ WCD934X_INTR_PIN1_CLEAR0 + 2, 0xff, BIT(7) },
		{ WCD934X_INTR_PIN1_CLEAR0 + 3, 0xff, BIT(5) },
	};
	static const struct wcd_dsp_reg finish_boot[] = {
		{ WCD934X_CPE_SS_WDOG_CFG, 0x10, 0x10 },
		{ WCD934X_CPE_SS_PWR_SYS_PSTATE_CTL_0, 0x01, 0x00 },
	};
	struct regmap *map = dsp->regmap;
	int ret;

	lockdep_assert_held(&dsp->lock);
	ret = wcd934x_wdsp_rco_get(dsp->dev);
	if (ret)
		return ret;

	dsp->clocked = true;
	ret = wcd_dsp_enable_fll(map);
	if (ret)
		return ret;
	ret = wcd934x_wdsp_spi_prepare(dsp->spi);
	if (ret)
		return ret;

	ret = wcd_dsp_enable_ram(map, false);
	if (ret)
		return ret;
	ret = wcd_dsp_load_ram(dsp, fw, image, false);
	if (ret)
		return ret;

	ret = wcd_dsp_enable_ram(map, true);
	if (ret)
		return ret;
	ret = wcd_dsp_load_ram(dsp, fw, image, true);
	if (ret)
		return ret;

	ret = wcd_dsp_apply(map, prepare_boot, ARRAY_SIZE(prepare_boot), false);
	if (ret)
		return ret;

	WRITE_ONCE(dsp->fault, false);
	reinit_completion(&dsp->boot_done);
	enable_irq(dsp->ipc_irq);
	enable_irq(dsp->err_irq);
	dsp->irq_enabled = true;
	ret = regmap_write_bits(map, WCD934X_CPE_SS_CPE_CTL, 0x02, 0x02);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&dsp->boot_done,
					 msecs_to_jiffies(WCD_DSP_BOOT_MS)))
		return -ETIMEDOUT;
	if (READ_ONCE(dsp->fault))
		return -EIO;

	ret = wcd_dsp_apply(map, finish_boot, ARRAY_SIZE(finish_boot), false);
	if (ret)
		return ret;

	ret = enable_irq_wake(dsp->ipc_irq);
	if (ret)
		return ret;
	dsp->irq_wake = true;

	ret = qcom_glink_spi_start(dsp->glink);
	if (ret)
		return ret;
	if (READ_ONCE(dsp->fault))
		return -EIO;

	dsp->running = true;
	return 0;
}

static int wcd_dsp_boot(struct wcd934x_wdsp *dsp)
{
	const struct firmware *fw;
	int ret;

	u8 *image __free(kvfree) = NULL;

	ret = request_firmware_direct(&fw, WCD_DSP_FW_NAME, dsp->dev);
	if (ret)
		return ret;

	if (!wcd_dsp_validate_elf(fw)) {
		ret = -ENOEXEC;
		goto out;
	}

	image = kvzalloc(WCD_DSP_RAM_SIZE, GFP_KERNEL);
	if (!image) {
		ret = -ENOMEM;
		goto out;
	}

	ret = qcom_mdt_load_no_init(dsp->dev, fw, WCD_DSP_FW_NAME, image,
				    WCD_DSP_ENTRY, WCD_DSP_RAM_SIZE, NULL);
	if (ret)
		goto out;

	ret = wcd_dsp_start(dsp, fw, image);
	if (ret)
		wcd_dsp_power_down(dsp);
out:
	release_firmware(fw);
	if (ret)
		dev_err(dsp->dev, "WDSP boot failed: %d\n", ret);
	return ret;
}

static void wcd_dsp_fault_work(struct work_struct *work)
{
	struct wcd934x_wdsp *dsp = container_of(work, struct wcd934x_wdsp,
					      fault_work);

	guard(mutex)(&dsp->lock);
	if (dsp->running && READ_ONCE(dsp->fault))
		wcd_dsp_power_down(dsp);
}

static irqreturn_t wcd_dsp_ipc_irq(int irq, void *arg)
{
	struct wcd934x_wdsp *dsp = arg;

	complete(&dsp->boot_done);
	qcom_glink_spi_notify(dsp->glink);
	return IRQ_HANDLED;
}

static irqreturn_t wcd_dsp_err_irq(int irq, void *arg)
{
	struct wcd934x_wdsp *dsp = arg;
	unsigned int status;
	int ret;

	ret = regmap_read(dsp->regmap, WCD934X_CPE_SS_SS_ERROR_INT_STATUS_0A,
			  &status);
	if (ret || status & WCD_DSP_WDOG_BITE) {
		dev_err_ratelimited(dsp->dev, "WDSP fault interrupt\n");
		WRITE_ONCE(dsp->fault, true);
		complete(&dsp->boot_done);
		queue_work(system_freezable_wq, &dsp->fault_work);
	}
	regmap_write(dsp->regmap, WCD934X_CPE_SS_SS_ERROR_INT_CLEAR_0A, 0xff);
	return IRQ_HANDLED;
}

static void wcd_dsp_free(struct kref *ref)
{
	kfree(container_of(ref, struct wcd934x_wdsp, ref));
}

static int wcd_dsp_open(struct inode *inode, struct file *file)
{
	struct wcd934x_wdsp *dsp = container_of(file->private_data,
					      struct wcd934x_wdsp, control);
	struct wcd934x_wdsp_file *ctx;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	kref_get(&dsp->ref);
	ctx->dsp = dsp;
	file->private_data = ctx;
	return nonseekable_open(inode, file);
}

static int wcd_dsp_release(struct inode *inode, struct file *file)
{
	struct wcd934x_wdsp_file *ctx = file->private_data;
	struct wcd934x_wdsp *dsp = ctx->dsp;

	scoped_guard(mutex, &dsp->lock) {
		dsp->users -= ctx->votes;
		if (!dsp->removed && dsp->running && !dsp->users)
			wcd_dsp_power_down(dsp);
	}

	kref_put(&dsp->ref, wcd_dsp_free);
	kfree(ctx);
	return 0;
}

static int wcd_dsp_vote(struct wcd934x_wdsp *dsp, unsigned int *votes,
			bool enable)
{
	int ret;

	guard(mutex)(&dsp->lock);
	if (dsp->removed)
		return -ENODEV;

	if (enable) {
		if (dsp->users == UINT_MAX)
			return -EOVERFLOW;
		if (dsp->running && READ_ONCE(dsp->fault))
			wcd_dsp_power_down(dsp);
		if (!dsp->running) {
			ret = wcd_dsp_boot(dsp);
			if (ret)
				return ret;
		}
		++*votes;
		dsp->users++;
	} else {
		if (!*votes)
			return -EINVAL;
		--*votes;
		if (!--dsp->users && dsp->running)
			wcd_dsp_power_down(dsp);
	}

	return 0;
}

static ssize_t wcd_dsp_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	static const char debug_dump[] = "DEBUG_DUMP";
	struct wcd934x_wdsp_file *ctx = file->private_data;
	char cmd[sizeof(debug_dump)] = {};
	int ret;

	if (!count || count > sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, buf, count))
		return -EFAULT;

	/* The vendor ABI accepts DEBUG_DUMP with diagnostics disabled. */
	if ((count == sizeof(debug_dump) - 1 || count == sizeof(debug_dump)) &&
	    !memcmp(cmd, debug_dump, count)) {
		if (READ_ONCE(ctx->dsp->removed))
			return -ENODEV;
		return count;
	}

	if (count > 2 || (count == 2 && cmd[1] && cmd[1] != '\n') ||
	    (cmd[0] != '0' && cmd[0] != '1'))
		return -EINVAL;

	ret = wcd_dsp_vote(ctx->dsp, &ctx->votes, cmd[0] == '1');
	if (ret)
		return ret;
	return count;
}

static ssize_t wcd_dsp_boot_show(struct kobject *kobj, struct kobj_attribute *attr,
				 char *buf)
{
	struct wcd934x_wdsp *dsp = container_of(kobj, struct wcd934x_wdsp, boot_kobj);

	guard(mutex)(&dsp->lock);
	/* The boot ABI presents a bare decimal counter. */
	return sysfs_emit(buf, "%u", dsp->users);
}

static ssize_t wcd_dsp_boot_store(struct kobject *kobj, struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	struct wcd934x_wdsp *dsp = container_of(kobj, struct wcd934x_wdsp, boot_kobj);
	unsigned int value;
	int ret;

	ret = kstrtouint(buf, 10, &value);
	if (ret)
		return ret;

	ret = wcd_dsp_vote(dsp, &dsp->boot_votes, value > 0);
	if (ret)
		return ret;
	return count;
}

static struct kobj_attribute wcd_dsp_boot_attr =
	__ATTR(boot, 0660, wcd_dsp_boot_show, wcd_dsp_boot_store);

static struct attribute *wcd_dsp_boot_attrs[] = {
	&wcd_dsp_boot_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(wcd_dsp_boot);

static void wcd_dsp_boot_release(struct kobject *kobj)
{
	struct wcd934x_wdsp *dsp = container_of(kobj, struct wcd934x_wdsp, boot_kobj);

	kref_put(&dsp->ref, wcd_dsp_free);
}

static const struct kobj_type wcd_dsp_boot_type = {
	.release = wcd_dsp_boot_release,
	.sysfs_ops = &kobj_sysfs_ops,
	.default_groups = wcd_dsp_boot_groups,
};

static const struct file_operations wcd_dsp_control_ops = {
	.owner = THIS_MODULE,
	.open = wcd_dsp_open,
	.release = wcd_dsp_release,
	.write = wcd_dsp_write,
};

static const struct qcom_glink_spi_ops wcd_dsp_glink_ops = {
	.read = wcd934x_wdsp_spi_read,
	.write = wcd934x_wdsp_spi_write,
};

int wcd934x_wdsp_bind(struct device *dev, struct wcd934x_wdsp **out)
{
	struct wcd934x_ddata *dd = dev_get_drvdata(dev->parent);
	struct wcd934x_wdsp *dsp;
	int ret;

	dsp = kzalloc_obj(*dsp);
	if (!dsp)
		return -ENOMEM;

	dsp->dev = dev;
	dsp->regmap = dd->regmap;
	dsp->removed = true;
	mutex_init(&dsp->lock);
	kref_init(&dsp->ref);
	init_completion(&dsp->boot_done);
	INIT_WORK(&dsp->fault_work, wcd_dsp_fault_work);

	ret = component_bind_all(dev, &dsp->spi);
	if (ret)
		goto err_free;

	dsp->ipc_irq = regmap_irq_get_virq(dd->irq_data, WCD934X_IRQ_CPE1_INTR);
	if (dsp->ipc_irq < 0) {
		ret = dsp->ipc_irq;
		goto err_components;
	}
	dsp->err_irq = regmap_irq_get_virq(dd->irq_data, WCD934X_IRQ_CPE_ERROR);
	if (dsp->err_irq < 0) {
		ret = dsp->err_irq;
		goto err_components;
	}

	ret = devm_request_threaded_irq(dev, dsp->ipc_irq, NULL, wcd_dsp_ipc_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "cpe-ipc", dsp);
	if (ret)
		goto err_components;
	ret = devm_request_threaded_irq(dev, dsp->err_irq, NULL, wcd_dsp_err_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "cpe-err", dsp);
	if (ret)
		goto err_components;

	dsp->glink = qcom_glink_spi_register(dev, &wcd_dsp_glink_ops, dsp->spi);
	if (IS_ERR(dsp->glink)) {
		ret = PTR_ERR(dsp->glink);
		goto err_components;
	}

	kref_get(&dsp->ref);
	ret = kobject_init_and_add(&dsp->boot_kobj, &wcd_dsp_boot_type, kernel_kobj,
				   "wdsp0");
	if (ret)
		goto err_boot_put;

	dsp->control.minor = MISC_DYNAMIC_MINOR;
	dsp->control.name = "wcd_dsp0_control";
	dsp->control.fops = &wcd_dsp_control_ops;
	dsp->control.parent = dev;
	ret = misc_register(&dsp->control);
	if (ret)
		goto err_boot_del;

	scoped_guard(mutex, &dsp->lock)
		WRITE_ONCE(dsp->removed, false);
	*out = dsp;
	return 0;

err_boot_del:
	kobject_del(&dsp->boot_kobj);
err_boot_put:
	kobject_put(&dsp->boot_kobj);
	qcom_glink_spi_unregister(dsp->glink);
err_components:
	component_unbind_all(dev, &dsp->spi);
err_free:
	kref_put(&dsp->ref, wcd_dsp_free);
	return ret;
}

void wcd934x_wdsp_unbind(struct wcd934x_wdsp *dsp)
{
	scoped_guard(mutex, &dsp->lock) {
		WRITE_ONCE(dsp->removed, true);
		wcd_dsp_power_down(dsp);
	}

	misc_deregister(&dsp->control);
	kobject_del(&dsp->boot_kobj);
	kobject_put(&dsp->boot_kobj);
	cancel_work_sync(&dsp->fault_work);
	qcom_glink_spi_unregister(dsp->glink);
	component_unbind_all(dsp->dev, &dsp->spi);
	kref_put(&dsp->ref, wcd_dsp_free);
}

MODULE_FIRMWARE(WCD_DSP_FW_NAME);
