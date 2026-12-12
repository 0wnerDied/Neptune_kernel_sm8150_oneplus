// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 series project_info and devinfo compatibility driver.
 */
#define pr_fmt(fmt) "oneplus-project-info: " fmt

#include <linux/array_size.h>
#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/ctype.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/kstrtox.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include <media/v4l2-subdev.h>
#include <scsi/scsi_common.h>
#if IS_REACHABLE(CONFIG_SCSI_UFS_QCOM)
#include <scsi/scsi_driver.h>
#include <ufs/ufshcd.h>
#endif

#include "oneplus-project-info.h"

#define SMEM_PROJECT			135
#define SMEM_PROJECT_INFO		136
#define OCDT_VERSION_1_0		1
#define OPLUS_MAX_OCP			6
#define OPLUS_FEATURE_COUNT		10
#define SECURE_BOOT1_PHYS		0x0078607c

#define DEFAULT_PRJ_VERSION		2
#define DEFAULT_HW_VERSION		22
#define DEFAULT_OPLUS_PCB_VERSION	15
#define DEFAULT_RF_V1			1
#define DEFAULT_PLATFORM_ID		339
#define DEFAULT_DDR_MANUFACTURE_ID	1
#define DEFAULT_DDR_ROW			16
#define DEFAULT_DDR_COLUMN		10
#define ALS_CALI_DEFAULT_VALUE		1000
#define ALS_CALI_ROW_COE		540

struct smem_project_info {
	char project_name[8];
	char project_codename[20];
	char reservename[12];
	u32 prj_version;
	u32 hw_version;
	u32 rf_v1;
	u32 rf_v2;
	u32 rf_v3;
	u32 uart_boot_mode;
	u32 platform_id;
	u32 ddr_manufacture_info;
	u32 ddr_row;
	u32 ddr_column;
	u32 ddr_fw_version;
	u32 ddr_reserve_info;
	u32 ddr_type;
	u32 reserve02;
	u32 reserve03;
	u32 reserve04;
	u32 reserve05;
	u32 a_board_version;
	u32 feature_id;
	u32 ftm_uart_boot_mode;
	u32 operator;
	u32 modem;
};

static_assert(offsetof(struct smem_project_info, a_board_version) == 108);

struct project_info_name_entry {
	u32 id;
	const char *name;
};

struct oplus_project_bcdt {
	u32 project_no;
	u32 dtsi_no;
	u32 audio_idx;
	u32 feature[OPLUS_FEATURE_COUNT];
};

struct oplus_project_scdt {
	u32 oplus_boot_mode;
	u32 rf;
	u32 pcb;
	u8 pmic_ocp[OPLUS_MAX_OCP];
	u8 operator;
	u8 reserved[15];
};

struct oplus_project_ecdt {
	u32 version;
	u32 is_confidential;
};

struct oplus_project_ocdt {
	u32 version;
	struct oplus_project_bcdt bcdt;
	struct oplus_project_scdt scdt;
	struct oplus_project_ecdt ecdt;
};

struct project_info_state {
	struct mutex lock;
	struct smem_project_info smem;
	u32 features[OPLUS_FEATURE_COUNT];
	u32 oplus_boot_mode;
	u32 eng_version;
	u32 is_confidential;
	char project_name[16];
	char serialno[32];
	char ufs_model[INQUIRY_MODEL_LEN + 1];
	char ufs_manufacturer[32];
	u16 ufs_spec;
	u32 secboot_status;
	bool guacamoleb;
	bool smem_loaded;
	bool ocdt_loaded;
	struct kobject *root_kobj;
	struct kobject *comp_kobj;
	struct proc_dir_entry *devinfo_dir;
	struct proc_dir_entry *oplus_version_dir;
	struct proc_dir_entry *oppo_version_link;
	struct proc_dir_entry *sensor_dir;
	struct proc_dir_entry *als_cali_dir;
};

static const struct project_info_name_entry ddr_vendors[] = {
	{ 1, "Samsung" },
	{ 2, "Qimonda" },
	{ 3, "Elpida" },
	{ 4, "Etron" },
	{ 5, "Nanya" },
	{ 6, "Hynix" },
	{ 7, "Mosel" },
	{ 8, "Winbond" },
	{ 9, "Esmt" },
	{ 255, "Micron" },
};

static const struct project_info_name_entry cpu_names[] = {
	{ 321, "SDM845" },
	{ 339, "SM8150" },
};

struct project_info_board_rev {
	u32 prj_version;
	u32 hw_version;
	const char *name;
};

static const struct project_info_board_rev mainboard_revs[] = {
	{ 1, 11, "T0" },
	{ 1, 12, "EVT1" },
	{ 1, 13, "EVT2" },
	{ 1, 55, "AM EVT2" },
	{ 1, 54, "EU EVT2" },
	{ 1, 14, "EVT3" },
	{ 1, 53, "AM EVT3" },
	{ 1, 52, "EU EVT3" },
	{ 1, 15, "DVT" },
	{ 1, 21, "PVT" },
	{ 1, 22, "MP" },
	{ 2, 11, "T0" },
	{ 2, 13, "CS EVT1" },
	{ 2, 14, "EVT2" },
	{ 2, 15, "DVT" },
	{ 2, 21, "PVT" },
	{ 2, 22, "MP" },
	{ 2, 24, "USS EVT" },
	{ 2, 25, "USS DVT" },
	{ 2, 31, "USS PVT" },
	{ 2, 42, "T0" },
	{ 2, 43, "EVT1" },
	{ 2, 44, "EVT2" },
	{ 2, 45, "EVT2" },
	{ 2, 51, "DVT1" },
	{ 2, 52, "DVT2" },
	{ 2, 53, "PVT" },
	{ 2, 54, "MP" },
	{ 3, 11, "T0" },
	{ 3, 12, "EVT1" },
	{ 3, 13, "DVT" },
	{ 3, 14, "PVT" },
	{ 3, 15, "MP" },
	{ 4, 11, "T0" },
	{ 4, 12, "EVT1" },
	{ 4, 52, "EVT SEC" },
	{ 4, 13, "DVT" },
	{ 4, 14, "PVT" },
	{ 4, 15, "MP" },
	{ 5, 11, "T0" },
	{ 5, 12, "EVT1" },
	{ 5, 13, "DVT" },
	{ 5, 14, "PVT" },
	{ 5, 15, "MP" },
};

static const char *lookup_board_rev(u32 prj_version, u32 hw_version)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(mainboard_revs); i++) {
		if (mainboard_revs[i].prj_version == prj_version &&
		    mainboard_revs[i].hw_version == hw_version)
			return mainboard_revs[i].name;
	}

	return "Unknown";
}

static struct project_info_state pinfo = {
	.lock = __MUTEX_INITIALIZER(pinfo.lock),
	.ufs_model = "UFS 3.0",
	.ufs_manufacturer = "N/A",
	.ufs_spec = 0x300,
};

static void __init project_info_init_defaults(struct project_info_state *st)
{
	u32 project;

	st->guacamoleb = of_machine_is_compatible("oneplus,guacamoleb");
	if (of_property_read_u32(of_root, "oplus,dtsi_no", &project) || !project)
		project = st->guacamoleb ? 18857 : 18821;
	snprintf(st->project_name, sizeof(st->project_name), "%u", project);
	st->smem.prj_version = DEFAULT_PRJ_VERSION;
	st->smem.hw_version = DEFAULT_HW_VERSION;
	st->smem.rf_v1 = DEFAULT_RF_V1;
	st->smem.platform_id = DEFAULT_PLATFORM_ID;
	st->smem.ddr_manufacture_info = DEFAULT_DDR_MANUFACTURE_ID;
	st->smem.ddr_row = DEFAULT_DDR_ROW;
	st->smem.ddr_column = DEFAULT_DDR_COLUMN;
	strscpy(st->serialno, "0x0", sizeof(st->serialno));
}

static const char *lookup_name(const struct project_info_name_entry *table,
			       size_t count, u32 id)
{
	size_t i;

	for (i = 0; i < count; i++) {
		if (table[i].id == id)
			return table[i].name;
	}

	return "Unknown";
}

static bool __init cmdline_get_param(const char *key, char *out, size_t out_len)
{
	const char *p = saved_command_line;
	size_t key_len = strlen(key);
	size_t val_len;

	if (!p || !out_len)
		return false;

	while (*p) {
		while (*p && isspace(*p))
			p++;
		if (!*p)
			break;

		if (!strncmp(p, key, key_len)) {
			p += key_len;
			val_len = 0;
			while (p[val_len] && !isspace(p[val_len]))
				val_len++;
			if (!val_len)
				return false;
			val_len = min(val_len, out_len - 1);
			memcpy(out, p, val_len);
			out[val_len] = '\0';
			return true;
		}

		while (*p && !isspace(*p))
			p++;
	}

	return false;
}

static bool __init cmdline_get_project_name(char *out, size_t out_len)
{
	static const char *const keys[] = {
		"androidboot.project_name=",
		"androidboot.prjname=",
		"androidboot.prj_version=",
		"project_name=",
	};
	char val[32];
	size_t i;

	for (i = 0; i < ARRAY_SIZE(keys); i++) {
		if (cmdline_get_param(keys[i], val, sizeof(val)) &&
		    strcmp(val, "0")) {
			strscpy(out, val, out_len);
			return true;
		}
	}

	return false;
}

static void __init project_info_parse_cmdline(struct project_info_state *st)
{
	char val[32];
	u32 num;

#if IS_ENABLED(CONFIG_ONEPLUS_BOOT_MODE)
	int project = get_oem_project();

	if (project > 0)
		snprintf(st->project_name, sizeof(st->project_name), "%d", project);
#endif

	cmdline_get_project_name(st->project_name, sizeof(st->project_name));

	if (cmdline_get_param("androidboot.hw_version=", val, sizeof(val)) &&
	    !kstrtou32(val, 0, &num))
		st->smem.hw_version = num;

	if (cmdline_get_param("androidboot.rf_version=", val, sizeof(val)) &&
	    !kstrtou32(val, 0, &num))
		st->smem.rf_v1 = num;

	if (cmdline_get_param("androidboot.serialno=", val, sizeof(val)))
		strscpy(st->serialno, val, sizeof(st->serialno));

	if (cmdline_get_param("androidboot.secboot=", val, sizeof(val))) {
		if (!strcmp(val, "enabled") || !strcmp(val, "1"))
			st->secboot_status = 1;
	}
}

static void project_info_load_smem_locked(struct project_info_state *st)
{
#if IS_REACHABLE(CONFIG_QCOM_SMEM)
	const struct oplus_project_ocdt *ocdt;
	const struct smem_project_info *raw;
	size_t size = 0;
	size_t name_len;

	if (smp_load_acquire(&st->smem_loaded) || !qcom_smem_is_available())
		return;

	ocdt = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_PROJECT, &size);
	if (!IS_ERR_OR_NULL(ocdt) && size >= sizeof(*ocdt) &&
	    ocdt->version == OCDT_VERSION_1_0 && ocdt->bcdt.project_no) {
		snprintf(st->project_name, sizeof(st->project_name), "%u",
			 ocdt->bcdt.project_no);
		st->smem.hw_version = ocdt->scdt.pcb;
		st->smem.rf_v1 = ocdt->scdt.rf;
		st->smem.modem = ocdt->scdt.rf;
		st->smem.operator = ocdt->scdt.operator;
		st->smem.feature_id = ocdt->bcdt.feature[0];
		memcpy(st->features, ocdt->bcdt.feature, sizeof(st->features));
		st->oplus_boot_mode = ocdt->scdt.oplus_boot_mode;
		st->eng_version = ocdt->ecdt.version;
		st->is_confidential = ocdt->ecdt.is_confidential;
		st->ocdt_loaded = true;
		smp_store_release(&st->smem_loaded, true);
		return;
	}

	size = 0;
	raw = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_PROJECT_INFO, &size);
	if (IS_ERR_OR_NULL(raw) ||
	    size < offsetofend(struct smem_project_info, platform_id))
		return;

	memcpy(&st->smem, raw, min(size, sizeof(st->smem)));
	st->features[0] = st->smem.feature_id;
	if (st->smem.project_name[0]) {
		name_len = strnlen(st->smem.project_name,
				   sizeof(st->smem.project_name));
		if (name_len &&
		    !(name_len == 1 && st->smem.project_name[0] == '0')) {
			name_len = min(name_len, sizeof(st->project_name) - 1);
			memcpy(st->project_name, st->smem.project_name, name_len);
			st->project_name[name_len] = '\0';
		}
	}
	smp_store_release(&st->smem_loaded, true);
#endif
}

static void project_info_ensure_smem(struct project_info_state *st)
{
	if (likely(smp_load_acquire(&st->smem_loaded)))
		return;

	guard(mutex)(&st->lock);
	project_info_load_smem_locked(st);
}

static void __init project_info_init_secboot(struct project_info_state *st)
{
	void __iomem *base;

	if (!of_machine_is_compatible("qcom,sm8150"))
		return;

	base = ioremap(SECURE_BOOT1_PHYS, sizeof(u32));
	if (!base)
		return;

	st->secboot_status = readl(base) & 0xff;
	iounmap(base);
}

static unsigned long project_info_ddr_size_gb(void)
{
	unsigned long kib = totalram_pages() << (PAGE_SHIFT - 10);

	return DIV_ROUND_UP(kib, SZ_1M);
}

static const struct smem_project_info *project_info_cached(void)
{
	project_info_ensure_smem(&pinfo);
	return &pinfo.smem;
}

/* The modem and RF cable monitor share the live radio configuration. */
static const struct smem_project_info *project_info_rf(void)
{
#if IS_REACHABLE(CONFIG_QCOM_SMEM)
	if (qcom_smem_is_available()) {
		const struct smem_project_info *live;
		size_t size;

		live = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_PROJECT_INFO, &size);
		if (!IS_ERR_OR_NULL(live) &&
		    size >= offsetofend(struct smem_project_info, rf_v3))
			return live;
	}
#endif
	return project_info_cached();
}

#define PROJECT_INFO_SHOW(_name, _field, _get)				\
static ssize_t _name##_show(struct kobject *kobj,			\
			    struct kobj_attribute *attr, char *buf)	\
{									\
	return sysfs_emit(buf, "%u\n", READ_ONCE(_get()->_field));	\
}									\
static struct kobj_attribute pinfo_attr_##_name = __ATTR_RO(_name)

#define PROJECT_INFO_U32_SHOW(_name, _field) \
	PROJECT_INFO_SHOW(_name, _field, project_info_cached)

static ssize_t project_name_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	project_info_ensure_smem(&pinfo);
	return sysfs_emit(buf, "%s\n", pinfo.project_name);
}
static struct kobj_attribute pinfo_attr_project_name = __ATTR_RO(project_name);

static ssize_t secboot_status_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	project_info_ensure_smem(&pinfo);
	return sysfs_emit(buf, "%u\n", READ_ONCE(pinfo.secboot_status));
}
static struct kobj_attribute pinfo_attr_secboot_status = __ATTR_RO(secboot_status);

static ssize_t serialno_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", pinfo.serialno);
}
static struct kobj_attribute pinfo_attr_serialno = __ATTR_RO(serialno);

PROJECT_INFO_U32_SHOW(hw_id, hw_version);
PROJECT_INFO_SHOW(rf_id_v1, rf_v1, project_info_rf);
PROJECT_INFO_SHOW(rf_id_v2, rf_v2, project_info_rf);
PROJECT_INFO_SHOW(rf_id_v3, rf_v3, project_info_rf);
PROJECT_INFO_U32_SHOW(modem, modem);
PROJECT_INFO_U32_SHOW(operator_no, operator);
PROJECT_INFO_U32_SHOW(ddr_manufacture_info, ddr_manufacture_info);
PROJECT_INFO_U32_SHOW(ddr_row, ddr_row);
PROJECT_INFO_U32_SHOW(ddr_column, ddr_column);
PROJECT_INFO_U32_SHOW(ddr_fw_version, ddr_fw_version);
PROJECT_INFO_U32_SHOW(ddr_reserve_info, ddr_reserve_info);
PROJECT_INFO_U32_SHOW(platform_id, platform_id);
PROJECT_INFO_U32_SHOW(feature_id, feature_id);
PROJECT_INFO_U32_SHOW(aboard_id, a_board_version);

static struct attribute *project_info_attrs[] = {
	&pinfo_attr_project_name.attr,
	&pinfo_attr_hw_id.attr,
	&pinfo_attr_rf_id_v1.attr,
	&pinfo_attr_rf_id_v2.attr,
	&pinfo_attr_rf_id_v3.attr,
	&pinfo_attr_modem.attr,
	&pinfo_attr_operator_no.attr,
	&pinfo_attr_ddr_manufacture_info.attr,
	&pinfo_attr_ddr_row.attr,
	&pinfo_attr_ddr_column.attr,
	&pinfo_attr_ddr_fw_version.attr,
	&pinfo_attr_ddr_reserve_info.attr,
	&pinfo_attr_secboot_status.attr,
	&pinfo_attr_platform_id.attr,
	&pinfo_attr_serialno.attr,
	&pinfo_attr_feature_id.attr,
	&pinfo_attr_aboard_id.attr,
	NULL,
};

static const struct attribute_group project_info_group = {
	.attrs = project_info_attrs,
};

static ssize_t comp_ddr_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	const char *vendor, *node;
	u32 reserve, fw;

	project_info_ensure_smem(&pinfo);
	vendor = lookup_name(ddr_vendors, ARRAY_SIZE(ddr_vendors),
			     READ_ONCE(pinfo.smem.ddr_manufacture_info));
	reserve = READ_ONCE(pinfo.smem.ddr_reserve_info);
	fw = READ_ONCE(pinfo.smem.ddr_fw_version);
	node = reserve == 0x05 ? "20nm" : (reserve == 0x06 ? "18nm" : "");
	return sysfs_emit(buf, "VER:\tsize_%luG_r_%u_c_%u\nMANU:\t%s %s %u.%u\n",
			  project_info_ddr_size_gb(),
			  READ_ONCE(pinfo.smem.ddr_row),
			  READ_ONCE(pinfo.smem.ddr_column), vendor, node,
			  fw >> 16, fw & 0xffff);
}
static struct kobj_attribute comp_attr_ddr = __ATTR(ddr, 0444, comp_ddr_show, NULL);

static ssize_t comp_cpu_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	const char *cpu;

	project_info_ensure_smem(&pinfo);
	cpu = lookup_name(cpu_names, ARRAY_SIZE(cpu_names),
			  READ_ONCE(pinfo.smem.platform_id));
	return sysfs_emit(buf, "VER:\t%s\nMANU:\tQualcomm\n", cpu);
}
static struct kobj_attribute comp_attr_cpu = __ATTR(cpu, 0444, comp_cpu_show, NULL);

static ssize_t comp_mainboard_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	u32 prj, hw;

	project_info_ensure_smem(&pinfo);
	prj = READ_ONCE(pinfo.smem.prj_version);
	hw = READ_ONCE(pinfo.smem.hw_version);
	return sysfs_emit(buf, "VER:\t%u %u %s %s\nMANU:\tONEPLUS\n",
			  prj, hw, pinfo.project_name,
			  lookup_board_rev(prj, hw));
}
static struct kobj_attribute comp_attr_mainboard =
	__ATTR(mainboard, 0444, comp_mainboard_show, NULL);

static ssize_t comp_aboard_show(struct kobject *kobj,
				struct kobj_attribute *attr, char *buf)
{
	project_info_ensure_smem(&pinfo);
	return sysfs_emit(buf, "VER:\t%u\nMANU:\tONEPLUS\n",
			  READ_ONCE(pinfo.smem.a_board_version));
}
static struct kobj_attribute comp_attr_Aboard =
	__ATTR(Aboard, 0444, comp_aboard_show, NULL);

static ssize_t comp_rf_version_show(struct kobject *kobj,
				    struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "VER:\t%u\nMANU:\tONEPLUS\n",
			  READ_ONCE(project_info_rf()->rf_v1));
}
static struct kobj_attribute comp_attr_rf_version =
	__ATTR(rf_version, 0444, comp_rf_version_show, NULL);

#if IS_REACHABLE(CONFIG_SCSI_UFS_QCOM)
static int project_info_add_ufs(struct device *dev)
{
	struct scsi_device *sdev = to_scsi_device(dev->parent);
	struct device *host = scsi_get_device(sdev->host);
	const struct ufs_hba *hba;
	char vendor[INQUIRY_VENDOR_LEN + 1];
	u64 capacity;

	if (!host || !of_device_is_compatible(host->of_node, "qcom,sm8150-ufshc") ||
	    sdev->lun != ufshcd_upiu_wlun_to_scsi_wlun(UFS_UPIU_UFS_DEVICE_WLUN))
		return 0;

	hba = shost_priv(sdev->host);
	capacity = DIV_ROUND_CLOSEST_ULL(hba->dev_info.raw_device_capacity,
					 1000000000 / SZ_512);
	strscpy(vendor, sdev->vendor);
	strim(vendor);

	guard(mutex)(&pinfo.lock);
	strscpy(pinfo.ufs_model, sdev->model);
	strim(pinfo.ufs_model);
	pinfo.ufs_spec = hba->dev_info.wspecversion;
	/* OnePlus omits the capacity from Micron's manufacturer string. */
	if (capacity && strcmp(vendor, "MICRON"))
		snprintf(pinfo.ufs_manufacturer, sizeof(pinfo.ufs_manufacturer),
			 "%s %lluG %s", vendor, capacity, sdev->rev);
	else
		snprintf(pinfo.ufs_manufacturer, sizeof(pinfo.ufs_manufacturer),
			 "%s %s", vendor, sdev->rev);
	strim(pinfo.ufs_manufacturer);
	return 0;
}

static struct class_interface project_info_ufs = {
	.add_dev = project_info_add_ufs,
};
#endif

static ssize_t comp_ufs_show(struct kobject *kobj,
			     struct kobj_attribute *attr, char *buf)
{
	guard(mutex)(&pinfo.lock);
	return sysfs_emit(buf, "VER:\t%s\nMANU:\t%s\n",
			  pinfo.ufs_model, pinfo.ufs_manufacturer);
}

static struct kobj_attribute comp_attr_ufs = __ATTR(ufs, 0444, comp_ufs_show, NULL);

static ssize_t project_info_camera(char *buf, const char *compatible,
				   const char *model, const char *vendor)
{
#if IS_REACHABLE(CONFIG_I2C)
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, compatible);
	struct device *dev __free(put_device) =
		np ? bus_find_device_by_of_node(&i2c_bus_type, np) : NULL;

	if (dev) {
		scoped_guard(device_try, dev) {
			const struct v4l2_subdev *sd = dev_get_drvdata(dev);

			if (!device_is_bound(dev) || strcmp(dev->driver->name, model) || !sd)
				break;

			/* Both front modules probe at the same I2C address. */
			if (!strcmp(model, "imx471") && str_has_prefix(sd->name, "imx520 "))
				model = "imx520";

			return sysfs_emit(buf, "VER:\t%s\nMANU:\t%s\n", model, vendor);
		}
	}
#endif
	return sysfs_emit(buf, "VER:\tN/A\nMANU:\tN/A\n");
}

#define PROJECT_INFO_CAMERA(_name, _compat, _model, _vendor)		\
static ssize_t comp_##_name##_show(struct kobject *kobj,			\
				   struct kobj_attribute *attr,		\
				   char *buf)				\
{									\
	return project_info_camera(buf, _compat, _model, _vendor);	\
}									\
static struct kobj_attribute comp_attr_##_name =			\
	__ATTR(_name, 0444, comp_##_name##_show, NULL)

PROJECT_INFO_CAMERA(f_camera, "oneplus,guacamole-imx471", "imx471", "Sony");
PROJECT_INFO_CAMERA(r_camera, pinfo.guacamoleb ? "oneplus,guacamoleb-imx586" :
		    "oneplus,guacamole-imx586", "imx586", "Sony");
PROJECT_INFO_CAMERA(second_r_camera, pinfo.guacamoleb ? "galaxycore,gc5035" :
		    "oneplus,guacamole-s5k3m5", pinfo.guacamoleb ? "gc5035" : "s5k3m5",
		    pinfo.guacamoleb ? "GalaxyCore" : "Samsung");
PROJECT_INFO_CAMERA(third_r_camera, "oneplus,guacamole-imx481", "imx481", "Sony");

static const char *project_info_touch_model(void)
{
	return pinfo.guacamoleb ? "S3706" : "SY761";
}

#define PROJECT_INFO_COMP_STATIC(_name, _ver, _manu)			\
static ssize_t comp_##_name##_show(struct kobject *kobj,		\
				   struct kobj_attribute *attr,		\
				   char *buf)				\
{									\
	return sysfs_emit(buf, "VER:\t%s\nMANU:\t%s\n", _ver, _manu);	\
}									\
static struct kobj_attribute comp_attr_##_name =			\
	__ATTR(_name, 0444, comp_##_name##_show, NULL)

PROJECT_INFO_COMP_STATIC(emmc, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(r_ois, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(second_r_ois, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(r_module, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(f_module, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(tp, project_info_touch_model(), project_info_touch_model());
PROJECT_INFO_COMP_STATIC(lcd, pinfo.guacamoleb ? "S6E3FC2X01" : "DSC", "SAMSUNG");
PROJECT_INFO_COMP_STATIC(wcn, "WCN3998", "QualComm");
PROJECT_INFO_COMP_STATIC(l_sensor, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(g_sensor, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(m_sensor, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(gyro, "N/A", "N/A");
PROJECT_INFO_COMP_STATIC(backlight, "SAMSUNG", "SAMSUNG");
PROJECT_INFO_COMP_STATIC(fingerprints, "goodix9508", "goodix");
PROJECT_INFO_COMP_STATIC(touch_key, project_info_touch_model(), project_info_touch_model());
PROJECT_INFO_COMP_STATIC(nfc, "NQ330", "NXP");
PROJECT_INFO_COMP_STATIC(fast_charge, "N/A", "ONEPLUS");

static struct attribute *component_info_attrs[] = {
	&comp_attr_ddr.attr,
	&comp_attr_emmc.attr,
	&comp_attr_f_camera.attr,
	&comp_attr_r_camera.attr,
	&comp_attr_second_r_camera.attr,
	&comp_attr_third_r_camera.attr,
	&comp_attr_r_ois.attr,
	&comp_attr_second_r_ois.attr,
	&comp_attr_r_module.attr,
	&comp_attr_f_module.attr,
	&comp_attr_tp.attr,
	&comp_attr_lcd.attr,
	&comp_attr_wcn.attr,
	&comp_attr_l_sensor.attr,
	&comp_attr_g_sensor.attr,
	&comp_attr_m_sensor.attr,
	&comp_attr_gyro.attr,
	&comp_attr_backlight.attr,
	&comp_attr_mainboard.attr,
	&comp_attr_fingerprints.attr,
	&comp_attr_touch_key.attr,
	&comp_attr_ufs.attr,
	&comp_attr_Aboard.attr,
	&comp_attr_nfc.attr,
	&comp_attr_fast_charge.attr,
	&comp_attr_cpu.attr,
	&comp_attr_rf_version.attr,
	NULL,
};

static const struct attribute_group component_info_group = {
	.attrs = component_info_attrs,
};

static int devinfo_ddr_show(struct seq_file *m, void *v)
{
	const char *vendor;

	project_info_ensure_smem(&pinfo);
	vendor = lookup_name(ddr_vendors, ARRAY_SIZE(ddr_vendors),
			     READ_ONCE(pinfo.smem.ddr_manufacture_info));
	seq_printf(m, "Device version:\t\tsize_%luG_r_%u_c_%u\n",
		   project_info_ddr_size_gb(),
		   READ_ONCE(pinfo.smem.ddr_row),
		   READ_ONCE(pinfo.smem.ddr_column));
	seq_printf(m, "Device manufacture:\t%s\n", vendor);
	return 0;
}

static int devinfo_ufs_show(struct seq_file *m, void *v)
{
	guard(mutex)(&pinfo.lock);
	seq_printf(m, "Device version:\t\t%s\n", pinfo.ufs_model);
	seq_printf(m, "Device manufacture:\t%s\n", pinfo.ufs_manufacturer);
	return 0;
}

static int devinfo_ufs_version_show(struct seq_file *m, void *v)
{
	guard(mutex)(&pinfo.lock);
	seq_printf(m, "%x.%x\n", pinfo.ufs_spec >> 8, (pinfo.ufs_spec >> 4) & 0xf);
	return 0;
}

static int devinfo_tp_show(struct seq_file *m, void *v)
{
	const char *model = project_info_touch_model();

	seq_printf(m, "Device version:\t\t%s\nDevice manufacture:\t%s\n", model, model);
	return 0;
}

#ifdef CONFIG_ONEPLUS_RF_CABLE
int oneplus_project_set_rf(enum oneplus_rf_field field, bool enabled)
{
	struct smem_project_info *live;
	size_t size;
	u32 factory;

	guard(mutex)(&pinfo.lock);
	if (!qcom_smem_is_available())
		return -EPROBE_DEFER;

	live = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_PROJECT_INFO, &size);
	if (IS_ERR(live)) {
		if (PTR_ERR(live) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		if (PTR_ERR(live) != -ENOENT)
			return PTR_ERR(live);
		live = NULL;
	} else if (size < offsetofend(struct smem_project_info, rf_v3)) {
		return -EINVAL;
	}

	switch (field) {
	case ONEPLUS_RF_FACTORY_MODE:
		factory = enabled ? 2 : 0;
		if (live)
			WRITE_ONCE(live->rf_v2, factory);
		WRITE_ONCE(pinfo.smem.rf_v2, factory);
		break;
	case ONEPLUS_RF_CABLE_STATE:
		if (live)
			WRITE_ONCE(live->rf_v3, enabled);
		WRITE_ONCE(pinfo.smem.rf_v3, enabled);
		break;
	}

	/* Publish the configuration before a modem restart can consume it. */
	if (live)
		wmb();
	return 0;
}
#endif

static int oneplus_aboard_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct smem_project_info *live;
	struct gpio_desc *gpio;
	int high, low;
	size_t size;
	u32 version;

	gpio = devm_gpiod_get_index(dev, "aboard", 0, GPIOD_IN);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "get ABoard GPIO 0\n");
	high = gpiod_get_value_cansleep(gpio);
	if (high < 0)
		return dev_err_probe(dev, high, "read ABoard GPIO 0\n");

	gpio = devm_gpiod_get_index(dev, "aboard", 1, GPIOD_IN);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "get ABoard GPIO 1\n");
	low = gpiod_get_value_cansleep(gpio);
	if (low < 0)
		return dev_err_probe(dev, low, "read ABoard GPIO 1\n");

	version = (high << 1) | low;
	guard(mutex)(&pinfo.lock);
	if (!qcom_smem_is_available())
		return -EPROBE_DEFER;

	live = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_PROJECT_INFO, &size);
	if (IS_ERR(live)) {
		if (PTR_ERR(live) == -ENOENT) {
			WRITE_ONCE(pinfo.smem.a_board_version, version);
			return 0;
		}
		return dev_err_probe(dev, PTR_ERR(live), "get project info SMEM\n");
	}
	if (size < offsetofend(struct smem_project_info, a_board_version))
		return dev_err_probe(dev, -EINVAL, "project info SMEM is too short\n");

	WRITE_ONCE(live->a_board_version, version);
	WRITE_ONCE(pinfo.smem.a_board_version, version);
	/* Publish the strap value to firmware. */
	wmb();
	return 0;
}

static const struct of_device_id oneplus_aboard_of_match[] = {
	{ .compatible = "oneplus,guacamole-aboard" },
	{ .compatible = "" },
};

static struct platform_driver oneplus_aboard_driver = {
	.probe = oneplus_aboard_probe,
	.driver = {
		.name = "oneplus-aboard",
		.of_match_table = oneplus_aboard_of_match,
	},
};

static int oplus_version_prj_name_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%s\n", pinfo.project_name);
	return 0;
}

static int oplus_version_pcb_version_show(struct seq_file *m, void *v)
{
	u32 val;

	project_info_ensure_smem(&pinfo);
	val = READ_ONCE(pinfo.smem.hw_version);
	seq_printf(m, "%u\n", val ? val : DEFAULT_OPLUS_PCB_VERSION);
	return 0;
}

static int oplus_version_bootmode_show(struct seq_file *m, void *v)
{
	u32 mode = 0;

	project_info_ensure_smem(&pinfo);
	if (READ_ONCE(pinfo.ocdt_loaded))
		mode = READ_ONCE(pinfo.oplus_boot_mode);
#if IS_ENABLED(CONFIG_ONEPLUS_BOOT_MODE)
	else
		mode = (u32)get_boot_mode();
#endif
	seq_printf(m, "%u\n", mode);
	return 0;
}

static int oplus_version_rf_type_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%u\n", READ_ONCE(pinfo.smem.rf_v1));
	return 0;
}

static int oplus_version_modem_type_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%u\n", READ_ONCE(pinfo.smem.modem));
	return 0;
}

static int oplus_version_operator_name_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%u\n", READ_ONCE(pinfo.smem.operator));
	return 0;
}

static int oplus_version_secure_type_show(struct seq_file *m, void *v)
{
	u32 val;

	project_info_ensure_smem(&pinfo);
	val = READ_ONCE(pinfo.secboot_status);
	if (!val && !smp_load_acquire(&pinfo.smem_loaded))
		val = 1;
	seq_printf(m, "%u\n", val);
	return 0;
}

static int oplus_version_serial_id_show(struct seq_file *m, void *v)
{
	u32 val = 0xffffffffU;

	if (kstrtou32(pinfo.serialno, 16, &val))
		val = 0xffffffffU;
	seq_printf(m, "0x%x\n", val);
	return 0;
}

static int oplus_version_eng_version_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%u\n", READ_ONCE(pinfo.eng_version));
	return 0;
}

static int oplus_version_is_confidential_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%u\n", READ_ONCE(pinfo.is_confidential));
	return 0;
}

static int oplus_version_feature_show(struct seq_file *m, void *v)
{
	project_info_ensure_smem(&pinfo);
	seq_printf(m, "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
		   READ_ONCE(pinfo.features[0]),
		   READ_ONCE(pinfo.features[1]),
		   READ_ONCE(pinfo.features[2]),
		   READ_ONCE(pinfo.features[3]),
		   READ_ONCE(pinfo.features[4]),
		   READ_ONCE(pinfo.features[5]),
		   READ_ONCE(pinfo.features[6]),
		   READ_ONCE(pinfo.features[7]),
		   READ_ONCE(pinfo.features[8]),
		   READ_ONCE(pinfo.features[9]));
	return 0;
}

static int oplus_version_zero_show(struct seq_file *m, void *v)
{
	seq_puts(m, "0\n");
	return 0;
}

static int oplus_version_one_show(struct seq_file *m, void *v)
{
	seq_puts(m, "1\n");
	return 0;
}

struct oplus_version_entry {
	const char *name;
	int (*show)(struct seq_file *m, void *v);
};

static const struct oplus_version_entry oplus_version_entries[] = {
	{ "prjName", oplus_version_prj_name_show },
	{ "prjVersion", oplus_version_prj_name_show },
	{ "pcbVersion", oplus_version_pcb_version_show },
	{ "oplusBootmode", oplus_version_bootmode_show },
	{ "RFType", oplus_version_rf_type_show },
	{ "modemType", oplus_version_modem_type_show },
	{ "operatorName", oplus_version_operator_name_show },
	{ "secureType", oplus_version_secure_type_show },
	{ "secureStage", oplus_version_zero_show },
	{ "ocp", oplus_version_zero_show },
	{ "serialID", oplus_version_serial_id_show },
	{ "engVersion", oplus_version_eng_version_show },
	{ "isConfidential", oplus_version_is_confidential_show },
	{ "cdt", oplus_version_one_show },
	{ "feature", oplus_version_feature_show },
	{ "test", oplus_version_zero_show },
};

static void __init project_info_init_oplus_version(struct project_info_state *st)
{
	bool ssss = saved_command_line &&
		    strstr(saved_command_line, "simcardnum.doublesim=0");
	bool no_ese = saved_command_line &&
		      strstr(saved_command_line, "androidboot.no_ese");
	const char *telephony_manifest;
	const char *manifest;
	size_t i;

	st->oplus_version_dir = proc_mkdir("oplusVersion", NULL);
	if (!st->oplus_version_dir)
		return;

	st->oppo_version_link = proc_symlink("oppoVersion", NULL,
					     "oplusVersion");

	for (i = 0; i < ARRAY_SIZE(oplus_version_entries); i++)
		proc_create_single(oplus_version_entries[i].name, 0444,
				   st->oplus_version_dir,
				   oplus_version_entries[i].show);

	telephony_manifest = ssss ?
		"/vendor/odm/etc/vintf/telephony_manifest_ssss.xml" :
		"/vendor/odm/etc/vintf/telephony_manifest_dsds.xml";
	if (ssss)
		manifest = no_ese ?
			"/vendor/odm/etc/vintf/manifest_ssss_noese.xml" :
			"/vendor/odm/etc/vintf/manifest_ssss.xml";
	else
		manifest = no_ese ?
			"/vendor/odm/etc/vintf/manifest_dsds_noese.xml" :
			"/vendor/odm/etc/vintf/manifest_dsds.xml";

	proc_symlink("telephony_manifest", st->oplus_version_dir,
		     telephony_manifest);
	proc_symlink("manifest", st->oplus_version_dir, manifest);
}

struct als_cali_node {
	const char *name;
	atomic_t value;
};

static struct als_cali_node als_cali_nodes[] = {
	{ .name = "red_max_lux", .value = ATOMIC_INIT(ALS_CALI_DEFAULT_VALUE) },
	{ .name = "green_max_lux", .value = ATOMIC_INIT(ALS_CALI_DEFAULT_VALUE) },
	{ .name = "blue_max_lux", .value = ATOMIC_INIT(ALS_CALI_DEFAULT_VALUE) },
	{ .name = "white_max_lux", .value = ATOMIC_INIT(ALS_CALI_DEFAULT_VALUE) },
	{ .name = "row_coe", .value = ATOMIC_INIT(ALS_CALI_ROW_COE) },
	{ .name = "cali_coe", .value = ATOMIC_INIT(ALS_CALI_DEFAULT_VALUE) },
};

static int als_cali_show(struct seq_file *m, void *v)
{
	struct als_cali_node *node = m->private;

	seq_printf(m, "%d\n", atomic_read(&node->value));
	return 0;
}

static int als_cali_open(struct inode *inode, struct file *file)
{
	return single_open(file, als_cali_show, pde_data(inode));
}

static ssize_t als_cali_write(struct file *file, const char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct als_cali_node *node = pde_data(file_inode(file));
	int val;
	int ret;

	ret = kstrtoint_from_user(buf, count, 10, &val);
	if (ret)
		return ret;

	atomic_set(&node->value, val);
	return count;
}

static const struct proc_ops als_cali_ops = {
	.proc_open = als_cali_open,
	.proc_read = seq_read,
	.proc_write = als_cali_write,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static void __init project_info_init_als_cali(struct project_info_state *st)
{
	size_t i;

	st->sensor_dir = proc_mkdir("sensor", NULL);
	if (!st->sensor_dir)
		return;

	st->als_cali_dir = proc_mkdir("als_cali", st->sensor_dir);
	if (!st->als_cali_dir)
		return;

	for (i = 0; i < ARRAY_SIZE(als_cali_nodes); i++)
		proc_create_data(als_cali_nodes[i].name, 0664,
				 st->als_cali_dir, &als_cali_ops,
				 &als_cali_nodes[i]);
}

static void __init project_info_init_procfs(struct project_info_state *st)
{
	st->devinfo_dir = proc_mkdir("devinfo", NULL);
	if (st->devinfo_dir) {
		proc_create_single("ddr", 0444, st->devinfo_dir,
				   devinfo_ddr_show);
		proc_create_single("ufs", 0444, st->devinfo_dir,
				   devinfo_ufs_show);
		proc_create_single("ufs_version", 0444, st->devinfo_dir,
				   devinfo_ufs_version_show);
		proc_create_single("tp", 0444, st->devinfo_dir,
				   devinfo_tp_show);
	}

	project_info_init_oplus_version(st);
	project_info_init_als_cali(st);
}

static int __init oneplus_project_info_init(void)
{
	int ret;

	scoped_guard(mutex, &pinfo.lock) {
		project_info_init_defaults(&pinfo);
		project_info_parse_cmdline(&pinfo);
		project_info_load_smem_locked(&pinfo);
		project_info_init_secboot(&pinfo);
	}

	pinfo.root_kobj = kobject_create_and_add("project_info", NULL);
	if (!pinfo.root_kobj)
		return -ENOMEM;

	ret = sysfs_create_group(pinfo.root_kobj, &project_info_group);
	if (ret)
		goto err_put_root;

	pinfo.comp_kobj = kobject_create_and_add("component_info",
						 pinfo.root_kobj);
	if (!pinfo.comp_kobj) {
		ret = -ENOMEM;
		goto err_remove_root_group;
	}

	ret = sysfs_create_group(pinfo.comp_kobj, &component_info_group);
	if (ret)
		goto err_put_comp;

#if IS_REACHABLE(CONFIG_SCSI_UFS_QCOM)
	ret = scsi_register_interface(&project_info_ufs);
	if (ret)
		pr_warn("failed to monitor UFS devices: %pe\n", ERR_PTR(ret));
#endif
	project_info_init_procfs(&pinfo);
	pr_info("project=%s hw_id=%u platform_id=%u smem=%u\n",
		pinfo.project_name, pinfo.smem.hw_version,
		pinfo.smem.platform_id, pinfo.smem_loaded);

	if (IS_REACHABLE(CONFIG_QCOM_SMEM) && IS_ENABLED(CONFIG_GPIOLIB)) {
		ret = platform_driver_register(&oneplus_aboard_driver);
		if (ret)
			pr_warn("failed to register ABoard driver: %pe\n", ERR_PTR(ret));
	}

	return 0;

err_put_comp:
	kobject_put(pinfo.comp_kobj);
	pinfo.comp_kobj = NULL;
err_remove_root_group:
	sysfs_remove_group(pinfo.root_kobj, &project_info_group);
err_put_root:
	kobject_put(pinfo.root_kobj);
	pinfo.root_kobj = NULL;
	return ret;
}
late_initcall(oneplus_project_info_init);
