// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 7 Synaptics S3706B controls
 *
 * The boot scripts request a firmware check before asynchronous bus
 * enumeration has necessarily finished. Keep a pending check until the
 * RMI function descriptors and controller are available.
 */

#include <linux/cleanup.h>
#include <linux/firmware.h>
#include <linux/input.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/rmi.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include "rmi_driver.h"
#include "rmi_f34.h"

#define S3706_F01_BUILD_ID	18
#define S3706_F01_FLASH_PROG	BIT(6)
#define S3706_F01_UNCONFIGURED	BIT(7)

struct rmi_s3706 {
	struct rmi_transport_dev *xport;
	u16 f01_query;
	u16 f01_status;
	u16 f34_control;
	bool suspended;
};

struct s3706_image {
	u32 build;
	const u8 *config;
};

/* The Android ABI addresses a single touch panel by its global path. */
static DEFINE_MUTEX(s3706_lock);
static struct rmi_s3706 *s3706_active;
static struct proc_dir_entry *s3706_proc;
static bool s3706_check_pending;

static bool s3706_valid_checksum(const struct firmware *fw)
{
	u32 sum1 = 0xffff, sum2 = 0xffff;
	size_t i;

	for (i = sizeof(u32); i < fw->size; i += sizeof(u16)) {
		sum1 += get_unaligned_le16(fw->data + i);
		sum2 += sum1;
		sum1 = (sum1 & 0xffff) + (sum1 >> 16);
		sum2 = (sum2 & 0xffff) + (sum2 >> 16);
	}

	return get_unaligned_le32(fw->data) == ((sum2 << 16) | sum1);
}

static const u8 *s3706_container(const struct firmware *fw, u32 offset, u16 *id, u32 *len)
{
	const struct container_descriptor *desc;
	u32 start;

	if (offset > fw->size || fw->size - offset < sizeof(*desc))
		return NULL;
	desc = (const void *)(fw->data + offset);

	start = le32_to_cpu(desc->content_address);
	*id = le16_to_cpu(desc->container_id);
	*len = le32_to_cpu(desc->content_length);
	if (start > fw->size || *len > fw->size - start)
		return NULL;

	return fw->data + start;
}

static int s3706_parse_image(const struct firmware *fw, struct s3706_image *image)
{
	const struct image_header_10 *header = (const void *)fw->data;
	const u8 *table, *content;
	u32 bytes, len, offset;
	size_t i;
	u16 id;

	if (fw->size < sizeof(*header) || fw->size % 2 ||
	    header->major_header_version != 0x10 || !s3706_valid_checksum(fw))
		return -EBADMSG;

	offset = le32_to_cpu(header->top_level_container_start_addr);
	table = s3706_container(fw, offset, &id, &bytes);
	if (!table || id != TOP_LEVEL_CONTAINER || bytes % sizeof(u32))
		return -EBADMSG;

	for (i = 0; i < bytes; i += sizeof(u32)) {
		offset = get_unaligned_le32(table + i);
		content = s3706_container(fw, offset, &id, &len);
		if (!content)
			return -EBADMSG;
		switch (id) {
		case GENERAL_INFORMATION_CONTAINER:
			if (len < 30 || memcmp(content + 24, "S3706B", 6))
				return -EINVAL;
			image->build = get_unaligned_le32(content + 4);
			break;
		case UI_CONFIG_CONTAINER:
		case CORE_CONFIG_CONTAINER:
			if (len < CONFIG_ID_SIZE)
				return -EBADMSG;
			image->config = content;
			break;
		}
	}

	return image->config && image->build ? 0 : -EBADMSG;
}

static int s3706_check_firmware(struct rmi_s3706 *ts)
{
	struct rmi_device *rmi_dev = ts->xport->rmi_dev;
	struct device *dev = ts->xport->dev;
	struct s3706_image image = {};
	const struct firmware *fw;
	const char *name;
	u8 status, build[3], config[CONFIG_ID_SIZE];
	int ret;

	lockdep_assert_held(&s3706_lock);
	if (ts->suspended || !ts->f34_control)
		return -EAGAIN;

	ret = rmi_read(rmi_dev, ts->f01_status, &status);
	if (ret)
		return ret;
	if (status & S3706_F01_UNCONFIGURED)
		return -EAGAIN;
	if ((status & S3706_F01_FLASH_PROG) || (status & 0x0f) > 1)
		return -EIO;

	ret = rmi_read_block(rmi_dev, ts->f01_query + S3706_F01_BUILD_ID,
			     build, sizeof(build));
	if (ret)
		return ret;
	ret = rmi_read_block(rmi_dev, ts->f34_control, config, sizeof(config));
	if (ret)
		return ret;

	ret = device_property_read_string(dev, "firmware-name", &name);
	if (ret)
		return ret;
	ret = request_firmware_direct(&fw, name, dev);
	if (ret)
		return ret;
	ret = s3706_parse_image(fw, &image);
	if (!ret && (image.build != get_unaligned_le24(build) ||
		     memcmp(image.config, config, sizeof(config))))
		ret = -EOPNOTSUPP;
	release_firmware(fw);
	return ret;
}

static ssize_t s3706_fw_request(unsigned int mode, size_t len)
{
	int ret;

	if (mode)
		return -EOPNOTSUPP;

	guard(mutex)(&s3706_lock);
	if (!s3706_active) {
		s3706_check_pending = true;
		return -EAGAIN;
	}

	ret = s3706_check_firmware(s3706_active);
	if (ret)
		return ret;
	return len;
}

static ssize_t tp_fw_update_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t len)
{
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	return s3706_fw_request(mode, len);
}
static DEVICE_ATTR_WO(tp_fw_update);

static struct attribute *s3706_attrs[] = {
	&dev_attr_tp_fw_update.attr,
	NULL
};

static const struct attribute_group s3706_group = {
	.attrs = s3706_attrs,
};

static ssize_t s3706_fw_write(struct file *file, const char __user *buf,
			      size_t len, loff_t *pos)
{
	unsigned int mode;
	int ret;

	ret = kstrtouint_from_user(buf, len, 10, &mode);
	if (ret)
		return ret;
	return s3706_fw_request(mode, len);
}

static const struct proc_ops s3706_fw_ops = {
	.proc_write = s3706_fw_write,
};

void rmi_s3706_init(void)
{
	if (!IS_ENABLED(CONFIG_PROC_FS) || !of_machine_is_compatible("oneplus,guacamoleb"))
		return;

	s3706_proc = proc_mkdir("touchpanel", NULL);
	if (!s3706_proc)
		return;
	proc_set_user(s3706_proc, GLOBAL_ROOT_UID, KGIDT_INIT(1000));
	proc_create("tp_fw_update", 0200, s3706_proc, &s3706_fw_ops);
}

void rmi_s3706_exit(void)
{
	proc_remove(s3706_proc);
}

int rmi_s3706_prepare(struct rmi_transport_dev *xport)
{
	struct device *dev = xport->dev;
	struct rmi_s3706 *ts;

	if (!of_device_is_compatible(dev->of_node, "syna,rmi4-s3706b") ||
	    !of_machine_is_compatible("oneplus,guacamoleb"))
		return 0;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->xport = xport;
	xport->s3706 = ts;
	return devm_device_add_group(dev, &s3706_group);
}

static void s3706_unbind(void *data)
{
	guard(mutex)(&s3706_lock);
	if (s3706_active == data)
		s3706_active = NULL;
}

int rmi_s3706_bind(struct rmi_device *rmi_dev, struct input_dev *input)
{
	struct rmi_s3706 *ts = rmi_dev->xport->s3706;
	struct rmi_driver_data *data = dev_get_drvdata(&rmi_dev->dev);
	int ret;

	if (!ts)
		return 0;

	ret = devm_add_action_or_reset(&rmi_dev->dev, s3706_unbind, ts);
	if (ret)
		return ret;

	guard(mutex)(&s3706_lock);
	ts->f01_query = data->f01_container->fd.query_base_addr;
	ts->f01_status = data->f01_container->fd.data_base_addr;
	if (data->f34_container)
		ts->f34_control = data->f34_container->fd.control_base_addr;
	ts->suspended = false;
	s3706_active = ts;
	input->name = "touchpanel";
	if (s3706_check_pending) {
		s3706_check_pending = false;
		ret = s3706_check_firmware(ts);
		if (ret)
			dev_warn(ts->xport->dev, "firmware check failed: %d\n", ret);
	}

	return 0;
}

void rmi_s3706_set_suspended(struct rmi_device *rmi_dev, bool suspended)
{
	struct rmi_s3706 *ts = rmi_dev->xport->s3706;

	if (!ts)
		return;
	guard(mutex)(&s3706_lock);
	ts->suspended = suspended;
}
