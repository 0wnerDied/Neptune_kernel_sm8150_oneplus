// SPDX-License-Identifier: GPL-2.0-only
/*
 * Guacamole STM8S Dash transport.
 * Based on the OnePlus SM8150 fast-charge driver.
 */

#include <crypto/sha2.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/power/bq27xxx_battery.h>
#include <linux/power/oneplus_dash.h>
#include <linux/power/qcom_smb5.h>
#include <linux/power_supply.h>
#include <linux/proc_fs.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define DASH_FLASH_ADDRESS		0x01
#define DASH_FLASH_WRITE		0x02
#define DASH_FLASH_READ			0x03
#define DASH_FLASH_ERASE		0x04
#define DASH_FLASH_COMMIT		0x05
#define DASH_FLASH_JUMP			0x06
#define DASH_FLASH_START		0x8800
#define DASH_FLASH_END			0xa000
#define DASH_FLASH_ERASE_STEP		0x10
#define DASH_FLASH_ERASE_COUNT		((DASH_FLASH_END - DASH_FLASH_START) / \
					 DASH_FLASH_ERASE_STEP)
#define DASH_FLASH_BLOCK_SIZE		16
#define DASH_FLASH_ROW_SIZE		(2 * DASH_FLASH_BLOCK_SIZE)
#define DASH_FLASH_RECORD_SIZE		(DASH_FLASH_ROW_SIZE + sizeof(u16))
#define DASH_FLASH_RECORDS		((DASH_FLASH_END - DASH_FLASH_START) / \
					 DASH_FLASH_ROW_SIZE)
#define DASH_IMAGE_SIZE			(DASH_FLASH_RECORD_SIZE * DASH_FLASH_RECORDS)
#define DASH_FLASH_UPDATE_RETRIES	3
#define DASH_FW_UPS_HDR_LEN		0x50
#define DASH_FW_UPS_MAGIC		"FwUpS"

#define DASH_NOTIFY_FIRMWARE_UPDATE	_IO(0xff, 1)
#define DASH_NOTIFY_FAST_PRESENT	_IOW(0xff, 2, int)
#define DASH_NOTIFY_FAST_ABSENT		_IOW(0xff, 3, int)
#define DASH_NOTIFY_FULL		_IOW(0xff, 4, int)
#define DASH_NOTIFY_TEMP_OVER		_IOW(0xff, 7, int)
#define DASH_NOTIFY_ADAPTER_FW_UPDATE	_IOW(0xff, 8, int)
#define DASH_NOTIFY_BTB_TEMP_OVER	_IOW(0xff, 9, int)
#define DASH_NOTIFY_ALLOW_READING_IIC	_IOW(0xff, 10, int)
#define DASH_NOTIFY_UNDEFINED_CMD	_IO(0xff, 11)
#define DASH_NOTIFY_INVALID_DATA_CMD	_IO(0xff, 12)
#define DASH_NOTIFY_REQUEST_IRQ		_IO(0xff, 13)
#define DASH_NOTIFY_UPDATE_DASH_PRESENT	_IOW(0xff, 14, int)
#define DASH_NOTIFY_ADAPTER_INFO	_IOW(0xff, 15, int)
#define DASH_MCU_RX_SETTLE_US		25000
#define DASH_GAUGE_WATCHDOG_MS		15000
#define DASH_INPUT_RECHECK_MS		500
#define DASH_ROUTE_DELAY_MS		500
/* The vendor detection window starts at 200 ms and permits 40 rechecks. */
#define DASH_ROUTE_TIMEOUT_MS		8200

#define DASH_SOC_MIN			1
#define DASH_SOC_MIN_AT_LOW_VOLTAGE	3
#define DASH_SOC_MAX			85
#define DASH_MIN_VOLTAGE_UV		3450000
#define DASH_MIN_TEMP_DECIC		125
#define DASH_MAX_TEMP_DECIC		430
#define DASH_BATTERY_OVP_UV		4500000
#define DASH_CONN_MIN_MC		(-40000)
#define DASH_CONN_CRITICAL_MC		60000
#define DASH_CONN_HOT_MC		45000
#define DASH_CONN_CHECK_MC		40000
#define DASH_CONN_BASE_MC		20000
#define DASH_CONN_DELTA_MC		15000
#define DASH_CONN_RISE_MC		3000
#define DASH_CONN_RISE_WINDOW_MS	1500
#define DASH_CONN_CHECK_MS		300
#define DASH_CONN_HOT_CHECK_MS		100

enum dash_mcu_event {
	DASH_MCU_FAST_PRESENT = 0x52,
	DASH_MCU_FAST_ABSENT = 0x54,
	DASH_MCU_GAUGE_READY = 0x58,
	DASH_MCU_BAD_CONNECTED = 0x59,
	DASH_MCU_FULL = 0x5a,
	DASH_MCU_ADAPTER_UPDATE = 0x5b,
	DASH_MCU_TEMP_OVER = 0x5c,
	DASH_MCU_BTB_TEMP_OVER = 0x5d,
	DASH_MCU_ADAPTER_VERSION = 0x5e,
	DASH_DAEMON_ADAPTER_ID = 0x5f,
};

/* Bits 2:1 carry the reply and bit 0 identifies the fuel gauge. */
enum dash_mcu_reply {
	DASH_MCU_CURRENT_LIMIT = 0x2,
	DASH_MCU_ALLOW = 0x4,
	DASH_MCU_REJECT = 0x6,
};

enum dash_irq_state {
	DASH_IRQ_MASKED,
	DASH_IRQ_ARMED,
	DASH_IRQ_PENDING,
	DASH_IRQ_RESYNC,
};

enum dash_route {
	DASH_ROUTE_NORMAL,
	DASH_ROUTE_MCU,
	DASH_ROUTE_VERSION,
	DASH_ROUTE_CHARGING,
	DASH_ROUTE_RESTORE,
	DASH_ROUTE_TRIED,
};

struct dash_event {
	struct file *file;
	u8 code;
};

/* SHA-256 of the STM8S MCL image carried by Guacamole Ice-umaru dashd. */
static const u8 dash_image_digest[SHA256_DIGEST_SIZE] = {
	0x48, 0x19, 0x5c, 0x4a, 0x2a, 0x4e, 0xd4, 0x60,
	0x6a, 0xe1, 0x6a, 0xd7, 0x5d, 0x0c, 0xf9, 0x1f,
	0x32, 0x6d, 0xbe, 0x00, 0x41, 0x65, 0x65, 0xff,
	0xa1, 0x3e, 0x4e, 0xfb, 0x07, 0xf4, 0x80, 0x3b,
};

static atomic_t dash_state_active = ATOMIC_INIT(0);
static atomic_t dash_state_starting = ATOMIC_INIT(0);
static atomic_t dash_cool_down = ATOMIC_INIT(0);

static struct file * const dash_auto_owner = INIT_ERR_PTR(-EUCLEAN);

static DEFINE_MUTEX(dash_active_lock);
static struct oneplus_dash *dash_active;
static struct proc_dir_entry *dash_fw_update_entry;
static int dash_fw_update_flag;

struct oneplus_dash {
	struct i2c_client *client;
	struct gpio_desc *reset;
	struct gpio_desc *clock;
	struct gpio_desc *data;
	struct gpio_descs *switches;
	struct pinctrl *pins;
	struct pinctrl_state *rx_pins;
	struct pinctrl_state *tx_pins;
	struct power_supply *gauge;
	u8 gauge_type;
	struct power_supply *input_supply;
	struct iio_channel *connector_therm;
	unsigned long connector_deadline;
	int connector_start_temp;
	struct notifier_block input_nb;
	struct delayed_work route_work;
	unsigned long route_deadline;
	enum dash_route route;
	struct file *gauge_file;
	struct wakeup_source *gauge_ws;
	struct delayed_work gauge_watchdog;
	unsigned long gauge_deadline;
	struct miscdevice misc;
	struct proc_dir_entry *warp_node;
	/* Serialize GPIO transactions and changes to the application state. */
	struct mutex lock;
	struct kref ref;
	wait_queue_head_t wait;
	atomic_t irq_state;
	ktime_t irq_masked_at;
	int irq;
	struct dash_event event;
	u8 flash_digest[SHA256_DIGEST_SIZE];
	bool flash_digest_valid;
	bool flash_verified;
	bool firmware_seen;
	bool adapter_update_pending;
	bool running;
	bool removed;
	bool gauge_held;
	unsigned int open_count;
	bool auto_enabled;
	struct work_struct auto_fw_work;
	struct work_struct auto_event_work;
};

static void dash_notify_battery_changed(void)
{
	struct power_supply *batt;

	batt = power_supply_get_by_name("battery");
	if (!batt)
		return;
	power_supply_changed(batt);
	power_supply_put(batt);
}

static void dash_set_state(bool starting, bool active)
{
	int old_starting = atomic_xchg(&dash_state_starting, starting ? 1 : 0);
	int old_active = atomic_xchg(&dash_state_active, active ? 1 : 0);

	if (old_starting != (starting ? 1 : 0) || old_active != (active ? 1 : 0))
		dash_notify_battery_changed();
}

bool oneplus_dash_is_active(void)
{
	return atomic_read(&dash_state_active) != 0;
}
EXPORT_SYMBOL_GPL(oneplus_dash_is_active);

bool oneplus_dash_is_starting(void)
{
	return atomic_read(&dash_state_starting) != 0;
}
EXPORT_SYMBOL_GPL(oneplus_dash_is_starting);

int oneplus_dash_set_cool_down(int level)
{
	if (level < 0)
		return -EINVAL;

	atomic_set(&dash_cool_down, level);
	return 0;
}
EXPORT_SYMBOL_GPL(oneplus_dash_set_cool_down);

static int dash_reset(struct oneplus_dash *dash, bool application)
{
	int ret;

	ret = gpiod_set_value_cansleep(dash->clock, application);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	ret = gpiod_set_value_cansleep(dash->reset, 1);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	ret = gpiod_set_value_cansleep(dash->reset, 0);
	if (ret)
		return ret;
	if (application) {
		usleep_range(5000, 5500);
	} else {
		msleep(2500);
		ret = gpiod_set_value_cansleep(dash->clock, 1);
		if (ret)
			return ret;
		usleep_range(10000, 11000);
	}

	return 0;
}

static int dash_flash_read_row(struct i2c_client *client, u8 *row)
{
	int ret;

	usleep_range(2000, 2100);
	ret = i2c_smbus_read_i2c_block_data(client, DASH_FLASH_READ,
					    DASH_FLASH_BLOCK_SIZE, row);
	if (ret != DASH_FLASH_BLOCK_SIZE)
		return ret < 0 ? ret : -EIO;

	usleep_range(2000, 2100);
	ret = i2c_smbus_read_i2c_block_data(client, DASH_FLASH_READ,
					    DASH_FLASH_BLOCK_SIZE,
					    row + DASH_FLASH_BLOCK_SIZE);
	if (ret != DASH_FLASH_BLOCK_SIZE)
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int dash_verify_flash(struct i2c_client *client,
			     u8 digest[SHA256_DIGEST_SIZE])
{
	u8 address[] = { DASH_FLASH_START >> 8, DASH_FLASH_START & 0xff };
	u8 record[DASH_FLASH_RECORD_SIZE];
	struct sha256_ctx sha;
	unsigned int addr;
	int ret;

	/* Set the bootloader read pointer. This command does not write flash. */
	ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_ADDRESS,
					     sizeof(address), address);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	sha256_init(&sha);
	for (addr = DASH_FLASH_START; addr < DASH_FLASH_END;
	     addr += DASH_FLASH_ROW_SIZE) {
		put_unaligned_le16(addr, record);
		ret = dash_flash_read_row(client, record + sizeof(u16));
		if (ret)
			return ret;

		sha256_update(&sha, record, sizeof(record));
	}
	sha256_final(&sha, digest);
	if (memcmp(digest, dash_image_digest, SHA256_DIGEST_SIZE)) {
		dev_warn(&client->dev, "unexpected STM8S flash digest: %*phN\n",
			 SHA256_DIGEST_SIZE, digest);
		return -EKEYREJECTED;
	}

	return 0;
}

static int dash_validate_image(const u8 *image, size_t size)
{
	unsigned int prev_addr = 0;
	size_t offset;

	if (!size || size > DASH_IMAGE_SIZE || size % DASH_FLASH_RECORD_SIZE)
		return -EINVAL;

	for (offset = 0; offset < size; offset += DASH_FLASH_RECORD_SIZE) {
		unsigned int addr = get_unaligned_le16(image + offset);

		if (addr < DASH_FLASH_START || addr >= DASH_FLASH_END ||
		    (addr - DASH_FLASH_START) % DASH_FLASH_ROW_SIZE)
			return -EINVAL;
		if (offset && addr <= prev_addr)
			return -EINVAL;
		prev_addr = addr;
	}

	return 0;
}

static int dash_flash_check_image(struct i2c_client *client,
				  const u8 *image, size_t size)
{
	u8 address[] = { DASH_FLASH_START >> 8, DASH_FLASH_START & 0xff };
	u8 row[DASH_FLASH_ROW_SIZE];
	size_t nrecords = size / DASH_FLASH_RECORD_SIZE;
	size_t record_idx = 0;
	unsigned int addr;
	int ret;

	ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_ADDRESS,
					     sizeof(address), address);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	for (addr = DASH_FLASH_START; addr < DASH_FLASH_END;
	     addr += DASH_FLASH_ROW_SIZE) {
		ret = dash_flash_read_row(client, row);
		if (ret)
			return ret;

		if (record_idx < nrecords) {
			const u8 *rec = image + record_idx * DASH_FLASH_RECORD_SIZE;

			if (get_unaligned_le16(rec) == addr) {
				if (memcmp(row, rec + sizeof(u16), sizeof(row)))
					return -EKEYREJECTED;
				record_idx++;
			}
		}
	}

	return record_idx == nrecords ? 0 : -EKEYREJECTED;
}

static int dash_flash_erase(struct i2c_client *client)
{
	u8 zero = 0, ack = 0;
	unsigned int i, addr = DASH_FLASH_START;
	int ret;

	for (i = 0; i < DASH_FLASH_ERASE_COUNT; i++) {
		u8 address[] = { addr >> 8, addr & 0xff };

		ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_ADDRESS,
						     sizeof(address), address);
		if (ret)
			return ret;

		ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_ERASE,
						     sizeof(zero), &zero);
		if (ret)
			return ret;

		usleep_range(1000, 1100);
		ret = i2c_smbus_read_i2c_block_data(client, DASH_FLASH_ERASE,
						    sizeof(ack), &ack);
		if (ret != sizeof(ack))
			return ret < 0 ? ret : -EIO;

		addr += DASH_FLASH_ERASE_STEP;
	}

	usleep_range(10000, 11000);
	return 0;
}

static int dash_flash_write_block(struct i2c_client *client, const u8 *block)
{
	u8 zero = 0, ack = 0;
	int ret;

	ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_WRITE,
					     DASH_FLASH_BLOCK_SIZE, block);
	if (ret)
		return ret;

	ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_COMMIT,
					     sizeof(zero), &zero);
	if (ret)
		return ret;

	ret = i2c_smbus_read_i2c_block_data(client, DASH_FLASH_COMMIT,
					    sizeof(ack), &ack);
	return ret == sizeof(ack) ? 0 : (ret < 0 ? ret : -EIO);
}

static int dash_flash_write_image(struct i2c_client *client,
				  const u8 *image, size_t size)
{
	size_t offset;
	int ret;

	for (offset = 0; offset < size; offset += DASH_FLASH_RECORD_SIZE) {
		unsigned int addr = get_unaligned_le16(image + offset);
		u8 address[] = { addr >> 8, addr & 0xff };

		ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_ADDRESS,
						     sizeof(address), address);
		if (ret)
			return ret;

		ret = dash_flash_write_block(client, image + offset + sizeof(u16));
		if (ret)
			return ret;

		ret = dash_flash_write_block(client, image + offset + sizeof(u16) +
					     DASH_FLASH_BLOCK_SIZE);
		if (ret)
			return ret;

		usleep_range(2000, 2100);
	}

	return 0;
}

static int dash_flash_jump_app(struct i2c_client *client)
{
	u8 zero = 0, ack = 0;
	int ret;

	usleep_range(2000, 2100);
	ret = i2c_smbus_write_i2c_block_data(client, DASH_FLASH_JUMP,
					     sizeof(zero), &zero);
	if (ret)
		return ret;

	ret = i2c_smbus_read_i2c_block_data(client, DASH_FLASH_JUMP,
					    sizeof(ack), &ack);
	return ret == sizeof(ack) ? 0 : (ret < 0 ? ret : -EIO);
}

static void dash_free(struct kref *ref)
{
	struct oneplus_dash *dash = container_of(ref, struct oneplus_dash, ref);

	kfree(dash);
}

static void dash_put(void *data)
{
	struct oneplus_dash *dash = data;

	kref_put(&dash->ref, dash_free);
}

static bool dash_charge_prepared(struct oneplus_dash *dash)
{
	return dash->route == DASH_ROUTE_VERSION || dash->route == DASH_ROUTE_CHARGING;
}

static bool dash_holds_route(struct oneplus_dash *dash)
{
	return dash->route == DASH_ROUTE_MCU || dash_charge_prepared(dash) ||
	       dash->route == DASH_ROUTE_RESTORE;
}

static void dash_release_gauge(struct oneplus_dash *dash, enum bq27541_bus_release release)
{
	if (!dash->gauge_held)
		return;

	cancel_delayed_work(&dash->gauge_watchdog);
	if (dash->input_supply && !dash_holds_route(dash))
		qcom_smb5_release_dash_input(dash->input_supply, dash->misc.parent,
					    QCOM_SMB5_DASH_RESTORE_LIMIT);
	bq27541_release_bus(dash->gauge, dash->misc.parent, release);
	dash->gauge_file = NULL;
	dash->gauge_held = false;
	if (!dash_holds_route(dash))
		__pm_relax(dash->gauge_ws);
}

static void dash_gauge_watchdog(struct work_struct *work)
{
	struct oneplus_dash *dash = container_of(to_delayed_work(work),
					       struct oneplus_dash, gauge_watchdog);
	unsigned long now;

	guard(mutex)(&dash->lock);
	if (!dash->gauge_file)
		return;
	now = jiffies;
	if (time_after_eq(now, dash->gauge_deadline) ||
	    (dash->input_supply &&
	     qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent))) {
		dash->event = (struct dash_event){};
		dash_release_gauge(dash, BQ27541_BUS_RETURN);
		return;
	}
	if (dash->input_supply)
		mod_delayed_work(system_percpu_wq, &dash->gauge_watchdog,
				 min(dash->gauge_deadline - now,
				     msecs_to_jiffies(DASH_INPUT_RECHECK_MS)));
}

static int dash_resync_mcu(struct oneplus_dash *dash);

static int dash_open(struct inode *inode, struct file *file)
{
	struct oneplus_dash *dash = container_of(file->private_data,
					       struct oneplus_dash, misc);

	kref_get(&dash->ref);
	file->private_data = dash;
	scoped_guard(mutex, &dash->lock) {
		WRITE_ONCE(dash->open_count, dash->open_count + 1);
		if (dash->event.file == dash_auto_owner ||
		    (dash->open_count == 1 && dash->auto_enabled &&
		     (dash_holds_route(dash) || dash->gauge_held))) {
			if (!dash->removed && dash_holds_route(dash))
				dash_resync_mcu(dash);
			dash->event = (struct dash_event){};
			dash->adapter_update_pending = false;
			if (dash->gauge_file == dash_auto_owner ||
			    (dash->auto_enabled && !dash->gauge_file))
				dash_release_gauge(dash, BQ27541_BUS_RETURN);
		} else if (dash->gauge_file == dash_auto_owner) {
			dash_release_gauge(dash, BQ27541_BUS_RETURN);
		}
	}
	return stream_open(inode, file);
}

static int dash_release(struct inode *inode, struct file *file)
{
	struct oneplus_dash *dash = file->private_data;

	scoped_guard(mutex, &dash->lock) {
		if (!dash->removed && dash->event.file == file && dash_holds_route(dash))
			dash_resync_mcu(dash);
		if (dash->event.file == file) {
			dash->event = (struct dash_event){};
			dash->adapter_update_pending = false;
		}
		if (dash->gauge_file == file)
			dash_release_gauge(dash, BQ27541_BUS_RETURN);
		if (dash->open_count)
			WRITE_ONCE(dash->open_count, dash->open_count - 1);
	}
	dash_put(dash);
	return 0;
}

static void dash_mask_irq(struct oneplus_dash *dash);

static int dash_isp_update(struct oneplus_dash *dash, const u8 *image,
			   size_t size, const u8 digest[SHA256_DIGEST_SIZE])
{
	unsigned int attempt;
	int ret, restore_ret;

	if (dash->flash_digest_valid && size == DASH_IMAGE_SIZE &&
	    !memcmp(digest, dash->flash_digest, SHA256_DIGEST_SIZE)) {
		if (!dash->flash_verified)
			dev_info(dash->misc.parent,
				 "STM8S flash matches firmware image; skipping ISP reset\n");
		dash->flash_verified = true;
		return 0;
	}

	if (dash_holds_route(dash) || dash->gauge_held)
		return -EBUSY;

	if (dash->gauge_ws)
		__pm_stay_awake(dash->gauge_ws);

	dash->running = false;
	dash_mask_irq(dash);
	dash->event = (struct dash_event){};
	dash_set_state(false, false);
	dash->flash_digest_valid = false;
	dash->flash_verified = false;
	dash->firmware_seen = false;

	ret = dash_reset(dash, false);
	if (ret)
		goto restore_app;

	ret = dash_flash_check_image(dash->client, image, size);
	if (ret == -EKEYREJECTED) {
		dev_info(dash->misc.parent,
			 "updating STM8S firmware (%zu bytes)\n", size);
		for (attempt = 0; attempt <= DASH_FLASH_UPDATE_RETRIES; attempt++) {
			if (attempt > 0) {
				ret = dash_reset(dash, false);
				if (ret)
					break;
				msleep(1000);
			}
			ret = dash_flash_erase(dash->client);
			if (ret)
				continue;
			ret = dash_flash_write_image(dash->client, image, size);
			if (ret)
				continue;
			ret = dash_flash_check_image(dash->client, image, size);
			if (!ret)
				break;
			dev_warn(dash->misc.parent,
				 "STM8S flash verify attempt %u failed (%d)\n",
				 attempt + 1, ret);
		}
		if (!ret)
			ret = dash_flash_jump_app(dash->client);
	}

restore_app:
	restore_ret = dash_reset(dash, true);
	if (!ret && !restore_ret && size == DASH_IMAGE_SIZE) {
		memcpy(dash->flash_digest, digest, SHA256_DIGEST_SIZE);
		dash->flash_digest_valid = true;
		dash->flash_verified = true;
	}

	if (dash->gauge_ws)
		__pm_relax(dash->gauge_ws);

	return ret ?: restore_ret;
}

static ssize_t dash_write(struct file *file, const char __user *buf,
			  size_t size, loff_t *pos)
{
	struct oneplus_dash *dash = file->private_data;
	u8 digest[SHA256_DIGEST_SIZE];
	u8 *image;
	int ret;

	if (!size || size > DASH_IMAGE_SIZE || size % DASH_FLASH_RECORD_SIZE)
		return -EINVAL;

	image = memdup_user(buf, size);
	if (IS_ERR(image))
		return PTR_ERR(image);

	ret = dash_validate_image(image, size);
	if (ret) {
		kfree(image);
		return ret;
	}

	sha256(image, size, digest);

	scoped_guard(mutex, &dash->lock) {
		if (dash->removed) {
			ret = -ENODEV;
		} else {
			ret = dash_isp_update(dash, image, size, digest);
			if (!ret)
				dash->firmware_seen = true;
		}
	}

	kfree(image);
	if (ret)
		return ret;

	return size;
}

static irqreturn_t dash_irq(int irq, void *data)
{
	struct oneplus_dash *dash = data;

	if (atomic_cmpxchg(&dash->irq_state, DASH_IRQ_ARMED, DASH_IRQ_PENDING) ==
	    DASH_IRQ_ARMED) {
		disable_irq_nosync(irq);
		dash->irq_masked_at = ktime_get();
		wake_up_interruptible(&dash->wait);
		if (READ_ONCE(dash->auto_enabled) && !READ_ONCE(dash->open_count))
			queue_work(system_highpri_wq, &dash->auto_event_work);
	}

	return IRQ_HANDLED;
}

static void dash_arm_irq(struct oneplus_dash *dash)
{
	atomic_set(&dash->irq_state, DASH_IRQ_ARMED);
	enable_irq(dash->irq);
	if (dash->route == DASH_ROUTE_NORMAL && dash->input_supply && dash->tx_pins)
		queue_delayed_work(system_percpu_wq, &dash->route_work,
				   msecs_to_jiffies(DASH_ROUTE_DELAY_MS));
}

static void dash_mask_irq(struct oneplus_dash *dash)
{
	if (atomic_xchg(&dash->irq_state, DASH_IRQ_MASKED) == DASH_IRQ_ARMED)
		disable_irq(dash->irq);
	else
		synchronize_irq(dash->irq);
}

static int dash_start_application(struct oneplus_dash *dash)
{
	int ret;

	ret = dash_reset(dash, true);
	if (ret)
		return ret;
	dash->event = (struct dash_event){};
	dash_release_gauge(dash, BQ27541_BUS_RETURN);
	dash->running = true;
	dash_arm_irq(dash);
	return 0;
}

static int dash_check_battery(struct oneplus_dash *dash, bool admission)
{
	union power_supply_propval temp, capacity, voltage;
	int ret;

	ret = power_supply_get_property(dash->gauge, POWER_SUPPLY_PROP_TEMP, &temp);
	if (ret)
		return ret;
	ret = power_supply_get_property(dash->gauge, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					&voltage);
	if (ret)
		return ret;
	if (temp.intval < DASH_MIN_TEMP_DECIC || temp.intval > DASH_MAX_TEMP_DECIC ||
	    voltage.intval <= 0 || voltage.intval > DASH_BATTERY_OVP_UV)
		return -ERANGE;
	if (!admission)
		return 0;
	ret = power_supply_get_property(dash->gauge, POWER_SUPPLY_PROP_CAPACITY, &capacity);
	if (ret)
		return ret;
	if (capacity.intval < DASH_SOC_MIN || capacity.intval > DASH_SOC_MAX ||
	    (voltage.intval < DASH_MIN_VOLTAGE_UV &&
	     capacity.intval < DASH_SOC_MIN_AT_LOW_VOLTAGE))
		return -ERANGE;
	return 0;
}

static int dash_check_connector(struct oneplus_dash *dash, unsigned long *delay)
{
	union power_supply_propval batt;
	int connector, delta, ret;

	if (!dash->connector_therm)
		return -EOPNOTSUPP;
	ret = iio_read_channel_processed(dash->connector_therm, &connector);
	if (ret)
		return ret;
	ret = power_supply_get_property(dash->gauge, POWER_SUPPLY_PROP_TEMP, &batt);
	if (ret)
		return ret;
	delta = connector - batt.intval * 100;
	if (connector <= DASH_CONN_MIN_MC || connector >= DASH_CONN_CRITICAL_MC ||
	    (connector >= DASH_CONN_HOT_MC && delta >= DASH_CONN_DELTA_MC))
		return -ERANGE;
	if (connector >= DASH_CONN_CHECK_MC ||
	    (connector >= DASH_CONN_BASE_MC && delta >= DASH_CONN_DELTA_MC)) {
		if (dash->connector_deadline && time_before_eq(jiffies, dash->connector_deadline)) {
			if (connector - dash->connector_start_temp >= DASH_CONN_RISE_MC)
				return -ERANGE;
		} else {
			dash->connector_start_temp = connector;
			dash->connector_deadline = jiffies +
				msecs_to_jiffies(DASH_CONN_RISE_WINDOW_MS);
		}
	} else {
		dash->connector_deadline = 0;
	}
	if (delay)
		*delay = msecs_to_jiffies(connector >= DASH_CONN_HOT_MC ?
					 DASH_CONN_HOT_CHECK_MS : DASH_CONN_CHECK_MS);
	return 0;
}

static int dash_hold_gauge(struct oneplus_dash *dash, struct file *file)
{
	int ret;

	if (!dash->gauge || !dash->tx_pins)
		return -EOPNOTSUPP;
	if (dash->gauge_held)
		return -EBUSY;

	ret = bq27541_hold_bus(dash->gauge, dash->misc.parent);
	if (ret)
		return ret;
	ret = dash_check_battery(dash, true);
	if (ret)
		goto release;
	if (dash->input_supply) {
		if (dash_holds_route(dash))
			ret = qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent);
		else
			ret = qcom_smb5_hold_dash_input(dash->input_supply, dash->misc.parent);
		if (ret)
			goto release;
	}

	dash->gauge_file = file;
	dash->gauge_held = true;
	__pm_stay_awake(dash->gauge_ws);
	if (dash_holds_route(dash))
		return 0;
	dash->gauge_deadline = jiffies + msecs_to_jiffies(DASH_GAUGE_WATCHDOG_MS);
	mod_delayed_work(system_percpu_wq, &dash->gauge_watchdog,
			 msecs_to_jiffies(dash->input_supply ? DASH_INPUT_RECHECK_MS :
						       DASH_GAUGE_WATCHDOG_MS));
	return 0;

release:
	bq27541_release_bus(dash->gauge, dash->misc.parent, BQ27541_BUS_RETURN);
	return ret;
}

static int dash_prepare_gauge(struct oneplus_dash *dash, struct file *file)
{
	int ret;

	if (dash->event.code != DASH_MCU_FAST_PRESENT)
		return -ENODATA;
	if (dash->route != DASH_ROUTE_VERSION) {
		ret = dash_hold_gauge(dash, file);
		if (!ret)
			dash_set_state(true, false);
		return ret;
	}
	if (!dash->gauge_held || dash->gauge_file)
		return -EBUSY;
	ret = dash_check_battery(dash, true);
	if (!ret) {
		dash->gauge_file = file;
		dash_set_state(true, false);
	}
	return ret;
}

static int dash_restore_rx(struct oneplus_dash *dash)
{
	int ret, pins_ret = 0;

	ret = gpiod_direction_input(dash->data);
	if (dash->rx_pins)
		pins_ret = pinctrl_select_state(dash->pins, dash->rx_pins);
	return ret ?: pins_ret;
}

static int dash_set_usb_switches(struct oneplus_dash *dash, bool enable)
{
	struct gpio_desc **gpios = dash->switches->desc;
	int first, second;

	first = gpiod_set_value_cansleep(gpios[0], enable);
	second = gpiod_set_value_cansleep(gpios[1], enable && !first);
	if (first || second)
		return first ?: second;
	first = gpiod_get_value_cansleep(gpios[0]);
	second = gpiod_get_value_cansleep(gpios[1]);
	if (first < 0 || second < 0)
		return first < 0 ? first : second;
	return first == enable && second == enable ? 0 : -EIO;
}

static int dash_restore_route(struct oneplus_dash *dash, bool restart)
{
	int reset_ret, ret, switch_ret;

	dash_set_state(false, false);
	dash->adapter_update_pending = false;
	dash->route = DASH_ROUTE_RESTORE;
	dash->running = false;
	dash_mask_irq(dash);
	atomic_set(&dash->irq_state, DASH_IRQ_RESYNC);
	reset_ret = gpiod_set_value_cansleep(dash->reset, 1);
	if (!reset_ret) {
		reset_ret = gpiod_get_value_cansleep(dash->reset);
		reset_ret = reset_ret == 1 ? 0 : (reset_ret ?: -EIO);
	}
	/* Disconnect the MCU even if reset assertion fails. */
	switch_ret = dash_set_usb_switches(dash, false);
	ret = reset_ret ?: switch_ret;
	if (!ret && restart) {
		ret = dash_restore_rx(dash);
		if (!ret)
			ret = dash_start_application(dash);
	}
	if (!restart && !reset_ret)
		usleep_range(10000, 11000);
	if (!ret)
		ret = qcom_smb5_release_dash_input(dash->input_supply, dash->misc.parent,
						  QCOM_SMB5_DASH_RESTORE_LIMIT);
	if (ret && restart) {
		dash->running = false;
		dash_mask_irq(dash);
		atomic_set(&dash->irq_state, DASH_IRQ_RESYNC);
		dev_err_ratelimited(dash->misc.parent, "USB route recovery: %pe\n", ERR_PTR(ret));
		mod_delayed_work(system_percpu_wq, &dash->route_work,
				 msecs_to_jiffies(DASH_INPUT_RECHECK_MS));
		return ret;
	}

	if (ret)
		qcom_smb5_release_dash_input(dash->input_supply, dash->misc.parent,
					    QCOM_SMB5_DASH_KEEP_LIMIT);
	dash_release_gauge(dash, reset_ret ? BQ27541_BUS_KEEP_CACHED : BQ27541_BUS_RETURN);
	dash->route = DASH_ROUTE_TRIED;
	dash->connector_deadline = 0;
	__pm_relax(dash->gauge_ws);
	if (restart)
		mod_delayed_work(system_percpu_wq, &dash->route_work, 0);
	return ret;
}

static int dash_resync_mcu(struct oneplus_dash *dash)
{
	int ret;

	if (dash_holds_route(dash))
		return dash_restore_route(dash, true);

	dash_set_state(false, false);
	dash->adapter_update_pending = false;
	dash->running = false;
	/* Hold the MCU in reset before raising a clock left low by a fault. */
	ret = gpiod_set_value_cansleep(dash->reset, 1);
	if (ret)
		return ret;
	ret = dash_restore_rx(dash);
	return ret ?: dash_start_application(dash);
}

static void dash_route_to_mcu(struct oneplus_dash *dash)
{
	int ret;

	ret = qcom_smb5_hold_dash_input(dash->input_supply, dash->misc.parent);
	if (ret)
		return;
	if (atomic_cmpxchg(&dash->irq_state, DASH_IRQ_ARMED, DASH_IRQ_MASKED) !=
	    DASH_IRQ_ARMED) {
		qcom_smb5_release_dash_input(dash->input_supply, dash->misc.parent,
					    QCOM_SMB5_DASH_RESTORE_LIMIT);
		return;
	}
	disable_irq(dash->irq);
	dash->route = DASH_ROUTE_RESTORE;
	__pm_stay_awake(dash->gauge_ws);
	ret = gpiod_set_value_cansleep(dash->reset, 1);
	if (ret)
		goto restore;
	usleep_range(10000, 11000);
	ret = qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent);
	if (ret)
		goto restore;
	ret = dash_set_usb_switches(dash, true);
	if (ret)
		goto restore;
	/* The vendor switch wait and the MCU reset hold are each 10 ms. */
	usleep_range(20000, 21000);
	ret = qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent);
	if (ret)
		goto restore;
	dash_arm_irq(dash);
	ret = gpiod_set_value_cansleep(dash->reset, 0);
	if (ret)
		goto restore;
	dash->route = DASH_ROUTE_MCU;
	dash->route_deadline = jiffies + msecs_to_jiffies(DASH_ROUTE_TIMEOUT_MS);
	mod_delayed_work(system_percpu_wq, &dash->route_work,
			 msecs_to_jiffies(DASH_INPUT_RECHECK_MS));
	return;

restore:
	dev_dbg(dash->misc.parent, "Dash USB route: %d\n", ret);
	dash_restore_route(dash, true);
}

static void dash_route_work(struct work_struct *work)
{
	struct oneplus_dash *dash = container_of(to_delayed_work(work),
					       struct oneplus_dash, route_work);
	union power_supply_propval present;
	unsigned long now, delay = msecs_to_jiffies(DASH_INPUT_RECHECK_MS);
	int ret;

	guard(mutex)(&dash->lock);
	if (dash->removed)
		return;
	if (dash_holds_route(dash)) {
		now = jiffies;
		if (dash->route == DASH_ROUTE_RESTORE ||
		    time_after_eq(now, dash->route_deadline) ||
		    qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent) ||
		    (dash_charge_prepared(dash) && dash_check_connector(dash, &delay)))
			dash_restore_route(dash, true);
		else
			mod_delayed_work(system_percpu_wq, &dash->route_work,
					 min(dash->route_deadline - now, delay));
		return;
	}
	if (!dash->running)
		return;
	ret = power_supply_get_property(dash->input_supply, POWER_SUPPLY_PROP_PRESENT, &present);
	if (ret)
		return;
	if (!present.intval)
		dash->route = DASH_ROUTE_NORMAL;
	else if (dash->route == DASH_ROUTE_NORMAL &&
		 atomic_read(&dash->irq_state) == DASH_IRQ_ARMED &&
		 !dash_check_battery(dash, true))
		dash_route_to_mcu(dash);
}

static int dash_input_changed(struct notifier_block *nb, unsigned long event, void *data)
{
	struct oneplus_dash *dash = container_of(nb, struct oneplus_dash, input_nb);

	if (event != PSY_EVENT_PROP_CHANGED ||
	    (data != dash->input_supply && data != dash->gauge))
		return NOTIFY_DONE;
	guard(mutex)(&dash->lock);
	if (dash->removed)
		return NOTIFY_DONE;
	if (dash_holds_route(dash) && data == dash->input_supply)
		mod_delayed_work(system_percpu_wq, &dash->route_work, 0);
	else if (dash->running && (dash->route == DASH_ROUTE_NORMAL ||
		 (dash->route == DASH_ROUTE_TRIED && data == dash->input_supply)))
		queue_delayed_work(system_percpu_wq, &dash->route_work,
				   msecs_to_jiffies(DASH_ROUTE_DELAY_MS));
	return NOTIFY_OK;
}

static void dash_unregister_input_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static int dash_reply(struct oneplus_dash *dash, enum dash_mcu_event event,
		      enum dash_mcu_reply reply)
{
	u8 bits = reply | dash->gauge_type;
	int i, ret, restore_ret;

	if (dash->event.code != event)
		return -ENODATA;
	if (!dash->tx_pins)
		return -EOPNOTSUPP;

	dash->event.code = 0;
	usleep_range(2000, 2100);
	ret = gpiod_direction_output(dash->data, 0);
	if (ret)
		goto restore;
	ret = pinctrl_select_state(dash->pins, dash->tx_pins);
	if (ret)
		goto restore;

	for (i = 2; i >= 0; i--) {
		ret = gpiod_set_value_cansleep(dash->data, !!(bits & BIT(i)));
		if (ret)
			break;
		ret = gpiod_set_value_cansleep(dash->clock, 0);
		if (ret)
			break;
		usleep_range(1000, 1100);
		ret = gpiod_set_value_cansleep(dash->clock, 1);
		if (ret)
			break;
		usleep_range(19000, 20000);
	}

restore:
	restore_ret = dash_restore_rx(dash);
	if (ret || restore_ret)
		return ret ?: restore_ret;
	dash->event = (struct dash_event){};
	atomic_set(&dash->irq_state, DASH_IRQ_MASKED);
	return 0;
}

static int dash_reject_fast_charge(struct oneplus_dash *dash, enum dash_mcu_event event)
{
	int ret;

	dash_set_state(false, false);
	ret = dash_reply(dash, event, DASH_MCU_REJECT);
	if (!ret && dash_holds_route(dash))
		ret = dash_restore_route(dash, true);
	return ret;
}

static void dash_refresh_deadline(struct oneplus_dash *dash, unsigned long delay)
{
	dash->route_deadline = jiffies + msecs_to_jiffies(DASH_GAUGE_WATCHDOG_MS);
	mod_delayed_work(system_percpu_wq, &dash->route_work, delay);
}

static int dash_prepare_charge(struct oneplus_dash *dash, unsigned long *delay)
{
	int ret;

	if (time_after_eq(jiffies, dash->route_deadline))
		return -ETIMEDOUT;
	ret = dash_check_connector(dash, delay);
	if (ret)
		return ret;
	if (dash->route == DASH_ROUTE_VERSION ||
	    dash->route == DASH_ROUTE_CHARGING)
		return qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent);
	ret = qcom_smb5_start_dash_charge(dash->input_supply, dash->misc.parent);
	return ret ?: dash_check_connector(dash, delay);
}

static int dash_request_adapter_id(struct oneplus_dash *dash, struct file *file)
{
	bool was_charging = dash->route == DASH_ROUTE_CHARGING;
	unsigned long delay;
	int ret, restore_ret;

	if (dash->route != DASH_ROUTE_MCU && dash->route != DASH_ROUTE_CHARGING) {
		ret = -EOPNOTSUPP;
		goto restore;
	}
	if (!dash->gauge_held) {
		ret = dash_hold_gauge(dash, file);
		if (ret)
			goto restore;
	}
	ret = dash_prepare_charge(dash, &delay);
	if (ret)
		goto restore;
	dash->route = DASH_ROUTE_VERSION;
	dash->gauge_file = NULL;
	ret = dash_reply(dash, DASH_MCU_ADAPTER_VERSION, DASH_MCU_ALLOW);
	if (ret)
		goto restore;
	dash_set_state(true, was_charging);
	dash_refresh_deadline(dash, delay);
	return 0;

restore:
	restore_ret = dash_resync_mcu(dash);
	return restore_ret ?: ret;
}

static int dash_allow_fast_charge(struct oneplus_dash *dash, struct file *file)
{
	unsigned long delay;
	int ret;

	if (dash->event.code != DASH_MCU_FAST_PRESENT)
		return -ENODATA;
	if ((dash->route != DASH_ROUTE_MCU && dash->route != DASH_ROUTE_VERSION) ||
	    !dash->connector_therm)
		return -EOPNOTSUPP;
	if (dash->gauge_file != file)
		return -EPERM;
	ret = dash_prepare_charge(dash, &delay);
	if (ret)
		return ret;
	dash->route = DASH_ROUTE_CHARGING;
	dash->gauge_file = NULL;
	ret = dash_reply(dash, DASH_MCU_FAST_PRESENT, DASH_MCU_ALLOW);
	if (!ret) {
		dash_set_state(false, true);
		dash_refresh_deadline(dash, delay);
	}
	return ret;
}

static int dash_gauge_grant(struct oneplus_dash *dash)
{
	unsigned long delay;
	int ret, restore_ret;

	if (dash->event.code != DASH_MCU_GAUGE_READY)
		return -ENODATA;
	if (dash->route != DASH_ROUTE_CHARGING) {
		ret = -EOPNOTSUPP;
		goto restore;
	}
	if (time_after_eq(jiffies, dash->route_deadline)) {
		ret = -ETIMEDOUT;
		goto restore;
	}
	ret = qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent);
	if (ret)
		goto restore;
	ret = bq27541_refresh_bus(dash->gauge, dash->misc.parent);
	if (ret)
		goto restore;
	ret = dash_check_battery(dash, false);
	if (ret)
		goto restore;
	ret = dash_check_connector(dash, &delay);
	if (ret)
		goto restore;
	ret = qcom_smb5_check_dash_input(dash->input_supply, dash->misc.parent);
	if (ret)
		goto restore;
	ret = dash_reply(dash, DASH_MCU_GAUGE_READY,
			 atomic_read(&dash_cool_down) > 0 ?
			 DASH_MCU_CURRENT_LIMIT : DASH_MCU_ALLOW);
	if (ret)
		goto restore;
	qcom_smb5_dash_charge_sampled(dash->input_supply, dash->misc.parent);
	dash_refresh_deadline(dash, delay);
	return 0;

restore:
	restore_ret = dash_resync_mcu(dash);
	return restore_ret ?: ret;
}

static int dash_read_frame_locked(struct oneplus_dash *dash, u8 *frame_out)
{
	s64 settle_us;
	int i, bit, ret;
	u8 frame = 0;

	lockdep_assert_held(&dash->lock);

	/* A reader can observe PENDING before the handler masks the IRQ. */
	synchronize_irq(dash->irq);
	dash->event = (struct dash_event){};
	/* Recover a partial transfer or an outstanding reply before rearming. */
	atomic_set(&dash->irq_state, DASH_IRQ_RESYNC);
	settle_us = DASH_MCU_RX_SETTLE_US -
		    ktime_us_delta(ktime_get(), dash->irq_masked_at);
	if (settle_us > 0)
		usleep_range(settle_us, settle_us + 1000);

	for (i = 0; i < 7; i++) {
		ret = gpiod_set_value_cansleep(dash->clock, 0);
		if (ret)
			return ret;
		usleep_range(1000, 1100);
		ret = gpiod_set_value_cansleep(dash->clock, 1);
		if (ret)
			return ret;
		usleep_range(19000, 20000);
		bit = gpiod_get_value_cansleep(dash->data);
		if (bit < 0)
			return bit;
		frame = (frame << 1) | bit;
	}

	*frame_out = frame;
	return 0;
}

static int dash_rearm_irq_locked(struct oneplus_dash *dash)
{
	int ret;

	lockdep_assert_held(&dash->lock);

	if (atomic_read(&dash->irq_state) == DASH_IRQ_RESYNC)
		return dash_resync_mcu(dash);
	if (!dash->running)
		return -EAGAIN;
	switch (atomic_read(&dash->irq_state)) {
	case DASH_IRQ_PENDING:
		return -EBUSY;
	case DASH_IRQ_ARMED:
		return 0;
	default:
		break;
	}

	dash->event = (struct dash_event){};
	if (!dash_charge_prepared(dash))
		dash_release_gauge(dash, BQ27541_BUS_RETURN);
	if (dash->tx_pins) {
		ret = dash_restore_rx(dash);
		if (ret)
			goto rearm_failed;
	}
	ret = gpiod_set_value_cansleep(dash->clock, 0);
	if (ret)
		goto rearm_failed;
	usleep_range(10000, 11000);
	ret = gpiod_set_value_cansleep(dash->clock, 1);
	if (ret)
		goto rearm_failed;
	dash_arm_irq(dash);
	return 0;

rearm_failed:
	if (dash_charge_prepared(dash))
		dash_resync_mcu(dash);
	return ret;
}

static long dash_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct oneplus_dash *dash = file->private_data;
	int ret, err;

	guard(mutex)(&dash->lock);
	if (dash->removed)
		return -ENODEV;
	if ((dash->event.file && dash->event.file != file) ||
	    (dash->gauge_file && dash->gauge_file != file))
		return -EBUSY;

	switch (cmd) {
	case DASH_NOTIFY_FIRMWARE_UPDATE:
		if (!dash->firmware_seen)
			return -ENODATA;
		if (atomic_read(&dash->irq_state) == DASH_IRQ_RESYNC)
			return dash_resync_mcu(dash);
		return dash->running ? 0 : dash_start_application(dash);
	case DASH_NOTIFY_FAST_PRESENT:
		/* dashd passes a scalar command offset despite the _IOW encoding. */
		if (arg == cmd + 1)
			return dash_prepare_gauge(dash, file);
		if (arg != cmd + 2 && arg != cmd + 3)
			return -EINVAL;
		err = 0;
		if (arg == cmd + 3) {
			err = dash_allow_fast_charge(dash, file);
			if (!err)
				return 0;
			if (dash->route == DASH_ROUTE_CHARGING) {
				ret = dash_resync_mcu(dash);
				return ret ?: err;
			}
		}
		ret = dash_reject_fast_charge(dash, DASH_MCU_FAST_PRESENT);
		if (ret)
			return ret;
		dash_release_gauge(dash, BQ27541_BUS_RETURN);
		return err;
	case DASH_NOTIFY_FAST_ABSENT:
		if (arg == cmd + 2)
			return 0;
		if (arg != cmd + 1)
			return -EINVAL;
		return dash_reject_fast_charge(dash, DASH_MCU_FAST_ABSENT);
	case DASH_NOTIFY_FULL:
		if (arg == cmd + 2 || arg == cmd + 3)
			return 0;
		if (arg != cmd + 1)
			return -EINVAL;
		if (dash->event.code != DASH_MCU_FULL && dash->event.code != DASH_MCU_BAD_CONNECTED)
			return -ENODATA;
		return dash_resync_mcu(dash);
	case DASH_NOTIFY_TEMP_OVER:
		if (arg == cmd + 2)
			return 0;
		if (arg != cmd + 1)
			return -EINVAL;
		if (dash->event.code != DASH_MCU_TEMP_OVER)
			return -ENODATA;
		return dash_resync_mcu(dash);
	case DASH_NOTIFY_BTB_TEMP_OVER:
		if (arg != cmd + 1)
			return -EINVAL;
		if (dash->event.code == DASH_MCU_ADAPTER_VERSION)
			return dash_request_adapter_id(dash, file);
		if (dash->event.code != DASH_MCU_BTB_TEMP_OVER)
			return -ENODATA;
		return dash_resync_mcu(dash);
	case DASH_NOTIFY_ADAPTER_FW_UPDATE:
		if (arg != cmd + 1 && arg != cmd + 2)
			return -EINVAL;
		if (dash->event.code != DASH_MCU_ADAPTER_UPDATE)
			return -ENODATA;
		if (arg == cmd + 1) {
			dash->adapter_update_pending = true;
			return 0;
		}
		if (!dash->adapter_update_pending)
			return -ENODATA;
		dash->adapter_update_pending = false;
		ret = dash_reject_fast_charge(dash, DASH_MCU_ADAPTER_UPDATE);
		if (ret)
			return ret;
		dash_release_gauge(dash, BQ27541_BUS_RETURN);
		return 0;
	case DASH_NOTIFY_ALLOW_READING_IIC:
		if (arg != cmd + 1)
			return -EINVAL;
		return dash_gauge_grant(dash);
	case DASH_NOTIFY_UNDEFINED_CMD:
	case DASH_NOTIFY_INVALID_DATA_CMD:
		return dash_holds_route(dash) ? dash_resync_mcu(dash) : 0;
	case DASH_NOTIFY_UPDATE_DASH_PRESENT:
		return arg == cmd + 1 ? 0 : -EINVAL;
	case DASH_NOTIFY_ADAPTER_INFO:
		if (arg < 1 || arg > 3)
			return -EINVAL;
		if (dash->route != DASH_ROUTE_VERSION || dash->event.code != DASH_DAEMON_ADAPTER_ID)
			return -ENODATA;
		dash->event.code = DASH_MCU_FAST_PRESENT;
		return 0;
	case DASH_NOTIFY_REQUEST_IRQ:
		return dash_rearm_irq_locked(dash);
	default:
		return -ENOTTY;
	}
}

static ssize_t dash_read(struct file *file, char __user *buf, size_t size,
			 loff_t *pos)
{
	struct oneplus_dash *dash = file->private_data;
	int ret;
	u8 frame = 0, event;

	if (!size)
		return 0;

	for (;;) {
		if (!(file->f_flags & O_NONBLOCK)) {
			ret = wait_event_interruptible(dash->wait,
						       READ_ONCE(dash->removed) ||
						       atomic_read(&dash->irq_state) ==
						       DASH_IRQ_PENDING);
			if (ret)
				return ret;
		}

		mutex_lock(&dash->lock);
		if (dash->removed) {
			mutex_unlock(&dash->lock);
			return -ENODEV;
		}
		if (atomic_cmpxchg(&dash->irq_state, DASH_IRQ_PENDING,
				   DASH_IRQ_MASKED) == DASH_IRQ_PENDING)
			break;
		mutex_unlock(&dash->lock);

		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
	}

	ret = dash_read_frame_locked(dash, &frame);
	if (ret)
		goto out;

	/* dashd interprets the next raw byte as the ID and synthesizes 0x5f. */
	event = dash->route == DASH_ROUTE_VERSION ? DASH_DAEMON_ADAPTER_ID : frame;
	switch (event) {
	case DASH_MCU_FAST_ABSENT:
		if (dash->route != DASH_ROUTE_CHARGING)
			dash_release_gauge(dash, BQ27541_BUS_RETURN);
		fallthrough;
	case DASH_MCU_FAST_PRESENT:
	case DASH_MCU_GAUGE_READY:
		break;
	default:
		if (!dash_holds_route(dash))
			atomic_set(&dash->irq_state, DASH_IRQ_MASKED);
		break;
	}
	if (put_user(frame, buf)) {
		ret = -EFAULT;
		goto out;
	}
	dash->event = (struct dash_event){ .file = file, .code = event };
	ret = sizeof(frame);
out:
	if (ret < 0 && dash_charge_prepared(dash))
		dash_resync_mcu(dash);
	mutex_unlock(&dash->lock);
	return ret;
}

static void dash_auto_fw_work(struct work_struct *work)
{
	struct oneplus_dash *dash = container_of(work, struct oneplus_dash,
						 auto_fw_work);
	const struct firmware *fw;
	bool need_fw = false;
	int ret;

	scoped_guard(mutex, &dash->lock) {
		if (dash->removed || dash->open_count)
			return;
		need_fw = !dash->flash_verified;
	}

	if (!need_fw) {
		dev_dbg(dash->misc.parent,
			"STM8S flash already verified; skipping firmware check\n");
	} else {
		ret = firmware_request_nowarn(&fw, "fastchg/18821/oplus_vooc_fw.bin",
					      dash->misc.parent);
		if (!ret) {
			const u8 *img = NULL;
			size_t sz = 0;

			if (fw->size >= DASH_FW_UPS_HDR_LEN + DASH_IMAGE_SIZE &&
			    !memcmp(fw->data, DASH_FW_UPS_MAGIC,
				    sizeof(DASH_FW_UPS_MAGIC) - 1)) {
				img = fw->data + DASH_FW_UPS_HDR_LEN;
				sz = DASH_IMAGE_SIZE;
			} else if (fw->size == DASH_IMAGE_SIZE) {
				img = fw->data;
				sz = fw->size;
			}

			if (img && !dash_validate_image(img, sz)) {
				u8 digest[SHA256_DIGEST_SIZE];

				sha256(img, sz, digest);
				scoped_guard(mutex, &dash->lock) {
					if (dash->removed || dash->open_count) {
						release_firmware(fw);
						return;
					}
					ret = dash_isp_update(dash, img, sz, digest);
					if (ret)
						dev_warn(dash->misc.parent,
							 "autonomous STM8S firmware update failed (%d)\n",
							 ret);
				}
			} else {
				dev_warn(dash->misc.parent,
					 "invalid STM8S firmware image (%zu bytes)\n",
					 fw->size);
			}
			release_firmware(fw);
		} else {
			dev_dbg(dash->misc.parent,
				"external STM8S firmware unavailable (%d); skipping ISP update\n",
				ret);
		}
	}

	scoped_guard(mutex, &dash->lock) {
		if (dash->removed || dash->open_count)
			return;
		dash->firmware_seen = true;
		WRITE_ONCE(dash->auto_enabled, true);
		ret = dash->running ? 0 : dash_start_application(dash);
		if (!ret)
			ret = dash_rearm_irq_locked(dash);
		if (ret && ret != -EBUSY) {
			WRITE_ONCE(dash->auto_enabled, false);
			dev_warn(dash->misc.parent,
				 "failed to start autonomous Dash MCU (%d)\n",
				 ret);
			return;
		}
		if (atomic_read(&dash->irq_state) == DASH_IRQ_PENDING)
			queue_work(system_highpri_wq, &dash->auto_event_work);
	}
}

static void dash_auto_start_fast_charge_locked(struct oneplus_dash *dash)
{
	int ret;

	ret = dash_prepare_gauge(dash, dash_auto_owner);
	if (ret == -EBUSY && dash->gauge_held &&
	    (!dash->gauge_file || dash->gauge_file == dash_auto_owner)) {
		dash->gauge_file = dash_auto_owner;
		ret = 0;
	}
	if (!ret)
		ret = dash_allow_fast_charge(dash, dash_auto_owner);
	if (ret) {
		if (dash->route == DASH_ROUTE_CHARGING) {
			dash_resync_mcu(dash);
		} else {
			dash_reject_fast_charge(dash, DASH_MCU_FAST_PRESENT);
			dash_release_gauge(dash, BQ27541_BUS_RETURN);
		}
	}
}

static void dash_auto_event_work(struct work_struct *work)
{
	struct oneplus_dash *dash = container_of(work, struct oneplus_dash,
						 auto_event_work);
	u8 frame = 0, event;
	int ret;

	guard(mutex)(&dash->lock);
	if (dash->removed || dash->open_count || !dash->auto_enabled)
		return;
	if (atomic_cmpxchg(&dash->irq_state, DASH_IRQ_PENDING,
			   DASH_IRQ_MASKED) != DASH_IRQ_PENDING)
		return;

	ret = dash_read_frame_locked(dash, &frame);
	if (ret) {
		dash_resync_mcu(dash);
		if (atomic_read(&dash->irq_state) != DASH_IRQ_ARMED)
			dash_rearm_irq_locked(dash);
		return;
	}

	event = dash->route == DASH_ROUTE_VERSION ? DASH_DAEMON_ADAPTER_ID : frame;
	dash->event = (struct dash_event){ .file = dash_auto_owner, .code = event };

	switch (event) {
	case DASH_MCU_ADAPTER_VERSION:
		dash_request_adapter_id(dash, dash_auto_owner);
		break;
	case DASH_DAEMON_ADAPTER_ID:
		if (frame == 0x0f || frame == 0x1f ||
		    frame == 0x3f || frame == 0x7f) {
			dash_resync_mcu(dash);
		} else {
			dash->event.code = DASH_MCU_FAST_PRESENT;
			dash_auto_start_fast_charge_locked(dash);
		}
		break;
	case DASH_MCU_FAST_PRESENT:
		dash_auto_start_fast_charge_locked(dash);
		break;
	case DASH_MCU_GAUGE_READY:
		dash_gauge_grant(dash);
		break;
	case DASH_MCU_FAST_ABSENT:
		if (dash->route != DASH_ROUTE_CHARGING)
			dash_release_gauge(dash, BQ27541_BUS_RETURN);
		dash_reject_fast_charge(dash, DASH_MCU_FAST_ABSENT);
		break;
	case DASH_MCU_ADAPTER_UPDATE:
		dash_reject_fast_charge(dash, DASH_MCU_ADAPTER_UPDATE);
		dash_release_gauge(dash, BQ27541_BUS_RETURN);
		break;
	case DASH_MCU_FULL:
	case DASH_MCU_BAD_CONNECTED:
	case DASH_MCU_TEMP_OVER:
	case DASH_MCU_BTB_TEMP_OVER:
	default:
		dash_resync_mcu(dash);
		break;
	}

	if (atomic_read(&dash->irq_state) != DASH_IRQ_ARMED)
		dash_rearm_irq_locked(dash);
}

static ssize_t dash_fw_update_read(struct file *file, char __user *buf,
				   size_t count, loff_t *ppos)
{
	char tmp[16];
	int len;

	len = scnprintf(tmp, sizeof(tmp), "%d\n",
			READ_ONCE(dash_fw_update_flag));
	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t dash_fw_update_write(struct file *file, const char __user *buf,
				    size_t count, loff_t *ppos)
{
	int val, ret;

	ret = kstrtoint_from_user(buf, count, 10, &val);
	if (ret)
		return ret;

	scoped_guard(mutex, &dash_active_lock) {
		WRITE_ONCE(dash_fw_update_flag, val);
		if (val && dash_active)
			schedule_work(&dash_active->auto_fw_work);
	}

	return count;
}

static const struct proc_ops dash_fw_update_proc_ops = {
	.proc_read = dash_fw_update_read,
	.proc_write = dash_fw_update_write,
	.proc_lseek = noop_llseek,
};

static const struct file_operations dash_fops = {
	.owner = THIS_MODULE,
	.open = dash_open,
	.release = dash_release,
	.read = dash_read,
	.write = dash_write,
	.unlocked_ioctl = dash_ioctl,
	.compat_ioctl = dash_ioctl,
};

static int dash_warp_present(struct seq_file *seq, void *unused)
{
	/* dashd uses the existence of this file to select the MCL image. */
	return 0;
}

static void dash_unregister_wakeup_source(void *data)
{
	wakeup_source_unregister(data);
}

static int dash_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct oneplus_dash *dash;
	enum iio_chan_type type;
	int ret, restore_ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_I2C_BLOCK))
		return -EOPNOTSUPP;

	dash = kzalloc_obj(*dash);
	if (!dash)
		return -ENOMEM;
	dash->client = client;
	kref_init(&dash->ref);
	mutex_init(&dash->lock);
	init_waitqueue_head(&dash->wait);
	INIT_DELAYED_WORK(&dash->gauge_watchdog, dash_gauge_watchdog);
	INIT_DELAYED_WORK(&dash->route_work, dash_route_work);
	INIT_WORK(&dash->auto_fw_work, dash_auto_fw_work);
	INIT_WORK(&dash->auto_event_work, dash_auto_event_work);
	atomic_set(&dash->irq_state, DASH_IRQ_MASKED);

	ret = devm_add_action_or_reset(dev, dash_put, dash);
	if (ret)
		return ret;

	if (device_property_present(dev, "oneplus,fuel-gauge")) {
		dash->gauge = devm_power_supply_get_by_reference(dev,
								 "oneplus,fuel-gauge");
		if (IS_ERR(dash->gauge))
			return dev_err_probe(dev, PTR_ERR(dash->gauge), "fuel gauge\n");
		if (!dash->gauge)
			return -EPROBE_DEFER;
		ret = bq27xxx_dash_device_type(dash->gauge);
		if (ret < 0)
			return dev_err_probe(dev, ret, "unsupported fuel gauge\n");
		dash->gauge_type = ret;
		if (!device_link_add(dev, dash->gauge->dev.parent,
				     DL_FLAG_AUTOREMOVE_CONSUMER))
			return -EINVAL;
		if (IS_ENABLED(CONFIG_PM_SLEEP)) {
			dash->gauge_ws = wakeup_source_register(dev, "dash-gauge");
			if (!dash->gauge_ws)
				return -ENOMEM;
			ret = devm_add_action_or_reset(dev, dash_unregister_wakeup_source,
						       dash->gauge_ws);
			if (ret)
				return ret;
		}
	}
	if (device_property_present(dev, "oneplus,smb5-input")) {
		if (!dash->gauge)
			return -EINVAL;
		dash->input_supply =
			devm_power_supply_get_by_reference(dev, "oneplus,smb5-input");
		if (IS_ERR(dash->input_supply))
			return dev_err_probe(dev, PTR_ERR(dash->input_supply), "SMB5 input\n");
		if (!dash->input_supply)
			return -EPROBE_DEFER;
		if (!device_link_add(dev, dash->input_supply->dev.parent,
				     DL_FLAG_AUTOREMOVE_CONSUMER))
			return -EINVAL;
	}
	if (device_property_present(dev, "io-channels")) {
		dash->connector_therm = devm_iio_channel_get(dev, "usb-connector");
		if (IS_ERR(dash->connector_therm))
			return dev_err_probe(dev, PTR_ERR(dash->connector_therm),
					     "USB thermistor\n");
		ret = iio_get_channel_type(dash->connector_therm, &type);
		if (ret || type != IIO_TEMP)
			return ret ?: -EINVAL;
	}

	dash->switches = devm_gpiod_get_array(dev, "usb-switch", GPIOD_OUT_LOW);
	if (IS_ERR(dash->switches))
		return dev_err_probe(dev, PTR_ERR(dash->switches), "USB switch GPIOs\n");
	if (dash->switches->ndescs != 2)
		return -EINVAL;

	dash->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(dash->reset))
		return dev_err_probe(dev, PTR_ERR(dash->reset), "MCU reset GPIO\n");
	dash->clock = devm_gpiod_get(dev, "clock", GPIOD_OUT_LOW);
	if (IS_ERR(dash->clock))
		return dev_err_probe(dev, PTR_ERR(dash->clock), "MCU clock GPIO\n");
	dash->data = devm_gpiod_get(dev, "data", GPIOD_IN);
	if (IS_ERR(dash->data))
		return dev_err_probe(dev, PTR_ERR(dash->data), "MCU data GPIO\n");

	if (device_property_match_string(dev, "pinctrl-names", "tx") >= 0) {
		dash->pins = devm_pinctrl_get(dev);
		if (IS_ERR(dash->pins))
			return dev_err_probe(dev, PTR_ERR(dash->pins), "MCU pinctrl\n");
		dash->rx_pins = pinctrl_lookup_state(dash->pins, PINCTRL_STATE_DEFAULT);
		if (IS_ERR(dash->rx_pins))
			return dev_err_probe(dev, PTR_ERR(dash->rx_pins), "MCU input pins\n");
		dash->tx_pins = pinctrl_lookup_state(dash->pins, "tx");
		if (IS_ERR(dash->tx_pins))
			return dev_err_probe(dev, PTR_ERR(dash->tx_pins), "MCU output pins\n");
	}

	dash->irq = gpiod_to_irq(dash->data);
	if (dash->irq < 0)
		return dev_err_probe(dev, dash->irq, "MCU IRQ mapping\n");
	ret = devm_request_irq(dev, dash->irq, dash_irq,
			       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN, "dash-mcu",
			       dash);
	if (ret)
		return dev_err_probe(dev, ret, "MCU interrupt\n");

	ret = dash_reset(dash, false);
	if (ret)
		return dev_err_probe(dev, ret, "MCU bootloader reset\n");
	ret = dash_verify_flash(client, dash->flash_digest);
	if (ret == -EKEYREJECTED) {
		dash->flash_digest_valid = true;
		dev_warn(dev, "MCU firmware digest mismatch; deferring update to userspace\n");
	} else if (ret) {
		dev_warn(dev, "MCU flash verification failed (%pe); continuing registration\n",
			 ERR_PTR(ret));
	} else {
		dash->flash_digest_valid = true;
		dash->flash_verified = true;
	}
	restore_ret = dash_reset(dash, true);
	if (restore_ret)
		return dev_err_probe(dev, restore_ret, "MCU application start\n");

	if (dash->input_supply && dash->tx_pins) {
		dash->input_nb.notifier_call = dash_input_changed;
		ret = power_supply_reg_notifier(&dash->input_nb);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, dash_unregister_input_notifier,
					       &dash->input_nb);
		if (ret)
			return ret;
	}

	dash->warp_node = proc_create_single("warp_chg_exit", 0444, NULL,
					     dash_warp_present);
	if (!dash->warp_node)
		return -ENOMEM;

	dash->misc.minor = MISC_DYNAMIC_MINOR;
	dash->misc.name = "dash";
	dash->misc.parent = dev;
	dash->misc.fops = &dash_fops;
	ret = misc_register(&dash->misc);
	if (ret) {
		proc_remove(dash->warp_node);
		return ret;
	}

	i2c_set_clientdata(client, dash);
	scoped_guard(mutex, &dash_active_lock) {
		dash_active = dash;
		if (dash_fw_update_flag)
			schedule_work(&dash->auto_fw_work);
	}
	return 0;
}

static void dash_stop(struct oneplus_dash *dash)
{
	scoped_guard(mutex, &dash_active_lock) {
		if (dash_active == dash)
			dash_active = NULL;
	}
	scoped_guard(mutex, &dash->lock) {
		WRITE_ONCE(dash->removed, true);
		WRITE_ONCE(dash->auto_enabled, false);
		dash_set_state(false, false);
		dash->event = (struct dash_event){};
		if (dash_holds_route(dash) && dash_restore_route(dash, false))
			dev_err(dash->misc.parent, "failed to restore normal USB route\n");
		dash_release_gauge(dash, BQ27541_BUS_RETURN);
		dash_mask_irq(dash);
	}
	cancel_work_sync(&dash->auto_fw_work);
	cancel_work_sync(&dash->auto_event_work);
	cancel_delayed_work_sync(&dash->route_work);
	cancel_delayed_work_sync(&dash->gauge_watchdog);
	wake_up_interruptible(&dash->wait);
}

static void dash_remove(struct i2c_client *client)
{
	struct oneplus_dash *dash = i2c_get_clientdata(client);

	misc_deregister(&dash->misc);
	proc_remove(dash->warp_node);
	dash_stop(dash);
}

static void dash_shutdown(struct i2c_client *client)
{
	dash_stop(i2c_get_clientdata(client));
}

static const struct of_device_id dash_match[] = {
	{ .compatible = "oneplus,guacamole-dash" },
	{ .compatible = "" },
};
MODULE_DEVICE_TABLE(of, dash_match);

static struct i2c_driver dash_driver = {
	.driver = {
		.name = "oneplus-dash",
		.of_match_table = dash_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = dash_probe,
	.remove = dash_remove,
	.shutdown = dash_shutdown,
};

static int __init dash_module_init(void)
{
	int ret;

	if (IS_ENABLED(CONFIG_PROC_FS)) {
		dash_fw_update_entry = proc_create("fastchg_fw_update", 0664,
						   NULL, &dash_fw_update_proc_ops);
		if (!dash_fw_update_entry)
			return -ENOMEM;
	}

	ret = i2c_add_driver(&dash_driver);
	if (ret) {
		proc_remove(dash_fw_update_entry);
		dash_fw_update_entry = NULL;
		return ret;
	}

	return 0;
}

static void __exit dash_module_exit(void)
{
	i2c_del_driver(&dash_driver);
	proc_remove(dash_fw_update_entry);
	dash_fw_update_entry = NULL;
}

module_init(dash_module_init);
module_exit(dash_module_exit);

MODULE_DESCRIPTION("OnePlus Guacamole Dash MCU transport");
MODULE_LICENSE("GPL");
