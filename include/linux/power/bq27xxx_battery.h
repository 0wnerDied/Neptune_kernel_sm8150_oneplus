/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __LINUX_BQ27X00_BATTERY_H__
#define __LINUX_BQ27X00_BATTERY_H__

#include <linux/power_supply.h>

enum bq27xxx_chip {
	BQ27000 = 1, /* bq27000, bq27200 */
	BQ27010, /* bq27010, bq27210 */
	BQ2750X, /* bq27500 deprecated alias */
	BQ2751X, /* bq27510, bq27520 deprecated alias */
	BQ2752X,
	BQ27500, /* bq27500/1 */
	BQ27510G1, /* bq27510G1 */
	BQ27510G2, /* bq27510G2 */
	BQ27510G3, /* bq27510G3 */
	BQ27520G1, /* bq27520G1 */
	BQ27520G2, /* bq27520G2 */
	BQ27520G3, /* bq27520G3 */
	BQ27520G4, /* bq27520G4 */
	BQ27521, /* bq27521 */
	BQ27530, /* bq27530, bq27531 */
	BQ27531,
	BQ27541, /* bq27541, bq27542, bq27546, bq27742 */
	BQ27542,
	BQ27546,
	BQ27742,
	BQ27545, /* bq27545 */
	BQ27411,
	BQ27421, /* bq27421, bq27441, bq27621 */
	BQ27425,
	BQ27426,
	BQ27441,
	BQ27621,
	BQ27Z561,
	BQ28Z610,
	BQ34Z100,
	BQ78Z100,
};

struct bq27xxx_device_info;
struct bq27541_bus_lease;
struct bq27xxx_access_methods {
	int (*read)(struct bq27xxx_device_info *di, u8 reg, bool single);
	int (*write)(struct bq27xxx_device_info *di, u8 reg, int value, bool single);
	int (*read_bulk)(struct bq27xxx_device_info *di, u8 reg, u8 *data, int len);
	int (*write_bulk)(struct bq27xxx_device_info *di, u8 reg, u8 *data, int len);
};

struct bq27xxx_reg_cache {
	int capacity;
	int flags;
};

struct bq27xxx_live_cache {
	u64 flags_ts_ns;
	u64 volt_ts_ns;
	u64 curr_status_ts_ns;
	u64 temp_ts_ns;
	int flags;
	int volt_uv;
	int curr_ua;
	int status;
	int temp_decic;
	bool flags_valid;
	bool volt_valid;
	bool curr_status_valid;
	bool temp_valid;
};

struct bq27xxx_device_info {
	struct device *dev;
	enum bq27xxx_chip chip;
	u32 opts;
	const char *name;
	struct bq27xxx_dm_reg *dm_regs;
	u32 unseal_key;
	struct bq27xxx_access_methods bus;
	struct bq27xxx_reg_cache cache;
	struct bq27xxx_live_cache live;
	int charge_design_full;
	int voltage_min_design;
	int voltage_max_design;
	bool removed;
	bool oneplus_dual_gauge;
	bool suspended;
	unsigned long last_update;
	union power_supply_propval last_status;
	struct delayed_work work;
	struct power_supply *bat;
	struct list_head list;
	struct mutex lock;
	struct bq27541_bus_lease *bus_lease;
	u8 *regs;
};

void bq27xxx_battery_update(struct bq27xxx_device_info *di);
int bq27xxx_battery_setup(struct bq27xxx_device_info *di);
void bq27xxx_battery_teardown(struct bq27xxx_device_info *di);
int bq27xxx_dash_device_type(struct power_supply *psy);
int bq27541_read_remaining_charge(struct power_supply *psy,
				  union power_supply_propval *val);
int bq27541_read_live_current(struct power_supply *psy,
			      union power_supply_propval *val);

struct bq27541_charge_sample {
	int temperature_decic;
	int voltage_uv;
};

int bq27541_read_charge_sample(struct power_supply *psy,
			       struct bq27541_charge_sample *sample);

enum bq27541_bus_release {
	BQ27541_BUS_RETURN,
	BQ27541_BUS_KEEP_CACHED,
};

int bq27541_hold_bus(struct power_supply *psy, struct device *owner);
int bq27541_refresh_bus(struct power_supply *psy, struct device *owner);
void bq27541_release_bus(struct power_supply *psy, struct device *owner,
			 enum bq27541_bus_release release);
extern const struct dev_pm_ops bq27xxx_battery_battery_pm_ops;

#endif
