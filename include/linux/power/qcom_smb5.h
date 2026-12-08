/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_POWER_QCOM_SMB5_H
#define _LINUX_POWER_QCOM_SMB5_H

struct device;
struct power_supply;
union power_supply_propval;

int qcom_smb5_read_live_battery_current(struct power_supply *psy,
					union power_supply_propval *val);

enum qcom_smb5_dash_input_release {
	QCOM_SMB5_DASH_RESTORE_LIMIT,
	QCOM_SMB5_DASH_KEEP_LIMIT,
};

int qcom_smb5_hold_dash_input(struct power_supply *psy, struct device *owner);
int qcom_smb5_check_dash_input(struct power_supply *psy, struct device *owner);
int qcom_smb5_start_dash_charge(struct power_supply *psy, struct device *owner);
void qcom_smb5_dash_charge_sampled(struct power_supply *psy, struct device *owner);
int qcom_smb5_release_dash_input(struct power_supply *psy, struct device *owner,
			       enum qcom_smb5_dash_input_release release);

#endif
