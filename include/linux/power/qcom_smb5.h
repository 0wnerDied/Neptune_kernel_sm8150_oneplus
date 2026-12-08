/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_POWER_QCOM_SMB5_H
#define _LINUX_POWER_QCOM_SMB5_H

struct device;
struct power_supply;

int qcom_smb5_hold_dash_input(struct power_supply *psy, struct device *owner);
int qcom_smb5_check_dash_input(struct power_supply *psy, struct device *owner);
void qcom_smb5_release_dash_input(struct power_supply *psy, struct device *owner);

#endif
