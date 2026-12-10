/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef ONEPLUS_PROJECT_INFO_H
#define ONEPLUS_PROJECT_INFO_H

#include <linux/types.h>

enum oneplus_rf_field {
	ONEPLUS_RF_FACTORY_MODE,
	ONEPLUS_RF_CABLE_STATE,
};

int oneplus_project_set_rf(enum oneplus_rf_field field, bool enabled);

#endif
