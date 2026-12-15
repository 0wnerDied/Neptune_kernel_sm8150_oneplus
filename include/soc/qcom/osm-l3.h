/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_QCOM_OSM_L3_H
#define _SOC_QCOM_OSM_L3_H

struct device;

int qcom_osm_l3_get_freqs(struct device *dev, unsigned long **freqs);

#endif
