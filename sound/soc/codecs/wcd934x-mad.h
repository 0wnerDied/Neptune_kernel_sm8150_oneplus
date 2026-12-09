/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __WCD934X_MAD_H__
#define __WCD934X_MAD_H__

struct device;
struct regmap;
struct snd_card;
struct wcd934x_mad;

struct wcd934x_mad *wcd934x_mad_new(struct snd_card *card);
int wcd934x_mad_enable(struct wcd934x_mad *mad, struct device *dev,
		       struct regmap *map);
int wcd934x_mad_disable(struct regmap *map);

#endif
