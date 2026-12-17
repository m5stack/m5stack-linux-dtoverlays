/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef _BMM350_H_
#define _BMM350_H_

struct device;
struct regmap;

extern const struct regmap_config bmm350_regmap_config;
extern const struct dev_pm_ops bmm350_pm_ops;

int bmm350_probe(struct device *dev, struct regmap *regmap, int irq,
		 const char *name);
void bmm350_remove(struct device *dev);

#endif /* _BMM350_H_ */
