/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * I2C transport for the Bosch BMM350 magnetometer.
 *
 * Every BMM350 I2C register read returns two dummy bytes before the data,
 * so a custom regmap bus strips them instead of regmap-i2c.
 */

#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "bmm350.h"

#define BMM350_I2C_DUMMY_BYTES	2
#define BMM350_I2C_MAX_READ	32

static int bmm350_i2c_write(void *context, const void *data, size_t count)
{
	struct i2c_client *client = context;
	int ret;

	ret = i2c_master_send(client, data, count);
	if (ret < 0)
		return ret;
	return ret == count ? 0 : -EIO;
}

static int bmm350_i2c_read(void *context, const void *reg, size_t reg_size,
			   void *val, size_t val_size)
{
	struct i2c_client *client = context;
	u8 buf[BMM350_I2C_MAX_READ + BMM350_I2C_DUMMY_BYTES];
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = reg_size,
			.buf = (u8 *)reg,
		}, {
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = val_size + BMM350_I2C_DUMMY_BYTES,
			.buf = buf,
		},
	};
	int ret;

	if (val_size > BMM350_I2C_MAX_READ)
		return -EINVAL;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	memcpy(val, buf + BMM350_I2C_DUMMY_BYTES, val_size);
	return 0;
}

static const struct regmap_bus bmm350_i2c_regmap_bus = {
	.write = bmm350_i2c_write,
	.read = bmm350_i2c_read,
	.max_raw_read = BMM350_I2C_MAX_READ,
};

static int bmm350_i2c_probe(struct i2c_client *client)
{
	const struct i2c_device_id *id = i2c_client_get_device_id(client);
	struct regmap *regmap;
	const char *name = NULL;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	regmap = devm_regmap_init(&client->dev, &bmm350_i2c_regmap_bus,
				  client, &bmm350_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(&client->dev, PTR_ERR(regmap),
				     "Failed to initialize i2c regmap\n");

	if (id)
		name = id->name;

	return bmm350_probe(&client->dev, regmap, client->irq, name);
}

static void bmm350_i2c_remove(struct i2c_client *client)
{
	bmm350_remove(&client->dev);
}

static const struct i2c_device_id bmm350_i2c_id[] = {
	{ "bmm350" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bmm350_i2c_id);

static const struct of_device_id bmm350_of_match[] = {
	{ .compatible = "bosch,bmm350" },
	{ }
};
MODULE_DEVICE_TABLE(of, bmm350_of_match);

static struct i2c_driver bmm350_i2c_driver = {
	.driver = {
		.name = "bmm350_i2c",
		.of_match_table = bmm350_of_match,
		.pm = pm_ptr(&bmm350_pm_ops),
	},
	.probe = bmm350_i2c_probe,
	.remove = bmm350_i2c_remove,
	.id_table = bmm350_i2c_id,
};
module_i2c_driver(bmm350_i2c_driver);

MODULE_AUTHOR("M5Stack");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Bosch BMM350 I2C magnetometer driver");
MODULE_IMPORT_NS("IIO_BMM350");
