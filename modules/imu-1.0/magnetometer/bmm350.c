/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * Bosch BMM350 three-axis magnetic field sensor driver
 *
 * Structure follows drivers/iio/magnetometer/bmc150_magn.c.
 * Register map, OTP layout and compensation formulas are ported from
 * Bosch Sensortec BMM350_SensorAPI v1.10.0 (BSD-3-Clause):
 *   https://github.com/boschsensortec/BMM350_SensorAPI
 *
 * The compensated field is exported as IIO raw in nT (scale 1e-5 gauss),
 * the temperature as processed milli-degree Celsius.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#include "bmm350.h"

#define BMM350_REG_CHIP_ID		0x00
#define BMM350_CHIP_ID_VAL		0x33
#define BMM350_REG_ERR			0x02
#define BMM350_REG_PAD_CTRL		0x03
#define BMM350_REG_PMU_CMD_AGGR_SET	0x04
#define BMM350_AGGR_ODR_MSK		GENMASK(3, 0)
#define BMM350_AGGR_AVG_MSK		GENMASK(5, 4)
#define BMM350_REG_PMU_CMD_AXIS_EN	0x05
#define BMM350_AXIS_EN_XYZ		0x07
#define BMM350_REG_PMU_CMD		0x06
#define BMM350_REG_PMU_CMD_STATUS_0	0x07
#define BMM350_PMU_STATUS_VALUE_MSK	GENMASK(7, 5)
#define BMM350_PMU_STATUS_NORMAL	BIT(3)
#define BMM350_REG_I2C_WDT_SET		0x0A
#define BMM350_REG_INT_CTRL		0x2E
#define BMM350_INT_CTRL_MODE_LATCHED	BIT(0)
#define BMM350_INT_CTRL_POL_HIGH	BIT(1)
#define BMM350_INT_CTRL_PUSH_PULL	BIT(2)
#define BMM350_INT_CTRL_OUTPUT_EN	BIT(3)
#define BMM350_INT_CTRL_DRDY_EN		BIT(7)
#define BMM350_REG_INT_CTRL_IBI		0x2F
#define BMM350_REG_INT_STATUS		0x30
#define BMM350_INT_STATUS_DRDY		BIT(2)
#define BMM350_REG_MAG_X_XLSB		0x31
#define BMM350_REG_TEMP_MSB		0x3C
#define BMM350_REG_SENSORTIME_MSB	0x3F
#define BMM350_REG_OTP_CMD		0x50
#define BMM350_REG_OTP_DATA_MSB		0x52
#define BMM350_REG_OTP_DATA_LSB		0x53
#define BMM350_REG_OTP_STATUS		0x55
#define BMM350_REG_TMR_SELFTEST_USER	0x60
#define BMM350_REG_CTRL_USER		0x61
#define BMM350_REG_CMD			0x7E
#define BMM350_MAX_REG			BMM350_REG_CMD

#define BMM350_PMU_CMD_SUS		0x00
#define BMM350_PMU_CMD_NM		0x01
#define BMM350_PMU_CMD_UPD_OAE		0x02
#define BMM350_PMU_CMD_FGR		0x05
#define BMM350_PMU_CMD_BR		0x07

#define BMM350_CMD_SOFTRESET		0xB6

#define BMM350_OTP_CMD_DIR_READ		0x20
#define BMM350_OTP_CMD_PWR_OFF		0x80
#define BMM350_OTP_WORD_ADDR_MSK	GENMASK(4, 0)
#define BMM350_OTP_STATUS_ERR_MSK	GENMASK(7, 5)
#define BMM350_OTP_STATUS_CMD_DONE	BIT(0)
#define BMM350_OTP_WORDS		32

/* OTP word indices */
#define BMM350_OTP_TEMP_OFF_SENS	0x0D
#define BMM350_OTP_MAG_OFFSET_X		0x0E
#define BMM350_OTP_MAG_OFFSET_Y		0x0F
#define BMM350_OTP_MAG_OFFSET_Z		0x10
#define BMM350_OTP_MAG_SENS_X		0x10
#define BMM350_OTP_MAG_SENS_Y		0x11
#define BMM350_OTP_MAG_SENS_Z		0x11
#define BMM350_OTP_MAG_TCO_X		0x12
#define BMM350_OTP_MAG_TCO_Y		0x13
#define BMM350_OTP_MAG_TCO_Z		0x14
#define BMM350_OTP_CROSS_XY_YX		0x15
#define BMM350_OTP_CROSS_ZX_ZY		0x16
#define BMM350_OTP_DUT_T0		0x18

/* Delays from the SensorAPI, in microseconds */
#define BMM350_START_UP_US		3000
#define BMM350_SOFT_RESET_US		24000
#define BMM350_GOTO_SUSPEND_US		6000
#define BMM350_SUSPEND_TO_NORMAL_US	38000
#define BMM350_UPD_OAE_US		1000
#define BMM350_BR_US			14000
#define BMM350_FGR_US			18000

#define BMM350_AUTO_SUSPEND_DELAY_MS	2000

/*
 * LSB conversion factors from update_default_coefiecents():
 * XY: 7.069979 nT/LSB, Z: 7.174964 nT/LSB, T: 0.000981282 degC/LSB.
 * Expressed here as pico-tesla and micro-degC per 1000 LSB.
 */
#define BMM350_XY_PT_PER_KLSB		7069979LL
#define BMM350_Z_PT_PER_KLSB		7174964LL
#define BMM350_T_UC_PER_KLSB		981282LL
#define BMM350_T_OFFSET_UC		25490000LL

enum bmm350_axis {
	AXIS_X,
	AXIS_Y,
	AXIS_Z,
	AXIS_XYZ_MAX,
};

struct bmm350_comp {
	/* All coefficients are kept as the raw signed OTP integer. */
	s32 off[3];		/* uT */
	s32 sens[3];		/* 1/256 */
	s32 tco[3];		/* 1/32 uT/degC */
	s32 tcs[3];		/* 1/16384 per degC */
	s32 t_off;		/* 1/5 degC */
	s32 t_sens;		/* 1/512 */
	s64 t0_uc;		/* micro degC */
	s32 cross_xy, cross_yx, cross_zx, cross_zy;	/* 1/800 */
};

struct bmm350_data {
	struct device *dev;
	struct regmap *regmap;
	struct regulator_bulk_data regulators[2];
	struct iio_mount_matrix orientation;
	/* Protect device state and the scan buffer. */
	struct mutex mutex;
	struct bmm350_comp comp;
	u8 odr_idx;
	u8 avg_idx;
	int irq;
	struct iio_trigger *dready_trig;
	bool dready_trigger_on;
	/* Ensure timestamp is naturally aligned */
	struct {
		s32 chans[3];
		aligned_s64 timestamp;
	} scan;
};

/* ODR register value = index + 2 */
static const int bmm350_samp_freq_table[][2] = {
	{ 400, 0 }, { 200, 0 }, { 100, 0 }, { 50, 0 }, { 25, 0 },
	{ 12, 500000 }, { 6, 250000 }, { 3, 125000 }, { 1, 562500 },
};
#define BMM350_ODR_REG(idx)		((idx) + 2)
#define BMM350_ODR_DEFAULT_IDX		2	/* 100 Hz */

/* AVG register value = index */
static const int bmm350_avg_table[] = { 1, 2, 4, 8 };
#define BMM350_AVG_DEFAULT_IDX		1	/* 2 samples */

/* Highest averaging allowed for an ODR index (SensorAPI limits). */
static unsigned int bmm350_max_avg_idx(unsigned int odr_idx)
{
	switch (odr_idx) {
	case 0:		/* 400 Hz */
		return 0;
	case 1:		/* 200 Hz */
		return 1;
	case 2:		/* 100 Hz */
		return 2;
	default:
		return 3;
	}
}

static bool bmm350_is_volatile_reg(struct device *dev, unsigned int reg)
{
	return true;
}

const struct regmap_config bmm350_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = BMM350_MAX_REG,
	.volatile_reg = bmm350_is_volatile_reg,
	.cache_type = REGCACHE_NONE,
};
EXPORT_SYMBOL_NS(bmm350_regmap_config, "IIO_BMM350");

static s32 bmm350_sign(u32 val, unsigned int bits)
{
	return sign_extend32(val, bits - 1);
}

static int bmm350_pmu_cmd(struct bmm350_data *data, u8 cmd,
			  unsigned int delay_us)
{
	int ret;

	ret = regmap_write(data->regmap, BMM350_REG_PMU_CMD, cmd);
	if (ret)
		return ret;
	if (delay_us)
		fsleep(delay_us);
	return 0;
}

static int bmm350_read_otp_word(struct bmm350_data *data, u8 idx, u16 *word)
{
	unsigned int status, msb, lsb;
	int ret, tries;

	ret = regmap_write(data->regmap, BMM350_REG_OTP_CMD,
			   BMM350_OTP_CMD_DIR_READ |
			   FIELD_PREP(BMM350_OTP_WORD_ADDR_MSK, idx));
	if (ret)
		return ret;

	for (tries = 0; tries < 50; tries++) {
		usleep_range(300, 400);
		ret = regmap_read(data->regmap, BMM350_REG_OTP_STATUS, &status);
		if (ret)
			return ret;
		if (status & BMM350_OTP_STATUS_ERR_MSK) {
			dev_err(data->dev, "OTP word %u error, status 0x%02x\n",
				idx, status);
			return -EIO;
		}
		if (status & BMM350_OTP_STATUS_CMD_DONE)
			break;
	}
	if (tries == 50)
		return -ETIMEDOUT;

	ret = regmap_read(data->regmap, BMM350_REG_OTP_DATA_MSB, &msb);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, BMM350_REG_OTP_DATA_LSB, &lsb);
	if (ret)
		return ret;

	*word = (msb << 8) | lsb;
	return 0;
}

static void bmm350_parse_otp(struct bmm350_data *data, const u16 *otp)
{
	struct bmm350_comp *c = &data->comp;
	u32 off_x, off_y, off_z;

	off_x = otp[BMM350_OTP_MAG_OFFSET_X] & 0x0FFF;
	off_y = ((otp[BMM350_OTP_MAG_OFFSET_X] & 0xF000) >> 4) +
		(otp[BMM350_OTP_MAG_OFFSET_Y] & 0x00FF);
	off_z = (otp[BMM350_OTP_MAG_OFFSET_Y] & 0x0F00) +
		(otp[BMM350_OTP_MAG_OFFSET_Z] & 0x00FF);
	c->off[AXIS_X] = bmm350_sign(off_x, 12);
	c->off[AXIS_Y] = bmm350_sign(off_y, 12);
	c->off[AXIS_Z] = bmm350_sign(off_z, 12);

	c->t_off = bmm350_sign(otp[BMM350_OTP_TEMP_OFF_SENS] & 0xFF, 8);
	c->t_sens = bmm350_sign(otp[BMM350_OTP_TEMP_OFF_SENS] >> 8, 8);

	c->sens[AXIS_X] = bmm350_sign(otp[BMM350_OTP_MAG_SENS_X] >> 8, 8);
	c->sens[AXIS_Y] = bmm350_sign(otp[BMM350_OTP_MAG_SENS_Y] & 0xFF, 8);
	c->sens[AXIS_Z] = bmm350_sign(otp[BMM350_OTP_MAG_SENS_Z] >> 8, 8);

	c->tco[AXIS_X] = bmm350_sign(otp[BMM350_OTP_MAG_TCO_X] & 0xFF, 8);
	c->tco[AXIS_Y] = bmm350_sign(otp[BMM350_OTP_MAG_TCO_Y] & 0xFF, 8);
	c->tco[AXIS_Z] = bmm350_sign(otp[BMM350_OTP_MAG_TCO_Z] & 0xFF, 8);

	c->tcs[AXIS_X] = bmm350_sign(otp[BMM350_OTP_MAG_TCO_X] >> 8, 8);
	c->tcs[AXIS_Y] = bmm350_sign(otp[BMM350_OTP_MAG_TCO_Y] >> 8, 8);
	c->tcs[AXIS_Z] = bmm350_sign(otp[BMM350_OTP_MAG_TCO_Z] >> 8, 8);

	/* t0 = s16 / 512 + 23 degC */
	c->t0_uc = div_s64((s64)bmm350_sign(otp[BMM350_OTP_DUT_T0], 16) *
			   1000000, 512) + 23000000;

	c->cross_xy = bmm350_sign(otp[BMM350_OTP_CROSS_XY_YX] & 0xFF, 8);
	c->cross_yx = bmm350_sign(otp[BMM350_OTP_CROSS_XY_YX] >> 8, 8);
	c->cross_zx = bmm350_sign(otp[BMM350_OTP_CROSS_ZX_ZY] & 0xFF, 8);
	c->cross_zy = bmm350_sign(otp[BMM350_OTP_CROSS_ZX_ZY] >> 8, 8);
}

/*
 * Integer port of bmm350_get_compensated_mag_xyz_temp_data().
 * Field is computed in pT, temperature in micro degC.
 */
static void bmm350_compensate(const struct bmm350_comp *c, const s32 *raw,
			      s32 *mag_nt, s32 *temp_mc)
{
	static const s64 k[3] = {
		BMM350_XY_PT_PER_KLSB, BMM350_XY_PT_PER_KLSB,
		BMM350_Z_PT_PER_KLSB,
	};
	const s64 tcs_den = 16384LL * 1000000;	/* 1/16384 per degC in uC */
	s64 v[3], t, dt, den, x, y, z;
	int i;

	t = div_s64((s64)raw[3] * BMM350_T_UC_PER_KLSB, 1000) -
	    BMM350_T_OFFSET_UC;
	/* t = (1 + t_sens / 512) * t + t_off / 5 */
	t += div_s64(t * c->t_sens, 512) + (s64)c->t_off * 200000;
	dt = t - c->t0_uc;

	for (i = 0; i < 3; i++) {
		v[i] = div_s64((s64)raw[i] * k[i], 1000);
		v[i] = div_s64(v[i] * (256 + c->sens[i]), 256);
		v[i] += (s64)c->off[i] * 1000000;
		/* tco / 32 uT per degC -> tco * dt_uC / 32 pT */
		v[i] += div_s64((s64)c->tco[i] * dt, 32);
		/* divide by 1 + tcs / 16384 * dt */
		den = tcs_den + (s64)c->tcs[i] * dt;
		if (den > 0) {
			u64 mag = mul_u64_u64_div_u64(abs(v[i]), tcs_den, den);

			v[i] = v[i] < 0 ? -(s64)mag : (s64)mag;
		}
	}

	/* Cross-axis terms are 1/800, use 800^2 as common denominator. */
	den = 640000 - (s64)c->cross_yx * c->cross_xy;
	x = div64_s64((v[0] * 800 - (s64)c->cross_xy * v[1]) * 800, den);
	y = div64_s64((v[1] * 800 - (s64)c->cross_yx * v[0]) * 800, den);
	z = v[2] + div64_s64(v[0] * ((s64)c->cross_yx * c->cross_zy -
				     (s64)c->cross_zx * 800) -
			     v[1] * ((s64)c->cross_zy * 800 -
				     (s64)c->cross_xy * c->cross_zx), den);

	if (mag_nt) {
		mag_nt[AXIS_X] = div_s64(x, 1000);
		mag_nt[AXIS_Y] = div_s64(y, 1000);
		mag_nt[AXIS_Z] = div_s64(z, 1000);
	}
	if (temp_mc)
		*temp_mc = div_s64(t, 1000);
}

static int bmm350_read_compensated(struct bmm350_data *data, s32 *mag_nt,
				   s32 *temp_mc)
{
	u8 buf[12];
	s32 raw[4];
	int ret, i;

	ret = regmap_bulk_read(data->regmap, BMM350_REG_MAG_X_XLSB, buf,
			       sizeof(buf));
	if (ret)
		return ret;

	for (i = 0; i < 4; i++)
		raw[i] = bmm350_sign(get_unaligned_le24(&buf[i * 3]), 24);

	bmm350_compensate(&data->comp, raw, mag_nt, temp_mc);
	return 0;
}

/* BR then FGR, both must be issued in suspend mode. */
static int bmm350_magnetic_reset(struct bmm350_data *data)
{
	unsigned int status;
	int ret;

	ret = bmm350_pmu_cmd(data, BMM350_PMU_CMD_BR, BMM350_BR_US);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, BMM350_REG_PMU_CMD_STATUS_0, &status);
	if (ret)
		return ret;
	if (FIELD_GET(BMM350_PMU_STATUS_VALUE_MSK, status) != BMM350_PMU_CMD_BR)
		dev_warn(data->dev, "bit reset not acknowledged (0x%02x)\n",
			 status);

	ret = bmm350_pmu_cmd(data, BMM350_PMU_CMD_FGR, BMM350_FGR_US);
	if (ret)
		return ret;
	ret = regmap_read(data->regmap, BMM350_REG_PMU_CMD_STATUS_0, &status);
	if (ret)
		return ret;
	if (FIELD_GET(BMM350_PMU_STATUS_VALUE_MSK, status) != BMM350_PMU_CMD_FGR)
		dev_warn(data->dev, "flux guide reset not acknowledged (0x%02x)\n",
			 status);
	return 0;
}

static int bmm350_set_odr_avg(struct bmm350_data *data, unsigned int odr_idx,
			      unsigned int avg_idx)
{
	int ret;

	avg_idx = min(avg_idx, bmm350_max_avg_idx(odr_idx));
	ret = regmap_write(data->regmap, BMM350_REG_PMU_CMD_AGGR_SET,
			   FIELD_PREP(BMM350_AGGR_ODR_MSK,
				      BMM350_ODR_REG(odr_idx)) |
			   FIELD_PREP(BMM350_AGGR_AVG_MSK, avg_idx));
	if (ret)
		return ret;
	ret = bmm350_pmu_cmd(data, BMM350_PMU_CMD_UPD_OAE, BMM350_UPD_OAE_US);
	if (ret)
		return ret;

	data->odr_idx = odr_idx;
	data->avg_idx = avg_idx;
	return 0;
}

static int bmm350_set_power_state(struct bmm350_data *data, bool on)
{
	int ret = 0;

	if (on)
		ret = pm_runtime_resume_and_get(data->dev);
	else
		pm_runtime_put_autosuspend(data->dev);
	if (ret < 0) {
		dev_err(data->dev, "failed to change power state to %d\n", on);
		return ret;
	}

	return 0;
}

static int bmm350_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct bmm350_data *data = iio_priv(indio_dev);
	s32 mag[3], temp;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		if (iio_buffer_enabled(indio_dev))
			return -EBUSY;
		mutex_lock(&data->mutex);

		ret = bmm350_set_power_state(data, true);
		if (ret < 0) {
			mutex_unlock(&data->mutex);
			return ret;
		}

		ret = bmm350_read_compensated(data, mag, &temp);
		if (ret < 0) {
			bmm350_set_power_state(data, false);
			mutex_unlock(&data->mutex);
			return ret;
		}

		ret = bmm350_set_power_state(data, false);
		mutex_unlock(&data->mutex);
		if (ret < 0)
			return ret;

		if (chan->type == IIO_TEMP)
			*val = temp;
		else
			*val = mag[chan->scan_index];
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* raw is nT, IIO unit is gauss: 1 nT = 1e-5 G */
		*val = 0;
		*val2 = 10000;
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = bmm350_samp_freq_table[data->odr_idx][0];
		*val2 = bmm350_samp_freq_table[data->odr_idx][1];
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_OVERSAMPLING_RATIO:
		*val = bmm350_avg_table[data->avg_idx];
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int bmm350_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct bmm350_data *data = iio_priv(indio_dev);
	unsigned int i;
	int ret = -EINVAL;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		for (i = 0; i < ARRAY_SIZE(bmm350_samp_freq_table); i++) {
			if (bmm350_samp_freq_table[i][0] == val &&
			    bmm350_samp_freq_table[i][1] == val2)
				break;
		}
		if (i == ARRAY_SIZE(bmm350_samp_freq_table))
			return -EINVAL;
		mutex_lock(&data->mutex);
		ret = bmm350_set_odr_avg(data, i, data->avg_idx);
		mutex_unlock(&data->mutex);
		return ret;
	case IIO_CHAN_INFO_OVERSAMPLING_RATIO:
		for (i = 0; i < ARRAY_SIZE(bmm350_avg_table); i++) {
			if (bmm350_avg_table[i] == val)
				break;
		}
		if (i == ARRAY_SIZE(bmm350_avg_table) ||
		    i > bmm350_max_avg_idx(data->odr_idx))
			return -EINVAL;
		mutex_lock(&data->mutex);
		ret = bmm350_set_odr_avg(data, data->odr_idx, i);
		mutex_unlock(&data->mutex);
		return ret;
	default:
		return -EINVAL;
	}
}

static int bmm350_read_avail(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     const int **vals, int *type, int *length,
			     long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = (const int *)bmm350_samp_freq_table;
		*type = IIO_VAL_INT_PLUS_MICRO;
		*length = ARRAY_SIZE(bmm350_samp_freq_table) * 2;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_OVERSAMPLING_RATIO:
		*vals = bmm350_avg_table;
		*type = IIO_VAL_INT;
		*length = ARRAY_SIZE(bmm350_avg_table);
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static const struct iio_mount_matrix *
bmm350_get_mount_matrix(const struct iio_dev *indio_dev,
			const struct iio_chan_spec *chan)
{
	struct bmm350_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info bmm350_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, bmm350_get_mount_matrix),
	{ }
};

#define BMM350_CHANNEL(_axis) {						\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SAMP_FREQ) |	\
				    BIT(IIO_CHAN_INFO_SCALE) |		\
				    BIT(IIO_CHAN_INFO_OVERSAMPLING_RATIO), \
	.info_mask_shared_by_type_available =				\
				    BIT(IIO_CHAN_INFO_SAMP_FREQ) |	\
				    BIT(IIO_CHAN_INFO_OVERSAMPLING_RATIO), \
	.scan_index = AXIS_##_axis,					\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 32,						\
		.storagebits = 32,					\
		.endianness = IIO_CPU,					\
	},								\
	.ext_info = bmm350_ext_info,					\
}

static const struct iio_chan_spec bmm350_channels[] = {
	BMM350_CHANNEL(X),
	BMM350_CHANNEL(Y),
	BMM350_CHANNEL(Z),
	{
		.type = IIO_TEMP,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.scan_index = -1,
	},
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_info bmm350_info = {
	.read_raw = bmm350_read_raw,
	.write_raw = bmm350_write_raw,
	.read_avail = bmm350_read_avail,
};

static const unsigned long bmm350_scan_masks[] = {
	BIT(AXIS_X) | BIT(AXIS_Y) | BIT(AXIS_Z),
	0
};

static irqreturn_t bmm350_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct bmm350_data *data = iio_priv(indio_dev);
	int ret;

	mutex_lock(&data->mutex);
	ret = bmm350_read_compensated(data, data->scan.chans, NULL);
	if (ret < 0)
		goto err;

	iio_push_to_buffers_with_ts(indio_dev, &data->scan, sizeof(data->scan),
				    pf->timestamp);

err:
	mutex_unlock(&data->mutex);
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int bmm350_init(struct bmm350_data *data)
{
	u16 otp[BMM350_OTP_WORDS];
	unsigned int chip_id;
	int ret, i;

	ret = regulator_bulk_enable(ARRAY_SIZE(data->regulators),
				    data->regulators);
	if (ret < 0) {
		dev_err(data->dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}
	fsleep(BMM350_START_UP_US);

	ret = regmap_write(data->regmap, BMM350_REG_CMD, BMM350_CMD_SOFTRESET);
	if (ret < 0) {
		dev_err(data->dev, "Soft reset failed\n");
		goto err_regulator_disable;
	}
	fsleep(BMM350_SOFT_RESET_US);

	ret = regmap_read(data->regmap, BMM350_REG_CHIP_ID, &chip_id);
	if (ret < 0) {
		dev_err(data->dev, "Failed reading chip id\n");
		goto err_regulator_disable;
	}
	if (chip_id != BMM350_CHIP_ID_VAL) {
		dev_err(data->dev, "Invalid chip id 0x%x\n", chip_id);
		ret = -ENODEV;
		goto err_regulator_disable;
	}
	dev_dbg(data->dev, "Chip id %x\n", chip_id);

	for (i = 0; i < BMM350_OTP_WORDS; i++) {
		ret = bmm350_read_otp_word(data, i, &otp[i]);
		if (ret < 0) {
			dev_err(data->dev, "Failed reading OTP word %d\n", i);
			goto err_regulator_disable;
		}
	}
	bmm350_parse_otp(data, otp);

	ret = regmap_write(data->regmap, BMM350_REG_OTP_CMD,
			   BMM350_OTP_CMD_PWR_OFF);
	if (ret < 0)
		goto err_regulator_disable;

	ret = bmm350_magnetic_reset(data);
	if (ret < 0) {
		dev_err(data->dev, "Magnetic reset failed\n");
		goto err_poweroff;
	}

	ret = bmm350_set_odr_avg(data, BMM350_ODR_DEFAULT_IDX,
				 BMM350_AVG_DEFAULT_IDX);
	if (ret < 0)
		goto err_poweroff;

	ret = regmap_write(data->regmap, BMM350_REG_PMU_CMD_AXIS_EN,
			   BMM350_AXIS_EN_XYZ);
	if (ret < 0)
		goto err_poweroff;

	ret = bmm350_pmu_cmd(data, BMM350_PMU_CMD_NM,
			     BMM350_SUSPEND_TO_NORMAL_US);
	if (ret < 0) {
		dev_err(data->dev, "Failed to power on device\n");
		goto err_poweroff;
	}

	return 0;

err_poweroff:
	bmm350_pmu_cmd(data, BMM350_PMU_CMD_SUS, 0);
err_regulator_disable:
	regulator_bulk_disable(ARRAY_SIZE(data->regulators), data->regulators);
	return ret;
}

static int bmm350_reset_intr(struct bmm350_data *data)
{
	unsigned int tmp;

	/* Reading INT_STATUS clears the DRDY flag. */
	return regmap_read(data->regmap, BMM350_REG_INT_STATUS, &tmp);
}

static void bmm350_trig_reen(struct iio_trigger *trig)
{
	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct bmm350_data *data = iio_priv(indio_dev);
	int ret;

	if (!data->dready_trigger_on)
		return;

	mutex_lock(&data->mutex);
	ret = bmm350_reset_intr(data);
	mutex_unlock(&data->mutex);
	if (ret)
		dev_err(data->dev, "Failed to reset interrupt\n");
}

static int bmm350_data_rdy_trigger_set_state(struct iio_trigger *trig,
					     bool state)
{
	struct iio_dev *indio_dev = iio_trigger_get_drvdata(trig);
	struct bmm350_data *data = iio_priv(indio_dev);
	unsigned int val = 0;
	int ret = 0;

	mutex_lock(&data->mutex);
	if (state == data->dready_trigger_on)
		goto out;

	/* Pulsed, active high, push-pull, mapped to INT pin. */
	if (state)
		val = BMM350_INT_CTRL_DRDY_EN | BMM350_INT_CTRL_OUTPUT_EN |
		      BMM350_INT_CTRL_PUSH_PULL | BMM350_INT_CTRL_POL_HIGH;
	ret = regmap_write(data->regmap, BMM350_REG_INT_CTRL, val);
	if (ret < 0)
		goto out;

	data->dready_trigger_on = state;
	if (state)
		ret = bmm350_reset_intr(data);
out:
	mutex_unlock(&data->mutex);
	return ret;
}

static const struct iio_trigger_ops bmm350_trigger_ops = {
	.set_trigger_state = bmm350_data_rdy_trigger_set_state,
	.reenable = bmm350_trig_reen,
};

static int bmm350_buffer_preenable(struct iio_dev *indio_dev)
{
	return bmm350_set_power_state(iio_priv(indio_dev), true);
}

static int bmm350_buffer_postdisable(struct iio_dev *indio_dev)
{
	return bmm350_set_power_state(iio_priv(indio_dev), false);
}

static const struct iio_buffer_setup_ops bmm350_buffer_setup_ops = {
	.preenable = bmm350_buffer_preenable,
	.postdisable = bmm350_buffer_postdisable,
};

int bmm350_probe(struct device *dev, struct regmap *regmap, int irq,
		 const char *name)
{
	struct bmm350_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	dev_set_drvdata(dev, indio_dev);
	data->regmap = regmap;
	data->irq = irq;
	data->dev = dev;

	data->regulators[0].supply = "vdd";
	data->regulators[1].supply = "vddio";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(data->regulators),
				      data->regulators);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return ret;

	mutex_init(&data->mutex);

	ret = bmm350_init(data);
	if (ret < 0)
		return ret;

	indio_dev->channels = bmm350_channels;
	indio_dev->num_channels = ARRAY_SIZE(bmm350_channels);
	indio_dev->available_scan_masks = bmm350_scan_masks;
	indio_dev->name = name;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &bmm350_info;

	if (irq > 0) {
		data->dready_trig = devm_iio_trigger_alloc(dev, "%s-dev%d",
							   indio_dev->name,
							   iio_device_id(indio_dev));
		if (!data->dready_trig) {
			ret = -ENOMEM;
			goto err_poweroff;
		}

		data->dready_trig->ops = &bmm350_trigger_ops;
		iio_trigger_set_drvdata(data->dready_trig, indio_dev);
		ret = iio_trigger_register(data->dready_trig);
		if (ret) {
			dev_err(dev, "iio trigger register failed\n");
			goto err_poweroff;
		}

		ret = request_threaded_irq(irq, iio_trigger_generic_data_rdy_poll,
					   NULL,
					   IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					   "bmm350_event", data->dready_trig);
		if (ret < 0) {
			dev_err(dev, "request irq %d failed\n", irq);
			goto err_trigger_unregister;
		}
	}

	ret = iio_triggered_buffer_setup(indio_dev, iio_pollfunc_store_time,
					 bmm350_trigger_handler,
					 &bmm350_buffer_setup_ops);
	if (ret < 0) {
		dev_err(dev, "iio triggered buffer setup failed\n");
		goto err_free_irq;
	}

	ret = pm_runtime_set_active(dev);
	if (ret)
		goto err_buffer_cleanup;

	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, BMM350_AUTO_SUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(dev);

	ret = iio_device_register(indio_dev);
	if (ret < 0) {
		dev_err(dev, "unable to register iio device\n");
		goto err_pm_cleanup;
	}

	dev_info(dev, "BMM350 registered, OTP compensation loaded\n");
	return 0;

err_pm_cleanup:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
err_buffer_cleanup:
	iio_triggered_buffer_cleanup(indio_dev);
err_free_irq:
	if (irq > 0)
		free_irq(irq, data->dready_trig);
err_trigger_unregister:
	if (data->dready_trig)
		iio_trigger_unregister(data->dready_trig);
err_poweroff:
	bmm350_pmu_cmd(data, BMM350_PMU_CMD_SUS, 0);
	regulator_bulk_disable(ARRAY_SIZE(data->regulators), data->regulators);
	return ret;
}
EXPORT_SYMBOL_NS(bmm350_probe, "IIO_BMM350");

void bmm350_remove(struct device *dev)
{
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct bmm350_data *data = iio_priv(indio_dev);

	iio_device_unregister(indio_dev);

	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);

	iio_triggered_buffer_cleanup(indio_dev);

	if (data->irq > 0)
		free_irq(data->irq, data->dready_trig);

	if (data->dready_trig)
		iio_trigger_unregister(data->dready_trig);

	mutex_lock(&data->mutex);
	bmm350_pmu_cmd(data, BMM350_PMU_CMD_SUS, 0);
	mutex_unlock(&data->mutex);

	regulator_bulk_disable(ARRAY_SIZE(data->regulators), data->regulators);
}
EXPORT_SYMBOL_NS(bmm350_remove, "IIO_BMM350");

static int bmm350_runtime_suspend(struct device *dev)
{
	struct bmm350_data *data = iio_priv(dev_get_drvdata(dev));
	int ret;

	mutex_lock(&data->mutex);
	ret = bmm350_pmu_cmd(data, BMM350_PMU_CMD_SUS, BMM350_GOTO_SUSPEND_US);
	mutex_unlock(&data->mutex);
	if (ret < 0)
		dev_err(dev, "powering off device failed\n");
	return ret;
}

/*
 * Should be called with data->mutex held (read_raw / buffer preenable
 * resume the device synchronously).
 */
static int bmm350_runtime_resume(struct device *dev)
{
	struct bmm350_data *data = iio_priv(dev_get_drvdata(dev));

	return bmm350_pmu_cmd(data, BMM350_PMU_CMD_NM,
			      BMM350_SUSPEND_TO_NORMAL_US);
}

static int bmm350_resume(struct device *dev)
{
	struct bmm350_data *data = iio_priv(dev_get_drvdata(dev));
	int ret;

	mutex_lock(&data->mutex);
	ret = bmm350_runtime_resume(dev);
	mutex_unlock(&data->mutex);
	return ret;
}

const struct dev_pm_ops bmm350_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(bmm350_runtime_suspend, bmm350_resume)
	RUNTIME_PM_OPS(bmm350_runtime_suspend, bmm350_runtime_resume, NULL)
};
EXPORT_SYMBOL_NS(bmm350_pm_ops, "IIO_BMM350");

MODULE_AUTHOR("M5Stack");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Bosch BMM350 magnetometer core driver");
