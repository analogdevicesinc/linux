// SPDX-License-Identifier: GPL-2.0-only
/*
 * QST QMI8658C 6-Axis IMU driver
 *
 * Copyright (C) 2026 Albert Wong <nanami@yosoro.hk>
 *
 * Datasheet:
 * <https://www.qstcorp.com/upload/pdf/202210/13-52-27%20QMI8658C%20Datasheet%20Rev%20A%20%281%29.pdf>
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/dev_printk.h>
#include <linux/device/devres.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/time.h>
#include <linux/types.h>
#include <linux/units.h>

#include <asm/byteorder.h>

#include <linux/iio/iio.h>

#define QMI8658C_REG_WHO_AM_I		0x00
#define   QMI8658C_WHO_AM_I_VAL		0x05

#define QMI8658C_REG_REVISION_ID	0x01

#define QMI8658C_REG_CTRL1		0x02
#define   QMI8658C_CTRL1_ADDR_AI	BIT(6)
#define   QMI8658C_CTRL1_SENSOR_DISABLE	BIT(0)

#define QMI8658C_REG_CTRL2		0x03
#define   QMI8658C_CTRL2_ACCEL_FS_MASK	GENMASK(6, 4)
#define   QMI8658C_CTRL2_ACCEL_ODR_MASK	GENMASK(3, 0)

#define QMI8658C_REG_CTRL3		0x04
#define   QMI8658C_CTRL3_GYRO_FS_MASK	GENMASK(6, 4)
#define   QMI8658C_CTRL3_GYRO_ODR_MASK	GENMASK(3, 0)

#define QMI8658C_REG_CTRL7		0x08
#define   QMI8658C_CTRL7_GYRO_EN	BIT(1)
#define   QMI8658C_CTRL7_ACCEL_EN	BIT(0)

#define QMI8658C_REG_STATUS0		0x2e
#define   QMI8658C_STATUS0_GDA		BIT(1)
#define   QMI8658C_STATUS0_ADA		BIT(0)
#define   QMI8658C_STATUS0_DATA_READY \
	(QMI8658C_STATUS0_ADA | QMI8658C_STATUS0_GDA)

#define QMI8658C_REG_TEMP_L		0x33
#define QMI8658C_REG_AX_L		0x35
#define QMI8658C_REG_AY_L		0x37
#define QMI8658C_REG_AZ_L		0x39
#define QMI8658C_REG_GX_L		0x3b
#define QMI8658C_REG_GY_L		0x3d
#define QMI8658C_REG_GZ_L		0x3f
#define QMI8658C_REG_GZ_H		0x40

#define QMI8658C_REG_RESET		0x60
#define   QMI8658C_RESET_CMD		0xb0

#define QMI8658C_RESET_DELAY_US		(20 * USEC_PER_MSEC)
#define QMI8658C_READY_POLL_US		(10 * USEC_PER_MSEC)
#define QMI8658C_READY_TIMEOUT_US	(500 * USEC_PER_MSEC)

#define QMI8658C_TEMP_SENSITIVITY	256
#define QMI8658C_ODR_6DOF_MIN_REG	8

#define QMI8658C_DEFAULT_ACCEL_FS_IDX	0 /* +/-2 g */
#define QMI8658C_DEFAULT_GYRO_FS_IDX	4 /* +/-256 dps */
#define QMI8658C_DEFAULT_ODR_IDX	3 /* 224.2 Hz */

struct qmi8658c_data {
	struct regmap *regmap;
	struct iio_mount_matrix orientation;
	/* Serialize CTRL2/CTRL3 updates, raw reads, and mutable state below */
	struct mutex lock;
	unsigned int accel_fs_idx;
	unsigned int gyro_fs_idx;
	unsigned int odr_idx;
	bool ready;
};

/*
 * Accelerometer full-scale sensitivity: 16384, 8192, 4096, 2048 LSB/g.
 * Values in m/s^2 per LSB (9.80665 / sensitivity) in ascending order.
 */
static const int qmi8658c_accel_scales[][2] = {
	{ 0, 598550 },	/* +/-2 g */
	{ 0, 1197101 },	/* +/-4 g */
	{ 0, 2394202 },	/* +/-8 g */
	{ 0, 4788403 },	/* +/-16 g */
};

/*
 * Gyroscope full-scale sensitivity: 2048 .. 32 LSB/dps.
 * Values in rad/s per LSB ((pi / 180) / sensitivity) in ascending order.
 */
static const int qmi8658c_gyro_scales[][2] = {
	{ 0, 8522 },	/* +/-16 dps */
	{ 0, 17044 },	/* +/-32 dps */
	{ 0, 34088 },	/* +/-64 dps */
	{ 0, 68177 },	/* +/-128 dps */
	{ 0, 136354 },	/* +/-256 dps */
	{ 0, 272708 },	/* +/-512 dps */
	{ 0, 545415 },	/* +/-1024 dps */
};

/*
 * 6DOF Output Data Rates (Hz) in ascending order.
 * Index i maps to register field (QMI8658C_ODR_6DOF_MIN_REG - i).
 */
static const int qmi8658c_samp_freqs[][2] = {
	{ 28, 25000 },
	{ 56, 50000 },
	{ 112, 100000 },
	{ 224, 200000 },
	{ 448, 400000 },
	{ 896, 800000 },
	{ 1793, 600000 },
	{ 3587, 200000 },
	{ 7174, 400000 },
};

static const struct regmap_range qmi8658c_rd_ranges[] = {
	regmap_reg_range(QMI8658C_REG_WHO_AM_I, QMI8658C_REG_CTRL3),
	regmap_reg_range(QMI8658C_REG_CTRL7, QMI8658C_REG_CTRL7),
	regmap_reg_range(QMI8658C_REG_STATUS0, QMI8658C_REG_STATUS0),
	regmap_reg_range(QMI8658C_REG_TEMP_L, QMI8658C_REG_GZ_H),
};

static const struct regmap_access_table qmi8658c_rd_table = {
	.yes_ranges = qmi8658c_rd_ranges,
	.n_yes_ranges = ARRAY_SIZE(qmi8658c_rd_ranges),
};

static const struct regmap_range qmi8658c_wr_ranges[] = {
	regmap_reg_range(QMI8658C_REG_CTRL1, QMI8658C_REG_CTRL3),
	regmap_reg_range(QMI8658C_REG_CTRL7, QMI8658C_REG_CTRL7),
	regmap_reg_range(QMI8658C_REG_RESET, QMI8658C_REG_RESET),
};

static const struct regmap_access_table qmi8658c_wr_table = {
	.yes_ranges = qmi8658c_wr_ranges,
	.n_yes_ranges = ARRAY_SIZE(qmi8658c_wr_ranges),
};

static const struct regmap_range qmi8658c_precious_ranges[] = {
	regmap_reg_range(QMI8658C_REG_STATUS0, QMI8658C_REG_STATUS0),
};

static const struct regmap_access_table qmi8658c_precious_table = {
	.yes_ranges = qmi8658c_precious_ranges,
	.n_yes_ranges = ARRAY_SIZE(qmi8658c_precious_ranges),
};

/*
 * No regmap cache: without runtime PM / regcache_sync(), active scale
 * and ODR indices are tracked in qmi8658c_data, CTRL2/CTRL3 are written
 * as full bytes, and runtime reads only touch data registers and STATUS0.
 */
static const struct regmap_config qmi8658c_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = QMI8658C_REG_RESET,
	.rd_table = &qmi8658c_rd_table,
	.wr_table = &qmi8658c_wr_table,
	.precious_table = &qmi8658c_precious_table,
};

static const struct iio_mount_matrix *
qmi8658c_get_mount_matrix(const struct iio_dev *indio_dev,
			  const struct iio_chan_spec *chan)
{
	struct qmi8658c_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info qmi8658c_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, qmi8658c_get_mount_matrix),
	{ }
};

#define QMI8658C_CHANNEL(_type, _axis, _reg) {				\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.address = _reg,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.info_mask_shared_by_type_available = BIT(IIO_CHAN_INFO_SCALE),	\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available =				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),				\
	.ext_info = qmi8658c_ext_info,					\
}

static const struct iio_chan_spec qmi8658c_channels[] = {
	QMI8658C_CHANNEL(IIO_ACCEL, X, QMI8658C_REG_AX_L),
	QMI8658C_CHANNEL(IIO_ACCEL, Y, QMI8658C_REG_AY_L),
	QMI8658C_CHANNEL(IIO_ACCEL, Z, QMI8658C_REG_AZ_L),
	QMI8658C_CHANNEL(IIO_ANGL_VEL, X, QMI8658C_REG_GX_L),
	QMI8658C_CHANNEL(IIO_ANGL_VEL, Y, QMI8658C_REG_GY_L),
	QMI8658C_CHANNEL(IIO_ANGL_VEL, Z, QMI8658C_REG_GZ_L),
	{
		.type = IIO_TEMP,
		.address = QMI8658C_REG_TEMP_L,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static int qmi8658c_find_table_idx(const int table[][2], size_t len,
				   int val, int val2)
{
	for (size_t i = 0; i < len; i++) {
		if (table[i][0] == val && table[i][1] == val2)
			return i;
	}

	return -EINVAL;
}

static int qmi8658c_read_raw_val(struct qmi8658c_data *data,
				 const struct iio_chan_spec *chan, int *val)
{
	struct regmap *map = data->regmap;
	__le16 raw;
	int ret;

	guard(mutex)(&data->lock);

	if (!data->ready) {
		unsigned int mask = QMI8658C_STATUS0_DATA_READY;
		unsigned int seen = 0, status;

		/*
		 * Wait once for both sensors to produce their first sample
		 * after probe. Accumulate observed bits across polls because
		 * reading STATUS0 was observed on tested silicon to clear
		 * asserted bits (unspecified in Table 24).
		 */
		ret = regmap_read_poll_timeout(map, QMI8658C_REG_STATUS0,
					       status,
					       ((seen |= status) & mask) == mask,
					       QMI8658C_READY_POLL_US,
					       QMI8658C_READY_TIMEOUT_US);
		if (ret)
			return ret;

		data->ready = true;
	}

	ret = regmap_bulk_read(map, chan->address, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = sign_extend32(le16_to_cpu(raw), 15);

	return IIO_VAL_INT;
}

static int qmi8658c_read_raw(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan,
			     int *val, int *val2, long mask)
{
	struct qmi8658c_data *data = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		return qmi8658c_read_raw_val(data, chan, val);
	case IIO_CHAN_INFO_SCALE:
		switch (chan->type) {
		case IIO_ACCEL: {
			guard(mutex)(&data->lock);

			*val = qmi8658c_accel_scales[data->accel_fs_idx][0];
			*val2 = qmi8658c_accel_scales[data->accel_fs_idx][1];

			return IIO_VAL_INT_PLUS_NANO;
		}
		case IIO_ANGL_VEL: {
			guard(mutex)(&data->lock);

			*val = qmi8658c_gyro_scales[data->gyro_fs_idx][0];
			*val2 = qmi8658c_gyro_scales[data->gyro_fs_idx][1];

			return IIO_VAL_INT_PLUS_NANO;
		}
		case IIO_TEMP:
			*val = MILLI;
			*val2 = QMI8658C_TEMP_SENSITIVITY;

			return IIO_VAL_FRACTIONAL;
		default:
			return -EINVAL;
		}
	case IIO_CHAN_INFO_SAMP_FREQ: {
		guard(mutex)(&data->lock);

		*val = qmi8658c_samp_freqs[data->odr_idx][0];
		*val2 = qmi8658c_samp_freqs[data->odr_idx][1];

		return IIO_VAL_INT_PLUS_MICRO;
	}
	default:
		return -EINVAL;
	}
}

static int qmi8658c_set_scale(struct qmi8658c_data *data,
			      enum iio_chan_type type, int val, int val2)
{
	struct regmap *map = data->regmap;
	unsigned int odr_field;
	unsigned int ctrl;
	int idx, ret;

	switch (type) {
	case IIO_ACCEL: {
		idx = qmi8658c_find_table_idx(qmi8658c_accel_scales,
					      ARRAY_SIZE(qmi8658c_accel_scales),
					      val, val2);
		if (idx < 0)
			return idx;

		guard(mutex)(&data->lock);

		odr_field = QMI8658C_ODR_6DOF_MIN_REG - data->odr_idx;
		ctrl = FIELD_PREP(QMI8658C_CTRL2_ACCEL_FS_MASK, idx) |
		       FIELD_PREP(QMI8658C_CTRL2_ACCEL_ODR_MASK, odr_field);
		ret = regmap_write(map, QMI8658C_REG_CTRL2, ctrl);
		if (ret)
			return ret;

		data->accel_fs_idx = idx;

		return 0;
	}
	case IIO_ANGL_VEL: {
		idx = qmi8658c_find_table_idx(qmi8658c_gyro_scales,
					      ARRAY_SIZE(qmi8658c_gyro_scales),
					      val, val2);
		if (idx < 0)
			return idx;

		guard(mutex)(&data->lock);

		odr_field = QMI8658C_ODR_6DOF_MIN_REG - data->odr_idx;
		ctrl = FIELD_PREP(QMI8658C_CTRL3_GYRO_FS_MASK, idx) |
		       FIELD_PREP(QMI8658C_CTRL3_GYRO_ODR_MASK, odr_field);
		ret = regmap_write(map, QMI8658C_REG_CTRL3, ctrl);
		if (ret)
			return ret;

		data->gyro_fs_idx = idx;

		return 0;
	}
	default:
		return -EINVAL;
	}
}

static int qmi8658c_set_samp_freq(struct qmi8658c_data *data, int val, int val2)
{
	struct regmap *map = data->regmap;
	unsigned int odr_field;
	unsigned int ctrl;
	int idx, ret;

	idx = qmi8658c_find_table_idx(qmi8658c_samp_freqs,
				      ARRAY_SIZE(qmi8658c_samp_freqs),
				      val, val2);
	if (idx < 0)
		return idx;

	odr_field = QMI8658C_ODR_6DOF_MIN_REG - idx;

	guard(mutex)(&data->lock);

	/*
	 * Keep accelerometer and gyroscope at the same ODR: in 6DOF mode both
	 * sensors derive their rates from the gyroscope clock (Section 5.3),
	 * and matching ODRs are required for untagged 6DOF FIFO frames
	 * (Section 8.2). Configuration registers do not support burst writes
	 * and must be written in single-cycle mode (Section 16.1).
	 */
	ctrl = FIELD_PREP(QMI8658C_CTRL2_ACCEL_FS_MASK, data->accel_fs_idx) |
	       FIELD_PREP(QMI8658C_CTRL2_ACCEL_ODR_MASK, odr_field);
	ret = regmap_write(map, QMI8658C_REG_CTRL2, ctrl);
	if (ret)
		return ret;

	ctrl = FIELD_PREP(QMI8658C_CTRL3_GYRO_FS_MASK, data->gyro_fs_idx) |
	       FIELD_PREP(QMI8658C_CTRL3_GYRO_ODR_MASK, odr_field);
	ret = regmap_write(map, QMI8658C_REG_CTRL3, ctrl);
	if (ret)
		return ret;

	data->odr_idx = idx;

	return 0;
}

static int qmi8658c_write_raw(struct iio_dev *indio_dev,
			      const struct iio_chan_spec *chan,
			      int val, int val2, long mask)
{
	struct qmi8658c_data *data = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		return qmi8658c_set_scale(data, chan->type, val, val2);
	case IIO_CHAN_INFO_SAMP_FREQ:
		return qmi8658c_set_samp_freq(data, val, val2);
	default:
		return -EINVAL;
	}
}

static int qmi8658c_write_raw_get_fmt(struct iio_dev *indio_dev,
				      const struct iio_chan_spec *chan,
				      long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static int qmi8658c_read_avail(struct iio_dev *indio_dev,
			       const struct iio_chan_spec *chan,
			       const int **vals, int *type, int *length,
			       long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SCALE:
		switch (chan->type) {
		case IIO_ACCEL:
			*vals = (const int *)qmi8658c_accel_scales;
			*type = IIO_VAL_INT_PLUS_NANO;
			*length = ARRAY_SIZE(qmi8658c_accel_scales) * 2;
			return IIO_AVAIL_LIST;
		case IIO_ANGL_VEL:
			*vals = (const int *)qmi8658c_gyro_scales;
			*type = IIO_VAL_INT_PLUS_NANO;
			*length = ARRAY_SIZE(qmi8658c_gyro_scales) * 2;
			return IIO_AVAIL_LIST;
		default:
			return -EINVAL;
		}
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = (const int *)qmi8658c_samp_freqs;
		*type = IIO_VAL_INT_PLUS_MICRO;
		*length = ARRAY_SIZE(qmi8658c_samp_freqs) * 2;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static const struct iio_info qmi8658c_info = {
	.read_raw = qmi8658c_read_raw,
	.write_raw = qmi8658c_write_raw,
	.write_raw_get_fmt = qmi8658c_write_raw_get_fmt,
	.read_avail = qmi8658c_read_avail,
};

static void qmi8658c_disable_osc(void *regmap)
{
	/* Disable internal oscillator to enter Power-Down mode (Table 31) */
	regmap_write(regmap, QMI8658C_REG_CTRL1, QMI8658C_CTRL1_SENSOR_DISABLE);
}

static void qmi8658c_disable_sensors(void *regmap)
{
	/* Disable accelerometer and gyroscope (Table 31) */
	regmap_write(regmap, QMI8658C_REG_CTRL7, 0);
}

static int qmi8658c_chip_init(struct qmi8658c_data *data)
{
	struct device *dev = regmap_get_device(data->regmap);
	struct regmap *map = data->regmap;
	unsigned int odr_field;
	unsigned int ctrl;
	unsigned int val;
	bool change;
	int ret;

	odr_field = QMI8658C_ODR_6DOF_MIN_REG - QMI8658C_DEFAULT_ODR_IDX;

	ret = regmap_read(map, QMI8658C_REG_WHO_AM_I, &val);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read WHO_AM_I register\n");

	if (val != QMI8658C_WHO_AM_I_VAL)
		dev_info(dev, "Unexpected WHO_AM_I value: 0x%02x\n", val);

	ret = regmap_read(map, QMI8658C_REG_REVISION_ID, &val);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read REVISION_ID register\n");

	dev_dbg(dev, "QMI8658C revision ID: 0x%02x\n", val);

	/*
	 * Exit Power-Down before soft reset: on tested silicon, a reset
	 * written while SensorDisable = 1 stayed pending until SensorDisable
	 * was cleared and then wiped CTRL1 back to 0x20. After exiting
	 * Power-Down, wait t0 (max 15 ms) before writing RESET (Section 7.3).
	 */
	ret = regmap_update_bits_check(map, QMI8658C_REG_CTRL1,
				       QMI8658C_CTRL1_SENSOR_DISABLE, 0,
				       &change);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to clear SensorDisable\n");

	if (change)
		fsleep(QMI8658C_RESET_DELAY_US);

	/*
	 * From here on the chip is out of Power-Down (and soft reset restores
	 * the same powered default), so any later failure must put it back.
	 */
	ret = devm_add_action_or_reset(dev, qmi8658c_disable_osc, map);
	if (ret)
		return ret;

	ret = regmap_write(map, QMI8658C_REG_RESET, QMI8658C_RESET_CMD);
	if (ret)
		return dev_err_probe(dev, ret, "Soft reset failed\n");

	/*
	 * Soft reset: ~200 us startup (Section 3.3.1) + max 15 ms init
	 * (Table 7, Section 7.4).
	 */
	fsleep(QMI8658C_RESET_DELAY_US);

	/* Enable auto-increment and clear default big-endian bit */
	ret = regmap_write(map, QMI8658C_REG_CTRL1, QMI8658C_CTRL1_ADDR_AI);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to configure CTRL1\n");

	data->accel_fs_idx = QMI8658C_DEFAULT_ACCEL_FS_IDX;
	data->gyro_fs_idx = QMI8658C_DEFAULT_GYRO_FS_IDX;
	data->odr_idx = QMI8658C_DEFAULT_ODR_IDX;

	ctrl = FIELD_PREP(QMI8658C_CTRL2_ACCEL_FS_MASK, data->accel_fs_idx) |
	       FIELD_PREP(QMI8658C_CTRL2_ACCEL_ODR_MASK, odr_field);
	ret = regmap_write(map, QMI8658C_REG_CTRL2, ctrl);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to configure CTRL2\n");

	ctrl = FIELD_PREP(QMI8658C_CTRL3_GYRO_FS_MASK, data->gyro_fs_idx) |
	       FIELD_PREP(QMI8658C_CTRL3_GYRO_ODR_MASK, odr_field);
	ret = regmap_write(map, QMI8658C_REG_CTRL3, ctrl);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to configure CTRL3\n");

	/* Keep accelerometer and gyroscope enabled while bound for 6DOF ODRs */
	ret = regmap_write(map, QMI8658C_REG_CTRL7,
			   QMI8658C_CTRL7_ACCEL_EN | QMI8658C_CTRL7_GYRO_EN);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable sensors\n");

	return devm_add_action_or_reset(dev, qmi8658c_disable_sensors, map);
}

static int qmi8658c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct qmi8658c_data *data;
	struct iio_dev *indio_dev;
	struct regmap *map;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	map = devm_regmap_init_i2c(client, &qmi8658c_regmap_config);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "Failed to initialize regmap\n");

	data = iio_priv(indio_dev);
	data->regmap = map;

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read mount matrix\n");

	/* Power VDDIO no later than VDD (Section 3.3.3) */
	ret = devm_regulator_get_enable(dev, "vddio");
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable vddio regulator\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable vdd regulator\n");

	/*
	 * POR: ~200 us startup (Section 3.3.1) + max 15 ms init
	 * (Table 7, Section 7.4).
	 */
	fsleep(QMI8658C_RESET_DELAY_US);

	ret = qmi8658c_chip_init(data);
	if (ret)
		return ret;

	indio_dev->name = "qmi8658c";
	indio_dev->info = &qmi8658c_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = qmi8658c_channels;
	indio_dev->num_channels = ARRAY_SIZE(qmi8658c_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id qmi8658c_of_match[] = {
	{ .compatible = "qstcorp,qmi8658c" },
	{ }
};
MODULE_DEVICE_TABLE(of, qmi8658c_of_match);

static const struct i2c_device_id qmi8658c_id[] = {
	{ .name = "qmi8658c" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, qmi8658c_id);

static struct i2c_driver qmi8658c_driver = {
	.driver = {
		.name = "qmi8658c",
		.of_match_table = qmi8658c_of_match,
	},
	.probe = qmi8658c_probe,
	.id_table = qmi8658c_id,
};
module_i2c_driver(qmi8658c_driver);

MODULE_AUTHOR("Albert Wong <nanami@yosoro.hk>");
MODULE_DESCRIPTION("QST QMI8658C 6-Axis IMU driver");
MODULE_LICENSE("GPL");
