/*
 * drivers/staging/iio/magnetometer/ak8973.c
 *
 * AKM AK8973 3-axis electronic compass (HTC Hero: I2C 0x1c, reset GPIO 84) as a plain IIO device.
 * Hero M13 13a.
 *
 * Register map from the vendor 2.6.35 drivers/i2c/chips/akm8973.c + include/linux/akm8973.h (HTC/AKM)
 * and the AK8973 data sheet:
 *   0xC0 ST    bit 0 = DRDY (a measurement is ready)       0xC1 TMPS  temperature (8-bit)
 *   0xC2 H1X, 0xC3 H1Y, 0xC4 H1Z  field, 8-bit, 128 = zero
 *   0xE0 MS1   mode: 0x00 one measurement (the chip powers down by itself afterwards),
 *              0x02 EEPROM read, 0x03 power down
 *   0xE1..0xE3 HXDA/HYDA/HZDA  offset DAC (bit 7 = sign, bits 6:0 = magnitude)
 *   0xE4..0xE6 HXGA/HYGA/HZGA  gain
 *   0x60..0x6F EEPROM (readable in E2P mode), factory data
 * The vendor driver is only a pipe to HTC's closed akmd, which tunes the DAC so the 8-bit outputs stay
 * in range and keeps hard-iron offsets. Here the kernel does no policy: each read of in_magn_*_raw
 * does one measurement (MS1 = 0, poll DRDY, read TMPS..H1Z) and returns H - 128; the DAC and gain
 * are the standard calibbias / calibscale attributes (calibbias is signed: -127..127), so a
 * userspace (the Hero sensors HAL, iio-sensor-proxy, ...) can range and calibrate. One measurement
 * serves the three axes for 20 ms so x, y, z read back to back come from the same sample.
 * in_temp_raw = TMPS.
 *
 * 6.x mapping: the same driver as a regular drivers/iio/magnetometer driver (devm_iio_device_alloc,
 * info_mask_separate RAW|CALIBBIAS|CALIBSCALE, of_match "asahi-kasei,ak8973", reset-gpios from DT);
 * mainline ak8975.c does not cover the AK8973 (different registers, 8-bit data, DAC offsets).
 *
 * GPL v2.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/i2c.h>
#include <linux/err.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/jiffies.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#define AK8973_REG_ST		0xc0
#define AK8973_REG_TMPS		0xc1
#define AK8973_REG_H1X		0xc2
#define AK8973_REG_MS1		0xe0
#define AK8973_REG_HXDA		0xe1
#define AK8973_REG_HXGA		0xe4
#define AK8973_REG_EEPROM	0x60
#define AK8973_MODE_MEASURE	0x00
#define AK8973_MODE_E2P_READ	0x02
#define AK8973_MODE_POWERDOWN	0x03
#define AK8973_ST_DRDY		0x01

struct ak8973_platform_data {	/* board-hero-sensors.c */
	int gpio_reset;		/* active low, -1 = none */
};

struct ak8973_data {
	struct i2c_client *client;
	struct mutex lock;
	unsigned long sample_time;	/* jiffies of the last measurement */
	bool sample_valid;
	u8 sample[4];			/* TMPS H1X H1Y H1Z */
	u8 eeprom[16];
	int gpio_reset;
	unsigned measurements, timeouts, errors;
};

static int ak8973_read(struct ak8973_data *d, u8 reg, u8 *buf, int len)
{
	struct i2c_msg msg[2] = {
		{ .addr = d->client->addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = d->client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret = i2c_transfer(d->client->adapter, msg, 2);

	return ret == 2 ? 0 : (ret < 0 ? ret : -EIO);
}

static int ak8973_write(struct ak8973_data *d, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(d->client, reg, val);

	if (ret < 0)
		return ret;
	if (reg == AK8973_REG_MS1)
		udelay(300);	/* data sheet / vendor: >= 300 us after a mode change */
	return 0;
}

/* one measurement; caller holds the lock */
static int ak8973_measure(struct ak8973_data *d)
{
	u8 st = 0;
	int ret, i;

	if (d->sample_valid && time_before(jiffies, d->sample_time + msecs_to_jiffies(20)))
		return 0;
	ret = ak8973_write(d, AK8973_REG_MS1, AK8973_MODE_MEASURE);
	if (ret)
		goto err;
	for (i = 0; i < 20; i++) {	/* a measurement takes a few ms; give it 40 ms */
		usleep_range(2000, 2500);
		ret = ak8973_read(d, AK8973_REG_ST, &st, 1);
		if (ret)
			goto err;
		if (st & AK8973_ST_DRDY)
			break;
	}
	if (!(st & AK8973_ST_DRDY)) {
		d->timeouts++;
		ak8973_write(d, AK8973_REG_MS1, AK8973_MODE_POWERDOWN);
		return -ETIMEDOUT;
	}
	ret = ak8973_read(d, AK8973_REG_TMPS, d->sample, 4);
	if (ret)
		goto err;
	d->sample_time = jiffies;
	d->sample_valid = true;
	d->measurements++;
	return 0;
err:
	d->errors++;
	return ret;
}

static int ak8973_read_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct ak8973_data *d = iio_priv(indio_dev);
	u8 reg;
	int ret = 0;

	mutex_lock(&d->lock);
	switch (mask) {
	case 0:
		ret = ak8973_measure(d);
		if (!ret)
			*val = chan->type == IIO_TEMP ? d->sample[0] : (int)d->sample[1 + chan->address] - 128;
		break;
	case IIO_CHAN_INFO_CALIBBIAS:
		ret = ak8973_read(d, AK8973_REG_HXDA + chan->address, &reg, 1);
		if (!ret)
			*val = (reg & 0x80) ? -(int)(reg & 0x7f) : (int)(reg & 0x7f);
		break;
	case IIO_CHAN_INFO_CALIBSCALE:
		ret = ak8973_read(d, AK8973_REG_HXGA + chan->address, &reg, 1);
		if (!ret)
			*val = reg;
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&d->lock);
	return ret ? ret : IIO_VAL_INT;
}

static int ak8973_write_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct ak8973_data *d = iio_priv(indio_dev);
	int ret;

	if (chan->type != IIO_MAGN)
		return -EINVAL;
	mutex_lock(&d->lock);
	switch (mask) {
	case IIO_CHAN_INFO_CALIBBIAS:
		if (val < -127 || val > 127) {
			ret = -EINVAL;
			break;
		}
		ret = ak8973_write(d, AK8973_REG_HXDA + chan->address, val < 0 ? 0x80 | -val : val);
		break;
	case IIO_CHAN_INFO_CALIBSCALE:
		if (val < 0 || val > 255) {
			ret = -EINVAL;
			break;
		}
		ret = ak8973_write(d, AK8973_REG_HXGA + chan->address, val);
		break;
	default:
		ret = -EINVAL;
	}
	d->sample_valid = false;
	mutex_unlock(&d->lock);
	return ret;
}

#define AK8973_MAGN(axis, idx) {					\
	.type = IIO_MAGN, .modified = 1, .channel2 = IIO_MOD_##axis,	\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
		BIT(IIO_CHAN_INFO_CALIBBIAS) | BIT(IIO_CHAN_INFO_CALIBSCALE),	\
	.address = idx,							\
}

static const struct iio_chan_spec ak8973_channels[] = {
	AK8973_MAGN(X, 0), AK8973_MAGN(Y, 1), AK8973_MAGN(Z, 2),
	{ .type = IIO_TEMP, .indexed = 1, .channel = 0, .info_mask_separate = BIT(IIO_CHAN_INFO_RAW) },
};

static ssize_t ak8973_show_eeprom(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ak8973_data *d = iio_priv(dev_to_iio_dev(dev));

	int i, n = 0;

	for (i = 0; i < sizeof(d->eeprom); i++)
		n += sprintf(buf + n, "%02x", d->eeprom[i]);
	return n + sprintf(buf + n, "\n");
}

static ssize_t ak8973_show_stats(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct ak8973_data *d = iio_priv(dev_to_iio_dev(dev));

	return sprintf(buf, "measurements %u timeouts %u errors %u\n",
		       d->measurements, d->timeouts, d->errors);
}

static IIO_DEVICE_ATTR(eeprom, S_IRUGO, ak8973_show_eeprom, NULL, 0);
static IIO_DEVICE_ATTR(stats, S_IRUGO, ak8973_show_stats, NULL, 0);

static struct attribute *ak8973_attrs[] = {
	&iio_dev_attr_eeprom.dev_attr.attr,
	&iio_dev_attr_stats.dev_attr.attr,
	NULL
};

static const struct attribute_group ak8973_attr_group = { .attrs = ak8973_attrs };

static const struct iio_info ak8973_info = {
	.attrs = &ak8973_attr_group,
	.read_raw = ak8973_read_raw,
	.write_raw = ak8973_write_raw,
};

static int ak8973_probe(struct i2c_client *client)
{
	struct ak8973_platform_data *pd = client->dev.platform_data;
	struct iio_dev *indio_dev;
	struct ak8973_data *d;
	u8 st;
	int ret;

	indio_dev = iio_device_alloc(&client->dev, sizeof(*d));
	if (!indio_dev)
		return -ENOMEM;
	d = iio_priv(indio_dev);
	d->client = client;
	d->gpio_reset = pd ? pd->gpio_reset : -1;
	mutex_init(&d->lock);
	i2c_set_clientdata(client, indio_dev);

	if (gpio_is_valid(d->gpio_reset)) {
		/* vendor probe: claim RST_N and drive it high (out of reset); no pulse */
		ret = gpio_request_one(d->gpio_reset, GPIOF_OUT_INIT_HIGH, "ak8973_rst_n");
		if (ret) {
			dev_err(&client->dev, "reset GPIO %d: %d\n", d->gpio_reset, ret);
			goto err_free;
		}
		usleep_range(1000, 1500);
	}
	ret = ak8973_read(d, AK8973_REG_ST, &st, 1);
	if (ret) {
		dev_err(&client->dev, "no answer at 0x%02x (%d)\n", client->addr, ret);
		goto err_gpio;
	}
	/* factory EEPROM (for the record; nothing is written from it) */
	if (!ak8973_write(d, AK8973_REG_MS1, AK8973_MODE_E2P_READ)) {
		int i;	/* one byte per transfer: a burst read returns zeros (13a a1) */

		for (i = 0; i < sizeof(d->eeprom); i++)
			if (ak8973_read(d, AK8973_REG_EEPROM + i, &d->eeprom[i], 1))
				break;
	}
	ret = ak8973_write(d, AK8973_REG_MS1, AK8973_MODE_POWERDOWN);
	if (ret)
		goto err_gpio;

	indio_dev->dev.parent = &client->dev;
	indio_dev->name = "ak8973";
	indio_dev->channels = ak8973_channels;
	indio_dev->num_channels = ARRAY_SIZE(ak8973_channels);
	indio_dev->info = &ak8973_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	ret = iio_device_register(indio_dev);
	if (ret)
		goto err_gpio;
	dev_info(&client->dev, "AK8973 compass: ST %02x, EEPROM 60.. %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
		 st, d->eeprom[0], d->eeprom[1], d->eeprom[2], d->eeprom[3], d->eeprom[4], d->eeprom[5],
		 d->eeprom[6], d->eeprom[7], d->eeprom[8]);
	return 0;

err_gpio:
	if (gpio_is_valid(d->gpio_reset))
		gpio_free(d->gpio_reset);
err_free:
	iio_device_free(indio_dev);
	return ret;
}

static void ak8973_remove(struct i2c_client *client)
{
	struct iio_dev *indio_dev = i2c_get_clientdata(client);
	struct ak8973_data *d = iio_priv(indio_dev);

	iio_device_unregister(indio_dev);
	ak8973_write(d, AK8973_REG_MS1, AK8973_MODE_POWERDOWN);
	if (gpio_is_valid(d->gpio_reset))
		gpio_free(d->gpio_reset);
	iio_device_free(indio_dev);
}

static const struct i2c_device_id ak8973_id[] = {
	{ "ak8973", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ak8973_id);

static struct i2c_driver ak8973_driver = {
	.driver = { .name = "ak8973" },
	.probe = ak8973_probe,
	.remove = ak8973_remove,
	.id_table = ak8973_id,
};
module_i2c_driver(ak8973_driver);

MODULE_DESCRIPTION("AKM AK8973 3-axis compass (IIO)");
MODULE_LICENSE("GPL");
