/* drivers/leds/leds-hero-microp.c
 *
 * HTC Hero microP (I2C 0x66) LEDs for 3.4, M8 8e: the notification LED (green, amber), the button
 * backlight and the trackball (jogball) backlight, as LED class devices.
 *
 * Only the LED part of the vendor 2.6.35 drivers/i2c/chips/microp_i2c.c, with the vendor's own
 * register values for microP firmware [01][0F] and the XE/skuid_3 pin table (M8 8a). Nothing else on
 * the microP (other GPO pins, ADC, light sensor, interrupts, headset, reset GPIO) is touched.
 *
 *   probe: read the version (0x29) and refuse anything but 01 0F (the register values are firmware
 *     specific). Then the vendor microp_i2c_config_microp() writes for the four LED pins, initial
 *     value 0:
 *       GPO pin P, config C:  [0x60 PIN_CONFIG P C] [0x61 PIN_MODE P 0]
 *       jogball pin 10:       [0x60 10 0x04] [0x61 10 0] [0x62 PIN_PWM 10 0x00(FREQ) 0x00]
 *                             [0x62 10 0x04(FADE) 0x00] [0x60 10 0x04] [0x62 10 0x01(MANUAL) 0x00]
 *   set, GPO LED:  [0x61 P (brightness ? 1 : 0)]                       (microp_led_brightness_set)
 *   set, jogball (microp_jogball_brightness_set; only 0, 3, 7, like the vendor):
 *       0: [0x61 10 0]
 *       3: [0x62 10 0x00 0x01] [0x62 10 0x05]                  flashing
 *       7: [0x62 10 0x00 0x01] [0x62 10 0x06] [0x64 10 0x0A 0x00]   breathing, 10-min timeout
 *
 * Writes go through a work item (LED triggers may call brightness_set in atomic context) with the
 * vendor's retry (10 tries, 10 ms apart).
 *
 * M12 12e adds the 3.5 mm jack (jack=1), M13 13a the light sensor (light=1); see those sections.
 *
 * GPL v2 (HTC original).
 */
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/platform_device.h>

#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#define MICROP_CMD_VERSION	0x29
#define MICROP_CMD_PIN_CONFIG	0x60
#define MICROP_CMD_PIN_MODE	0x61
#define MICROP_CMD_PIN_PWM	0x62
#define MICROP_CMD_PIN_OFF	0x64
#define MICROP_PWM_FREQ		0x00
#define MICROP_PWM_MANUAL	0x01
#define MICROP_PWM_FADE		0x04
#define MICROP_CFG_GPO		0x01
#define MICROP_CFG_GPO_INV	0x02
#define MICROP_CFG_PWM		0x04
#define MICROP_RETRY		10

enum { L_GREEN, L_AMBER, L_BUTTON, L_JOGBALL, L_NUM };

static const struct {
	const char *name;
	u8 pin, config;
	enum led_brightness max;
} hero_leds[L_NUM] = {
	[L_GREEN]	= { "green",		 3, MICROP_CFG_GPO_INV, 255 },
	[L_AMBER]	= { "amber",		 5, MICROP_CFG_GPO_INV, 255 },
	[L_BUTTON]	= { "button-backlight",	 7, MICROP_CFG_GPO,     255 },
	[L_JOGBALL]	= { "jogball-backlight", 10, MICROP_CFG_PWM,      7 },
};

struct hero_microp;
struct hero_led {
	struct led_classdev cdev;
	struct hero_microp *mp;
	int idx;
	enum led_brightness want;
	struct work_struct work;
};

struct hero_microp {
	struct i2c_client *client;
	struct mutex lock;
	struct hero_led led[L_NUM];
	/* M12 12e: 3.5 mm jack (microP pin 17 interrupt), only with jack=1 */
	struct input_dev *jack_input;
	struct platform_device *jack_pdev;
	int jack_irq;
	int jack_state;		/* GB h2w encoding: 0 none, 1 headset with mic, 2 headphones */
	unsigned jack_irqs, jack_events, jack_errors;
	unsigned long jack_window;
	unsigned jack_window_irqs;
	struct delayed_work jack_work;	/* A2: report only after the contacts settle */
	/* M13 13a: light sensor (microP ALS ADC), only with light=1 */
	struct iio_dev *als;
	int als_enabled;
	unsigned als_reads, als_errors;
};

static int mp_write(struct hero_microp *mp, const u8 *buf, int len)
{
	int i, ret = -EIO;

	for (i = 0; i < MICROP_RETRY; i++) {
		ret = i2c_master_send(mp->client, buf, len);
		if (ret == len)
			return 0;
		msleep(10);
	}
	dev_err(&mp->client->dev, "write [%02x %02x ..] failed after %d tries (%d)\n",
		buf[0], len > 1 ? buf[1] : 0, MICROP_RETRY, ret);
	return ret < 0 ? ret : -EIO;
}

#define MPW(mp, ...) ({ static const u8 _b[] = { __VA_ARGS__ }; mp_write(mp, _b, sizeof(_b)); })

static int mp_set(struct hero_microp *mp, int idx, enum led_brightness b)
{
	u8 pin = hero_leds[idx].pin;
	u8 buf[4];
	int ret;

	if (idx != L_JOGBALL) {
		buf[0] = MICROP_CMD_PIN_MODE; buf[1] = pin; buf[2] = b ? 1 : 0;
		return mp_write(mp, buf, 3);
	}
	switch ((int)b) {
	case 0:
		buf[0] = MICROP_CMD_PIN_MODE; buf[1] = pin; buf[2] = 0;
		return mp_write(mp, buf, 3);
	case 3:
	case 7:
		buf[0] = MICROP_CMD_PIN_PWM; buf[1] = pin; buf[2] = 0x00; buf[3] = 0x01;
		ret = mp_write(mp, buf, 4);
		if (ret)
			return ret;
		buf[2] = b == 3 ? 0x05 : 0x06;
		ret = mp_write(mp, buf, 3);
		if (ret || b == 3)
			return ret;
		buf[0] = MICROP_CMD_PIN_OFF; buf[2] = 0x0A; buf[3] = 0x00;
		return mp_write(mp, buf, 4);
	default:
		dev_warn(&mp->client->dev, "jogball-backlight: %d unsupported (0 off, 3 flash, 7 breathe)\n", b);
		return -EINVAL;
	}
}

static void hero_led_work(struct work_struct *work)
{
	struct hero_led *l = container_of(work, struct hero_led, work);

	mutex_lock(&l->mp->lock);
	mp_set(l->mp, l->idx, l->want);
	mutex_unlock(&l->mp->lock);
}

static void hero_led_set(struct led_classdev *cdev, enum led_brightness b)
{
	struct hero_led *l = container_of(cdev, struct hero_led, cdev);

	l->want = b;
	schedule_work(&l->work);
}

static int mp_config(struct hero_microp *mp)
{
	u8 buf[3];
	int i, ret;

	for (i = L_GREEN; i <= L_BUTTON; i++) {
		buf[0] = MICROP_CMD_PIN_CONFIG; buf[1] = hero_leds[i].pin; buf[2] = hero_leds[i].config;
		ret = mp_write(mp, buf, 3);
		if (ret)
			return ret;
		buf[0] = MICROP_CMD_PIN_MODE; buf[2] = 0;
		ret = mp_write(mp, buf, 3);
		if (ret)
			return ret;
	}
	/* jogball, pin 10: vendor PWM pin config for firmware 0x010F (PWM_AUTO and PWM_TRACKBALL
	 * supported, SET_FREQ_FADE not), led data cleared (mode 0, fade 0, not auto, brightness 0) */
	if ((ret = MPW(mp, MICROP_CMD_PIN_CONFIG, 10, MICROP_CFG_PWM)) ||
	    (ret = MPW(mp, MICROP_CMD_PIN_MODE, 10, 0)) ||
	    (ret = MPW(mp, MICROP_CMD_PIN_PWM, 10, MICROP_PWM_FREQ, 0x00)) ||
	    (ret = MPW(mp, MICROP_CMD_PIN_PWM, 10, MICROP_PWM_FADE, 0x00)) ||
	    (ret = MPW(mp, MICROP_CMD_PIN_CONFIG, 10, MICROP_PWM_FADE)) ||
	    (ret = MPW(mp, MICROP_CMD_PIN_PWM, 10, MICROP_PWM_MANUAL, 0x00)))
		return ret;
	return 0;
}

/* ---------------- M12 12e: 3.5 mm headset detection ----------------
 * Vendor 2.6.35 (board-hero.c microp pin_config "microp_intrrupt", microp_i2c.c intr work,
 * hero_microp_intr_function) on the XE board: microP pin 17 is an interrupt pin (mask 00 01 00,
 * INTR_ALL); the microP pulls GPIO 27 (HERO_GPIO_UP_INT_N, stock IRQ 91) low; the host reads
 * GET_INTERRUPT_STATUS (0x41), clears it (0x42), and on bit 0 (GPIO) reads 6 pin-status bytes
 * (0x68): pin_status[1] bit 0 = 0 means a plug is in. Firmware 01 0F has INTR_IF (>= 0x0103) and
 * the status/clear commands (>= 0x0109). Reported as a standard input switch SW_HEADPHONE_INSERT
 * on "hero-headset" (6.x: snd_soc_jack / the same input switch). Mic detection (vendor: mic
 * bias via HTC RPC + microP 3-button ADC) is not done yet: SW_MICROPHONE_INSERT stays 0.
 * GB shim: platform device "hero-headset" with attribute "state" (h2w encoding) and a change
 * uevent per transition, read by the patched HeadsetObserver (gb/patches). */
static int jack;
module_param(jack, int, 0444);
MODULE_PARM_DESC(jack, "1 = 3.5 mm headset detection via the microP interrupt (M12 12e)");

#define MICROP_CMD_SET_INTERRUPT_CONTROL	0x40
#define MICROP_CMD_GET_INTERRUPT_STATUS	0x41
#define MICROP_CMD_CLEAR_INTERRUPT	0x42
#define MICROP_CMD_INTR_SETTING		0x66
#define MICROP_CMD_READ_PIN		0x68
#define MICROP_CFG_INTR			0x11
#define MICROP_INT_GPIO			0x01
#define HERO_GPIO_UP_INT_N		27	/* XE board (XA/XB: 94) */
#define JACK_PIN			17

/* A2 (7.3, 2026-11-27): a plug bounces for ~0.2 s (t1: inserted/removed/inserted within 220 ms, 3-7 interrupts
 * per plug), so the pins are read jack_debounce_ms after the LAST interrupt and only that state is reported. */
static unsigned int jack_debounce_ms = 200;
module_param(jack_debounce_ms, uint, 0644);
MODULE_PARM_DESC(jack_debounce_ms, "jack state settle time after the last microP interrupt (ms)");

static int mp_read(struct hero_microp *mp, u8 cmd, u8 *buf, int len)
{
	struct i2c_msg msg[2] = {
		{ .addr = mp->client->addr, .flags = 0, .len = 1, .buf = &cmd },
		{ .addr = mp->client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int i, ret = -EIO;

	for (i = 0; i < MICROP_RETRY; i++) {
		ret = i2c_transfer(mp->client->adapter, msg, 2);
		if (ret == 2)
			return 0;
		msleep(10);
	}
	return ret < 0 ? ret : -EIO;
}

static void jack_report(struct hero_microp *mp, int inserted)
{
	int state = inserted ? 2 : 0;	/* no mic detection yet: headphones */

	if (state == mp->jack_state)
		return;
	mp->jack_state = state;
	mp->jack_events++;
	dev_info(&mp->client->dev, "3.5 mm jack: %s\n", inserted ? "inserted" : "removed");
	input_report_switch(mp->jack_input, SW_HEADPHONE_INSERT, inserted);
	input_report_switch(mp->jack_input, SW_MICROPHONE_INSERT, 0);
	input_sync(mp->jack_input);
	kobject_uevent(&mp->jack_pdev->dev.kobj, KOBJ_CHANGE);
}

static int jack_read_pins(struct hero_microp *mp, int *inserted)
{
	u8 pins[6];
	int ret = mp_read(mp, MICROP_CMD_READ_PIN, pins, sizeof(pins));
	if (ret)
		return ret;
	*inserted = !(pins[1] & 0x01);
	return 0;
}

static void jack_work_fn(struct work_struct *work)
{
	struct hero_microp *mp = container_of(to_delayed_work(work), struct hero_microp, jack_work);
	int inserted = 0, ret;

	mutex_lock(&mp->lock);
	ret = jack_read_pins(mp, &inserted);
	mutex_unlock(&mp->lock);
	if (ret)
		mp->jack_errors++;
	else
		jack_report(mp, inserted);
}

static irqreturn_t jack_thread(int irq, void *data)
{
	struct hero_microp *mp = data;
	u8 st = 0, clr[2];
	int ret;

	mp->jack_irqs++;
	if (time_after(jiffies, mp->jack_window + HZ)) {
		mp->jack_window = jiffies;
		mp->jack_window_irqs = 0;
	}
	if (++mp->jack_window_irqs > 20) {	/* storm guard (M4 d5, M8 lesson) */
		dev_err(&mp->client->dev, "jack: interrupt storm, disabling\n");
		disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}
	msleep(100);	/* vendor hero_microp_intr_debounce */
	mutex_lock(&mp->lock);
	ret = mp_read(mp, MICROP_CMD_GET_INTERRUPT_STATUS, &st, 1);
	if (!ret) {
		clr[0] = MICROP_CMD_CLEAR_INTERRUPT;
		clr[1] = st;
		ret = mp_write(mp, clr, 2);
	}
	mutex_unlock(&mp->lock);
	if (ret) {
		mp->jack_errors++;
		return IRQ_HANDLED;
	}
	if (st & MICROP_INT_GPIO)	/* each bounce pushes the read further out */
		mod_delayed_work(system_wq, &mp->jack_work, msecs_to_jiffies(jack_debounce_ms));
	return IRQ_HANDLED;
}

static ssize_t jack_state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_microp *mp = dev_get_drvdata(dev);
	return sprintf(buf, "%d\n", mp->jack_state);
}
static DEVICE_ATTR(state, 0444, jack_state_show, NULL);

static ssize_t jack_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_microp *mp = dev_get_drvdata(dev);
	return sprintf(buf, "irq %d irqs %u events %u errors %u state %d\n", mp->jack_irq,
		       mp->jack_irqs, mp->jack_events, mp->jack_errors, mp->jack_state);
}
static DEVICE_ATTR(stats, 0444, jack_stats_show, NULL);

static int jack_init(struct hero_microp *mp)
{
	int ret, inserted = 0;

	mp->jack_pdev = platform_device_register_simple("hero-headset", -1, NULL, 0);
	if (IS_ERR(mp->jack_pdev))
		return PTR_ERR(mp->jack_pdev);
	dev_set_drvdata(&mp->jack_pdev->dev, mp);
	device_create_file(&mp->jack_pdev->dev, &dev_attr_state);
	device_create_file(&mp->jack_pdev->dev, &dev_attr_stats);

	mp->jack_input = input_allocate_device();
	if (!mp->jack_input)
		return -ENOMEM;
	mp->jack_input->name = "hero-headset";
	mp->jack_input->dev.parent = &mp->jack_pdev->dev;
	input_set_capability(mp->jack_input, EV_SW, SW_HEADPHONE_INSERT);
	input_set_capability(mp->jack_input, EV_SW, SW_MICROPHONE_INSERT);
	ret = input_register_device(mp->jack_input);
	if (ret) {
		input_free_device(mp->jack_input);
		mp->jack_input = NULL;
		return ret;
	}

	/* microP side: pin 17 as interrupt pin, mask 00 01 00, interrupt on any change */
	mutex_lock(&mp->lock);
	ret = MPW(mp, MICROP_CMD_PIN_CONFIG, JACK_PIN, MICROP_CFG_INTR);
	if (!ret)
		ret = MPW(mp, MICROP_CMD_INTR_SETTING, JACK_PIN, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x01);
	if (!ret)
		ret = jack_read_pins(mp, &inserted);
	mutex_unlock(&mp->lock);
	if (ret) {
		dev_err(&mp->client->dev, "jack: microP setup failed (%d)\n", ret);
		return ret;
	}
	mp->jack_state = -1;
	jack_report(mp, inserted);
	INIT_DELAYED_WORK(&mp->jack_work, jack_work_fn);

	ret = gpio_request(HERO_GPIO_UP_INT_N, "microp-int");
	if (!ret)
		ret = gpio_direction_input(HERO_GPIO_UP_INT_N);
	if (ret)
		return ret;
	mp->jack_irq = gpio_to_irq(HERO_GPIO_UP_INT_N);
	mp->jack_window = jiffies;
	ret = request_threaded_irq(mp->jack_irq, NULL, jack_thread, IRQF_TRIGGER_LOW | IRQF_ONESHOT,
				   "microp_intrrupt", mp);
	if (ret) {
		mp->jack_irq = 0;
		gpio_free(HERO_GPIO_UP_INT_N);
		return ret;
	}
	mutex_lock(&mp->lock);
	ret = MPW(mp, MICROP_CMD_SET_INTERRUPT_CONTROL, 1);
	mutex_unlock(&mp->lock);
	dev_info(&mp->client->dev, "jack: 3.5 mm detection on GPIO %d (irq %d), now %s (%d)\n",
		 HERO_GPIO_UP_INT_N, mp->jack_irq, inserted ? "inserted" : "empty", ret);
	return ret;
}

/* ---------------- M13 13a: ambient light sensor ----------------
 * Vendor 2.6.35 microp_i2c.c (lightsensor_*, microp_auto_backlight_function,
 * microp_i2c_auto_backlight_set_interrupt_mode) + board-hero.c pin "adc" (pin 24, MICROP_PIN_CONFIG_ADC,
 * levels): the microP samples the light sensor itself. The host writes the 10-entry level table
 * (ADC_TABLE 0x63, 10 big-endian u16), enables sampling with MISC1 (0x20) bit 0x04 (bit 0x08 = the
 * reset-button function, which the vendor always keeps set: microp_enable_reset_button = 1), and reads
 * READ_PIN (0x68, 6 bytes): [3] = level 0..9, [4..5] = ALS ADC value (big-endian). The microP raises
 * MICROP_INT_LIGHT_SENSOR (0x02) on level changes; with jack=1 the jack thread acknowledges it.
 * Interface: IIO device "hero-microp-als": in_illuminance_raw = the ADC value (no lux scale: the
 * vendor framework only used the level), attributes "level" (0..9) and "enable" (0/1, MISC1 bit 2).
 * Firmware 01 0F has FUNC_MICROP_EN_SPI_AUTO_BACKLIGHT (>= 0x0109) and PWM_AUTO (>= 0x0102).
 * 6.x mapping: an IIO light driver as an MFD cell of a microP core driver (LEDs, jack, ALS). */
static int light;
module_param(light, int, 0444);
MODULE_PARM_DESC(light, "1 = microP ambient light sensor as IIO hero-microp-als (M13 13a)");

#define MICROP_CMD_MISC1		0x20
#define MICROP_CMD_ADC_TABLE		0x63
#define MICROP_MISC1_ALS		0x04
#define MICROP_MISC1_RESET_BUTTON	0x08

static const u16 hero_als_levels[10] = { 0, 0, 0, 6, 24, 60, 425, 497, 569, 638 };	/* vendor pin 24 */

static int als_set_enable(struct hero_microp *mp, int on)
{
	u8 b[2] = { MICROP_CMD_MISC1, MICROP_MISC1_RESET_BUTTON | (on ? MICROP_MISC1_ALS : 0) };
	int ret = mp_write(mp, b, 2);

	if (!ret)
		mp->als_enabled = on;
	return ret;
}

static int als_read(struct hero_microp *mp, int *adc, int *level)
{
	u8 pins[6];
	int ret = mp_read(mp, MICROP_CMD_READ_PIN, pins, sizeof(pins));

	mp->als_reads++;
	if (ret) {
		mp->als_errors++;
		return ret;
	}
	*level = pins[3];
	*adc = pins[4] << 8 | pins[5];
	return 0;
}

static int als_read_raw(struct iio_dev *indio_dev, struct iio_chan_spec const *chan,
			int *val, int *val2, long mask)
{
	struct hero_microp *mp = *(struct hero_microp **)iio_priv(indio_dev);
	int adc = 0, level = 0, ret;

	if (mask != 0)
		return -EINVAL;
	mutex_lock(&mp->lock);
	ret = als_read(mp, &adc, &level);
	mutex_unlock(&mp->lock);
	if (ret)
		return ret;
	*val = adc;
	return IIO_VAL_INT;
}

static ssize_t als_level_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_microp *mp = *(struct hero_microp **)iio_priv(dev_to_iio_dev(dev));
	int adc = 0, level = 0, ret;

	mutex_lock(&mp->lock);
	ret = als_read(mp, &adc, &level);
	mutex_unlock(&mp->lock);
	return ret ? ret : sprintf(buf, "%d\n", level);
}

static ssize_t als_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_microp *mp = *(struct hero_microp **)iio_priv(dev_to_iio_dev(dev));

	return sprintf(buf, "%d\n", mp->als_enabled);
}

static ssize_t als_enable_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t len)
{
	struct hero_microp *mp = *(struct hero_microp **)iio_priv(dev_to_iio_dev(dev));
	unsigned long v;
	int ret;

	if (kstrtoul(buf, 0, &v) || v > 1)
		return -EINVAL;
	mutex_lock(&mp->lock);
	ret = als_set_enable(mp, v);
	mutex_unlock(&mp->lock);
	return ret ? ret : len;
}

static ssize_t als_stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_microp *mp = *(struct hero_microp **)iio_priv(dev_to_iio_dev(dev));

	return sprintf(buf, "enabled %d reads %u errors %u\n", mp->als_enabled, mp->als_reads, mp->als_errors);
}

static IIO_DEVICE_ATTR(level, S_IRUGO, als_level_show, NULL, 0);
static IIO_DEVICE_ATTR(enable, S_IRUGO | S_IWUSR, als_enable_show, als_enable_store, 0);
static IIO_DEVICE_ATTR(stats, S_IRUGO, als_stats_show, NULL, 0);
static struct attribute *als_attrs[] = {
	&iio_dev_attr_level.dev_attr.attr,
	&iio_dev_attr_enable.dev_attr.attr,
	&iio_dev_attr_stats.dev_attr.attr,
	NULL
};
static const struct attribute_group als_attr_group = { .attrs = als_attrs };
static const struct iio_info als_info = {
	.attrs = &als_attr_group,
	.read_raw = als_read_raw,
};
static const struct iio_chan_spec als_channels[] = {
	{ .type = IIO_LIGHT, .indexed = 1, .channel = 0, .info_mask_separate = BIT(IIO_CHAN_INFO_RAW) },
};

static int als_init(struct hero_microp *mp)
{
	u8 b[21];
	int i, ret, adc = 0, level = 0;
	struct iio_dev *indio_dev;

	b[0] = MICROP_CMD_ADC_TABLE;
	for (i = 0; i < 10; i++) {
		b[1 + 2 * i] = hero_als_levels[i] >> 8;
		b[2 + 2 * i] = hero_als_levels[i] & 0xff;
	}
	mutex_lock(&mp->lock);
	ret = mp_write(mp, b, sizeof(b));
	if (!ret)
		ret = als_set_enable(mp, 1);
	if (!ret) {
		msleep(100);
		ret = als_read(mp, &adc, &level);
	}
	mutex_unlock(&mp->lock);
	if (ret)
		return ret;

	indio_dev = iio_device_alloc(&mp->client->dev, sizeof(mp));
	if (!indio_dev)
		return -ENOMEM;
	*(struct hero_microp **)iio_priv(indio_dev) = mp;
	indio_dev->dev.parent = &mp->client->dev;
	indio_dev->name = "hero-microp-als";
	indio_dev->channels = als_channels;
	indio_dev->num_channels = ARRAY_SIZE(als_channels);
	indio_dev->info = &als_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	ret = iio_device_register(indio_dev);
	if (ret) {
		iio_device_free(indio_dev);
		return ret;
	}
	mp->als = indio_dev;
	dev_info(&mp->client->dev, "light sensor: ADC 0x%04x level %d (IIO hero-microp-als)\n", adc, level);
	return 0;
}

static int hero_microp_probe(struct i2c_client *client)
{
	struct hero_microp *mp;
	u8 reg = MICROP_CMD_VERSION, ver[2] = { 0, 0 };
	struct i2c_msg msg[2] = {
		{ .addr = client->addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 2, .buf = ver },
	};
	int i, ret = -EIO;

	for (i = 0; i < MICROP_RETRY && ret != 2; i++) {
		ret = i2c_transfer(client->adapter, msg, 2);
		if (ret != 2)
			msleep(10);
	}
	if (ret != 2) {
		dev_err(&client->dev, "no version answer (%d)\n", ret);
		return -ENODEV;
	}
	dev_info(&client->dev, "microp version [%02X][%02X]\n", ver[0], ver[1]);
	if (ver[0] != 0x01 || ver[1] != 0x0f) {
		dev_err(&client->dev, "register values are for firmware [01][0F] only: not touching it\n");
		return -ENODEV;
	}
	mp = kzalloc(sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;
	mp->client = client;
	mutex_init(&mp->lock);
	i2c_set_clientdata(client, mp);

	mutex_lock(&mp->lock);
	ret = mp_config(mp);
	mutex_unlock(&mp->lock);
	if (ret) {
		dev_err(&client->dev, "LED pin config failed (%d)\n", ret);
		goto err;
	}
	for (i = 0; i < L_NUM; i++) {
		struct hero_led *l = &mp->led[i];

		l->mp = mp;
		l->idx = i;
		INIT_WORK(&l->work, hero_led_work);
		l->cdev.name = hero_leds[i].name;
		l->cdev.max_brightness = hero_leds[i].max;
		l->cdev.brightness = 0;
		l->cdev.brightness_set = hero_led_set;
		ret = led_classdev_register(&client->dev, &l->cdev);
		if (ret) {
			while (--i >= 0) {
				led_classdev_unregister(&mp->led[i].cdev);
				cancel_work_sync(&mp->led[i].work);
			}
			goto err;
		}
	}
	dev_info(&client->dev, "LEDs: green (pin 3), amber (5), button-backlight (7), jogball-backlight (10)\n");
	if (jack) {
		ret = jack_init(mp);
		if (ret)
			dev_err(&client->dev, "jack detection off (%d)\n", ret);
	}
	if (light) {
		ret = als_init(mp);
		if (ret)
			dev_err(&client->dev, "light sensor off (%d)\n", ret);
	}
	return 0;
err:
	kfree(mp);
	return ret;
}

static void hero_microp_remove(struct i2c_client *client)
{
	struct hero_microp *mp = i2c_get_clientdata(client);
	int i;

	if (mp->jack_irq > 0) {
		free_irq(mp->jack_irq, mp);
		cancel_delayed_work_sync(&mp->jack_work);
	}
	if (mp->als) {
		iio_device_unregister(mp->als);
		iio_device_free(mp->als);
	}
	for (i = 0; i < L_NUM; i++) {
		led_classdev_unregister(&mp->led[i].cdev);
		cancel_work_sync(&mp->led[i].work);
	}
	kfree(mp);
}

/* M9 9e: every microP LED off across suspend (synchronous, before the I2C adapter suspends: the LED
 * devices are children of this client), back to its class brightness on resume */
#ifdef CONFIG_PM_SLEEP
static int hero_microp_suspend(struct device *dev)
{
	struct hero_microp *mp = i2c_get_clientdata(to_i2c_client(dev));
	int i;

	for (i = 0; i < L_NUM; i++)
		cancel_work_sync(&mp->led[i].work);
	mutex_lock(&mp->lock);
	for (i = 0; i < L_NUM; i++)
		mp_set(mp, i, LED_OFF);
	mutex_unlock(&mp->lock);
	return 0;
}

static int hero_microp_resume(struct device *dev)
{
	struct hero_microp *mp = i2c_get_clientdata(to_i2c_client(dev));
	int i;

	mutex_lock(&mp->lock);
	for (i = 0; i < L_NUM; i++)
		if (mp->led[i].cdev.brightness)
			mp_set(mp, i, mp->led[i].cdev.brightness);
	mutex_unlock(&mp->lock);
	return 0;
}
#endif
static SIMPLE_DEV_PM_OPS(hero_microp_pm, hero_microp_suspend, hero_microp_resume);

static const struct i2c_device_id hero_microp_id[] = {
	{ "hero-microp-leds", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hero_microp_id);

static struct i2c_driver hero_microp_driver = {
	.probe		= hero_microp_probe,
	.remove		= hero_microp_remove,
	.id_table	= hero_microp_id,
	.driver		= { .name = "hero-microp-leds", .owner = THIS_MODULE, .pm = &hero_microp_pm },
};
module_i2c_driver(hero_microp_driver);

MODULE_DESCRIPTION("HTC Hero microP LEDs, 3.5 mm jack detect and light sensor (vendor register values, firmware 01 0F)");
MODULE_LICENSE("GPL");
