// SPDX-License-Identifier: GPL-2.0-only
/*
 * arch/arm/mach-msm7x00/hero_cam.c - HTC Hero camera power-up and sensor probe (hero-art stage 15, K0)
 *
 * The first step of the camera port: power the Micron MT9P012 (5 MP, I2C 0x36 on the shared bus) the way the
 * vendor 2.6.35 kernel does at boot (drivers/media/video/msm/mt9p012_fox.c mt9p012_sensor_probe +
 * msm_io7x.c msm_camio_probe_on, board-hero.c camera_on_gpio_table), read its model id (register 0x0000,
 * 0x2801 expected), and power it off again. No ADSP/VFE yet.
 *
 * Sequence (vendor order): camera pins 0-15 to function 1 (DAT0-11, PCLK, HSYNC, VSYNC inputs, MCLK output)
 * through the modem's TLMM call; vfe_clk on at 24 MHz (the sensor's MCLK); reset GPIO 92 high 5 ms, low
 * 5 ms, high, 20 ms; soft reset (0x301A = 0x10CD); 66 ms; read 0x0000. Off: reset low, VCM power-down
 * low, pins back to the vendor "off" table (function 0 outputs), vfe_clk off.
 *
 * With CONFIG_HERO_MSM_CAMERA it also registers the vendor driver's "msm_camera_mt9p012" device (K2).
 *
 * hero_cam.probe=1 on the cmdline runs it once at boot; chip_id (read only) holds the result (0 = not run,
 * 0xffff = I2C failed). Writing 1 to /sys/module/hero_cam/parameters/reprobe runs it again.
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/i2c.h>
#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/mutex.h>

#include <linux/hero_pcom.h>

#define MT9P012_REG_MODEL_ID	0x0000
#define MT9P012_MODEL_ID	0x2801
#define MT9P012_REG_RESET	0x301A
#define MT9P012_MCLK_HZ		24000000

static bool probe_at_boot;
module_param_named(probe, probe_at_boot, bool, 0444);
MODULE_PARM_DESC(probe, "power the camera sensor at boot and read its model id (K0)");
static int chip_id;
module_param(chip_id, int, 0444);

struct hero_cam {
	struct device *dev;
	struct i2c_adapter *adap;
	u16 addr;
	struct clk *vfe_clk;
	struct gpio_desc *reset, *vcm_pwd;
	struct mutex lock;
};
static struct hero_cam *the_cam;

static void cam_pins(bool on)
{
	int g;

	for (g = 0; g <= 15; g++) {
		unsigned int cfg;

		if (!on)
			cfg = PCOM_GPIO_CFG(g, 0, PCOM_GPIO_OUTPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_4MA);
		else if (g == 15)	/* MCLK */
			cfg = PCOM_GPIO_CFG(g, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_DOWN, PCOM_GPIO_16MA);
		else			/* DAT0-11, PCLK (12, 16 mA), HSYNC, VSYNC */
			cfg = PCOM_GPIO_CFG(g, 1, PCOM_GPIO_INPUT, PCOM_GPIO_PULL_DOWN,
					    g == 12 ? PCOM_GPIO_16MA : PCOM_GPIO_2MA);
		msm_gpio_tlmm_config(cfg);
	}
}

static int cam_read16(struct hero_cam *c, u16 reg, u16 *val)
{
	u8 a[2] = { reg >> 8, reg & 0xff }, d[2];
	struct i2c_msg msgs[2] = {
		{ .addr = c->addr, .flags = 0, .len = 2, .buf = a },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = 2, .buf = d },
	};
	int rc = i2c_transfer(c->adap, msgs, 2);

	if (rc != 2)
		return rc < 0 ? rc : -EIO;
	*val = (d[0] << 8) | d[1];
	return 0;
}

static int cam_write16(struct hero_cam *c, u16 reg, u16 val)
{
	u8 b[4] = { reg >> 8, reg & 0xff, val >> 8, val & 0xff };
	struct i2c_msg msg = { .addr = c->addr, .flags = 0, .len = 4, .buf = b };
	int rc = i2c_transfer(c->adap, &msg, 1);

	return rc == 1 ? 0 : (rc < 0 ? rc : -EIO);
}

static void cam_power_off(struct hero_cam *c)
{
	/* reset stays HIGH: since HTC's "update 20100111" the sensor's open (mt9p012_sensor_open_init) no longer
	 * resets it and relies on the boot probe having left it out of reset; holding reset low here made every
	 * later open fail at its first register write (s15-k2b) */
	gpiod_set_value(c->reset, 1);
	if (c->vcm_pwd)
		gpiod_set_value(c->vcm_pwd, 0);
	cam_pins(false);
	clk_disable_unprepare(c->vfe_clk);
}

static int cam_probe_sensor(struct hero_cam *c)
{
	u16 id = 0xffff;
	int rc;

	mutex_lock(&c->lock);
	cam_pins(true);
	rc = clk_set_rate(c->vfe_clk, MT9P012_MCLK_HZ);
	if (rc)
		dev_warn(c->dev, "vfe_clk 24 MHz: %d (rate %lu)\n", rc, clk_get_rate(c->vfe_clk));
	rc = clk_prepare_enable(c->vfe_clk);
	if (rc) {
		dev_err(c->dev, "vfe_clk on: %d\n", rc);
		cam_pins(false);
		goto out;
	}
	mdelay(2);
	gpiod_set_value(c->reset, 1);
	mdelay(5);
	gpiod_set_value(c->reset, 0);
	mdelay(5);
	gpiod_set_value(c->reset, 1);
	mdelay(20);
	rc = cam_write16(c, MT9P012_REG_RESET, 0x10CC | 0x0001);
	if (rc)
		dev_err(c->dev, "soft reset write: %d\n", rc);
	mdelay(66);
	rc = cam_read16(c, MT9P012_REG_MODEL_ID, &id);
	if (rc) {
		dev_err(c->dev, "model id read: %d\n", rc);
		id = 0xffff;
	}
	cam_power_off(c);
	chip_id = id;
	dev_info(c->dev, "MT9P012 model id 0x%04x (%s), vfe_clk %lu Hz\n", id,
		 id == MT9P012_MODEL_ID ? "ok" : "unexpected", clk_get_rate(c->vfe_clk));
	rc = id == MT9P012_MODEL_ID ? 0 : -ENODEV;
out:
	mutex_unlock(&c->lock);
	return rc;
}

/*
 * af_scan (s15-k2: the AF actuator at 0x0c did not answer): power the sensor as cam_probe_sensor does, then list
 * which 7-bit I2C addresses ACK a 1-byte read, with the VCM power-down pin low and then high. Addresses of the
 * bus's known devices (touch 0x20, compass 0x1c, accelerometer 0x38, microP 0x66) are skipped.
 */
static void cam_scan(struct hero_cam *c, const char *tag)
{
	char line[160];
	int a, n = 0;

	line[0] = 0;
	for (a = 0x08; a < 0x78; a++) {
		u8 b;
		struct i2c_msg m = { .addr = a, .flags = I2C_M_RD, .len = 1, .buf = &b };

		if (a == 0x1c || a == 0x20 || a == 0x38 || a == 0x66)
			continue;
		if (i2c_transfer(c->adap, &m, 1) == 1)
			n += scnprintf(line + n, sizeof(line) - n, " 0x%02x", a);
	}
	dev_info(c->dev, "af_scan %s: ACK from%s\n", tag, n ? line : " none");
}

static int af_scan_set(const char *val, const struct kernel_param *kp)
{
	struct hero_cam *c = the_cam;

	if (!c)
		return -ENODEV;
	mutex_lock(&c->lock);
	cam_pins(true);
	clk_set_rate(c->vfe_clk, MT9P012_MCLK_HZ);
	if (clk_prepare_enable(c->vfe_clk)) {
		cam_pins(false);
		mutex_unlock(&c->lock);
		return -EIO;
	}
	mdelay(2);
	gpiod_set_value(c->reset, 1);
	mdelay(5);
	gpiod_set_value(c->reset, 0);
	mdelay(5);
	gpiod_set_value(c->reset, 1);
	mdelay(20);
	cam_write16(c, MT9P012_REG_RESET, 0x10CC | 0x0001);
	mdelay(66);
	cam_write16(c, MT9P012_REG_RESET, 0x10CC);	/* streaming off, parallel on (vendor open sequence) */
	mdelay(5);
	cam_scan(c, "vcm-pwd low");
	if (c->vcm_pwd) {
		gpiod_set_value(c->vcm_pwd, 1);
		mdelay(20);
		dev_info(c->dev, "af_scan: GPIO 91 driven high, reads back %d\n", gpiod_get_raw_value(c->vcm_pwd));
		cam_scan(c, "vcm-pwd high, 20 ms");
		mdelay(200);
		cam_scan(c, "vcm-pwd high, 220 ms");
		/* in case HBOOT left the pin on another TLMM function: GPIO (func 0) output, then high again */
		msm_gpio_tlmm_config(PCOM_GPIO_CFG(91, 0, PCOM_GPIO_OUTPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_2MA));
		gpiod_set_value(c->vcm_pwd, 0);
		mdelay(5);
		gpiod_set_value(c->vcm_pwd, 1);
		mdelay(50);
		dev_info(c->dev, "af_scan: after TLMM func 0, GPIO 91 reads back %d\n",
			 gpiod_get_raw_value(c->vcm_pwd));
		cam_scan(c, "vcm-pwd high after TLMM, 50 ms");
		gpiod_set_value(c->vcm_pwd, 0);
	} else {
		dev_info(c->dev, "af_scan: no vcm-pwd gpio\n");
	}
	cam_power_off(c);
	mutex_unlock(&c->lock);
	return 0;
}
static const struct kernel_param_ops af_scan_ops = { .set = af_scan_set };
module_param_cb(af_scan, &af_scan_ops, NULL, 0200);

static int reprobe_set(const char *val, const struct kernel_param *kp)
{
	if (!the_cam)
		return -ENODEV;
	cam_probe_sensor(the_cam);
	return 0;
}
static const struct kernel_param_ops reprobe_ops = { .set = reprobe_set };
module_param_cb(reprobe, &reprobe_ops, NULL, 0200);

#if IS_ENABLED(CONFIG_HERO_MSM_CAMERA)
/*
 * K2: the vendor msm camera driver (msm_camera.c + mt9p012_fox.c) binds to a "msm_camera_mt9p012" platform
 * device whose platform data is the board's sensor info (vendor board-hero.c). The pins go through cam_pins();
 * the sensor driver's gpio_request/gpio_direction_output on the vendor GPIO numbers end in hero_cam_gpio_set().
 */
#include <linux/sizes.h>
#include "hero_compat.h"

#define HERO_GPIO_VCM_PWDN	91
#define HERO_GPIO_CAM_RST_N	92
#define HERO_CAM_PWDN		107	/* in the vendor sensor info, unused by mt9p012_fox.c */

int hero_cam_gpio_set(unsigned int gpio, int value)
{
	struct hero_cam *c = the_cam;

	if (!c)
		return -ENODEV;
	if (gpio == HERO_GPIO_CAM_RST_N) {
		gpiod_set_value(c->reset, value);
	} else if (gpio == HERO_GPIO_VCM_PWDN && c->vcm_pwd) {
		gpiod_set_value(c->vcm_pwd, value);
		dev_info(c->dev, "VCM power-down pin %d -> %d\n", gpio, value);
	} else {
		dev_warn(c->dev, "gpio %d -> %d: not a camera pin\n", gpio, value);
		return -EINVAL;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(hero_cam_gpio_set);

static void hero_camera_gpio_on(void)
{
	cam_pins(true);
}

static void hero_camera_gpio_off(void)
{
	cam_pins(false);
}

static struct msm_camera_device_platform_data hero_camdev = {
	.camera_gpio_on = hero_camera_gpio_on,
	.camera_gpio_off = hero_camera_gpio_off,
	.ioext = {
		.mdcphy = 0xaa500000, .mdcsz = SZ_4K,	/* MSM_MDC_PHYS (CAMIF_CFG at +0; vendor mapped 1 MB) */
		.appphy = 0xa8600000, .appsz = SZ_4K,	/* MSM_CLK_CTL_PHYS/SIZE (VFE/AXI resets) */
	},
};

static struct msm_camera_sensor_info hero_mt9p012 = {
	.sensor_name = "mt9p012",
	.sensor_reset = HERO_GPIO_CAM_RST_N,
	.sensor_pwd = HERO_CAM_PWDN,
	.vcm_pwd = HERO_GPIO_VCM_PWDN,
	.pdata = &hero_camdev,
};

static void hero_cam_add_sensor_device(struct device *dev)
{
	struct platform_device *pd;

	pd = platform_device_register_data(dev, "msm_camera_mt9p012", -1, &hero_mt9p012,
					   sizeof(hero_mt9p012));
	if (IS_ERR(pd))
		dev_err(dev, "msm_camera_mt9p012 device: %ld\n", PTR_ERR(pd));
}
#else
static inline void hero_cam_add_sensor_device(struct device *dev) { }
#endif

static int hero_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *bus;
	struct hero_cam *c;
	u32 addr = 0x36;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	mutex_init(&c->lock);
	of_property_read_u32(dev->of_node, "htc,sensor-addr", &addr);
	c->addr = addr;
	bus = of_parse_phandle(dev->of_node, "htc,i2c-bus", 0);
	if (!bus)
		return dev_err_probe(dev, -EINVAL, "no htc,i2c-bus\n");
	c->adap = of_get_i2c_adapter_by_node(bus);
	of_node_put(bus);
	if (!c->adap)
		return -EPROBE_DEFER;
	c->vfe_clk = devm_clk_get(dev, "vfe");
	if (IS_ERR(c->vfe_clk)) {
		i2c_put_adapter(c->adap);
		return dev_err_probe(dev, PTR_ERR(c->vfe_clk), "vfe clock\n");
	}
	/* outputs start low: sensor held in reset, VCM powered down */
	c->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(c->reset)) {
		i2c_put_adapter(c->adap);
		return dev_err_probe(dev, PTR_ERR(c->reset), "reset gpio\n");
	}
	c->vcm_pwd = devm_gpiod_get_optional(dev, "vcm-pwd", GPIOD_OUT_LOW);
	if (IS_ERR(c->vcm_pwd)) {
		dev_warn(dev, "vcm-pwd gpio: %ld\n", PTR_ERR(c->vcm_pwd));
		c->vcm_pwd = NULL;
	}
	platform_set_drvdata(pdev, c);
	the_cam = c;
	dev_info(dev, "camera: MT9P012 at 0x%02x on %s, VCM pin %s%s\n", c->addr, dev_name(&c->adap->dev),
		 c->vcm_pwd ? "yes" : "NO",
		 probe_at_boot ? ", probing" : " (hero_cam.probe=1 to probe)");
	if (probe_at_boot)
		cam_probe_sensor(c);
	hero_cam_add_sensor_device(dev);
	return 0;
}

static void hero_cam_remove(struct platform_device *pdev)
{
	struct hero_cam *c = platform_get_drvdata(pdev);

	the_cam = NULL;
	i2c_put_adapter(c->adap);
}

static const struct of_device_id hero_cam_of_match[] = {
	{ .compatible = "htc,hero-camera" },
	{ }
};
MODULE_DEVICE_TABLE(of, hero_cam_of_match);

static struct platform_driver hero_cam_driver = {
	.probe = hero_cam_probe,
	.remove = hero_cam_remove,
	.driver = {
		.name = "hero_cam",
		.of_match_table = hero_cam_of_match,
	},
};
module_platform_driver(hero_cam_driver);

MODULE_DESCRIPTION("HTC Hero camera power-up and MT9P012 probe");
MODULE_LICENSE("GPL");
