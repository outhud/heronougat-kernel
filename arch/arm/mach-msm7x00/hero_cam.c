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
	gpiod_set_value(c->reset, 0);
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

static int reprobe_set(const char *val, const struct kernel_param *kp)
{
	if (!the_cam)
		return -ENODEV;
	cam_probe_sensor(the_cam);
	return 0;
}
static const struct kernel_param_ops reprobe_ops = { .set = reprobe_set };
module_param_cb(reprobe, &reprobe_ops, NULL, 0200);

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
	if (IS_ERR(c->vcm_pwd))
		c->vcm_pwd = NULL;
	platform_set_drvdata(pdev, c);
	the_cam = c;
	dev_info(dev, "camera: MT9P012 at 0x%02x on %s%s\n", c->addr, dev_name(&c->adap->dev),
		 probe_at_boot ? ", probing" : " (hero_cam.probe=1 to probe)");
	if (probe_at_boot)
		cam_probe_sensor(c);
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
