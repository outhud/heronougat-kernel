/* drivers/input/touchscreen/hero_synaptics_rmi.c
 *
 * HTC Hero Synaptics RMI touchscreen (I2C 0x20, ATT_N = GPIO 90) for 3.4, M8 8c.
 *
 * Ported from the vendor 2.6.35 drivers/input/touchscreen/synaptics_i2c_rmi.c (Google, 2007):
 * the same register sequence (reset, version/property reads, page 0x10 sensor properties and maxima,
 * "No Clip Z", sensitivity adjust, page 0x04 normal operation at 80 reports/s, abs interrupt enable),
 * the same 13/15-byte report decode, FLIP/SWAP and snap-to-inactive-edge maths, so positions and
 * axis ranges are the ones 2.6.35 reports on this phone (x 40..3435, y 31..5297).
 *
 * Changed for mainline 3.4:
 *  - multitouch protocol B (input_mt slots, 2 contacts) with single-touch pointer emulation, instead
 *    of the vendor's type A + ABS_HAT0X/Y + BTN_2;
 *  - a threaded, ONESHOT, level-low interrupt (the trigger 2.6.35 programs for GPIO 90: TLMM bank 3
 *    INT_EDGE bit 22 clear, INT_POS bit 22 clear), instead of disable_irq_nosync + a workqueue. The
 *    trigger is always passed explicitly: msmgpio installs handle_edge_irq and leaves the line in
 *    whatever mode it was, so a flagless request of a level-asserted line storms (M4 d5);
 *  - every I2C read is bounded (3 tries), and a storm guard: after 20 consecutive failed reports, or
 *    more than 400 interrupts in one second, the IRQ is disabled for 1 s (rate-limited log);
 *  - no earlysuspend, no wakelocks, no duplicate filter (the input core drops repeated values).
 *
 * GPL v2 (Google / HTC original).
 */
#include <linux/module.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/input/hero_synaptics_rmi.h>

#define RMI_SLOTS		2
#define RMI_READ_TRIES		3
#define RMI_FAIL_LIMIT		20	/* consecutive failed reports before backing off */
#define RMI_IRQ_PER_SEC_LIMIT	400	/* 80 reports/s nominal */
#define RMI_BACKOFF_MS		1000

/* M11: Gingerbread's InputReader knows only multitouch protocol A (no slots).  mtproto=a (at boot) reports
 * each contact followed by SYN_MT_REPORT, plus the same single-touch pointer; default b = protocol B. */
static char mtproto = 'b';
static int __init rmi_mtproto_setup(char *s) { if (s && (*s == 'a' || *s == 'b')) mtproto = *s; return 1; }
__setup("hero_synaptics_rmi.mtproto=", rmi_mtproto_setup);

struct hero_rmi {
	struct i2c_client *client;
	struct input_dev *input;
	const struct hero_rmi_platform_data *pdata;
	bool has_relative_report;
	u16 max[2];
	int snap_state[2][2];
	int snap_down_on[2], snap_down_off[2], snap_up_on[2], snap_up_off[2];
	int snap_down[2], snap_up[2];
	unsigned int flags;
	int bad_reads;
	unsigned int fail_run;		/* consecutive failed reports */
	unsigned int irq_count;		/* in the current one-second window */
	unsigned long irq_window;
	unsigned long n_reports, n_fail, n_backoff;
	struct delayed_work reenable;
};

static int rmi_w(struct hero_rmi *ts, u8 reg, u8 val)
{
	int i, ret = -EIO;

	for (i = 0; i < RMI_READ_TRIES; i++) {
		ret = i2c_smbus_write_byte_data(ts->client, reg, val);
		if (ret >= 0)
			return 0;
	}
	return ret;
}

static int rmi_init_panel(struct hero_rmi *ts)
{
	int ret = rmi_w(ts, 0xff, 0x10);		/* page select = 0x10 */

	if (ret < 0) {
		dev_err(&ts->client->dev, "page select 0x10 failed\n");
	} else {
		if (rmi_w(ts, 0x41, 0x04) < 0)		/* "No Clip Z" */
			dev_err(&ts->client->dev, "No Clip Z failed\n");
		if (rmi_w(ts, 0x44, ts->pdata->sensitivity_adjust) < 0)
			dev_err(&ts->client->dev, "sensitivity adjust failed\n");
	}
	ret = rmi_w(ts, 0xff, 0x04);			/* page select = 0x04 */
	if (ret < 0)
		dev_err(&ts->client->dev, "page select 0x04 failed\n");
	ret = rmi_w(ts, 0xf0, 0x81);			/* normal operation, 80 reports/s */
	if (ret < 0)
		dev_err(&ts->client->dev, "normal operation write failed\n");
	return ret;
}

static void rmi_report(struct hero_rmi *ts, const u8 *buf)
{
	struct input_dev *in = ts->input;
	int pos[2][2], f, a, base = 2;
	int z = buf[1], w = buf[0] >> 4, finger = buf[0] & 7;
	bool f2 = finger > 1 && finger != 7;

	for (f = 0; f < 2; f++) {
		unsigned int flip = HERO_RMI_FLIP_X;

		for (a = 0; a < 2; a++) {
			int p = buf[base + 1] | (u16)(buf[base] & 0x1f) << 8;

			if (ts->flags & flip)
				p = ts->max[a] - p;
			if (ts->flags & HERO_RMI_SNAP_TO_INACTIVE_EDGE) {
				if (ts->snap_state[f][a]) {
					if (p <= ts->snap_down_off[a])
						p = ts->snap_down[a];
					else if (p >= ts->snap_up_off[a])
						p = ts->snap_up[a];
					else
						ts->snap_state[f][a] = 0;
				} else {
					if (p <= ts->snap_down_on[a]) {
						p = ts->snap_down[a];
						ts->snap_state[f][a] = 1;
					} else if (p >= ts->snap_up_on[a]) {
						p = ts->snap_up[a];
						ts->snap_state[f][a] = 1;
					}
				}
			}
			pos[f][a] = p;
			base += 2;
			flip <<= 1;
		}
		base += 2;
		if (ts->flags & HERO_RMI_SWAP_XY)
			swap(pos[f][0], pos[f][1]);
	}

	if (mtproto == 'a') {
		int n = 0;

		for (f = 0; f < RMI_SLOTS; f++) {
			if (!(f == 0 ? finger != 0 : f2))
				continue;
			input_report_abs(in, ABS_MT_TOUCH_MAJOR, z ? z : 1);
			input_report_abs(in, ABS_MT_WIDTH_MAJOR, w);
			input_report_abs(in, ABS_MT_POSITION_X, pos[f][0]);
			input_report_abs(in, ABS_MT_POSITION_Y, pos[f][1]);
			input_mt_sync(in);
			n++;
		}
		if (!n)
			input_mt_sync(in);	/* all contacts up */
		input_report_key(in, BTN_TOUCH, finger != 0);
		if (finger) {
			input_report_abs(in, ABS_X, pos[0][0]);
			input_report_abs(in, ABS_Y, pos[0][1]);
		}
		input_report_abs(in, ABS_PRESSURE, finger ? z : 0);
		input_report_abs(in, ABS_TOOL_WIDTH, finger ? w : 0);
		input_sync(in);
		ts->n_reports++;
		return;
	}

	/* slot 0 = the controller's first finger, slot 1 = its second (no hardware tracking ids) */
	for (f = 0; f < RMI_SLOTS; f++) {
		bool on = f == 0 ? finger != 0 : f2;

		input_mt_slot(in, f);
		input_mt_report_slot_state(in, MT_TOOL_FINGER, on);
		if (!on)
			continue;
		input_report_abs(in, ABS_MT_POSITION_X, pos[f][0]);
		input_report_abs(in, ABS_MT_POSITION_Y, pos[f][1]);
		input_report_abs(in, ABS_MT_PRESSURE, z);
		input_report_abs(in, ABS_MT_TOUCH_MAJOR, z);
		input_report_abs(in, ABS_MT_WIDTH_MAJOR, w);
	}
	input_mt_report_pointer_emulation(in, true);
	input_report_abs(in, ABS_TOOL_WIDTH, finger ? w : 0);
	input_sync(in);
	ts->n_reports++;
}

static void rmi_backoff(struct hero_rmi *ts, const char *why)
{
	ts->n_backoff++;
	if (printk_ratelimit())
		dev_warn(&ts->client->dev, "%s: IRQ off for %d ms (reports %lu, failed %lu, backoffs %lu)\n",
			 why, RMI_BACKOFF_MS, ts->n_reports, ts->n_fail, ts->n_backoff);
	disable_irq_nosync(ts->client->irq);
	schedule_delayed_work(&ts->reenable, msecs_to_jiffies(RMI_BACKOFF_MS));
}

static void rmi_reenable(struct work_struct *work)
{
	struct hero_rmi *ts = container_of(work, struct hero_rmi, reenable.work);

	ts->fail_run = 0;
	ts->irq_count = 0;
	ts->irq_window = jiffies;
	enable_irq(ts->client->irq);
}

static irqreturn_t rmi_irq_thread(int irq, void *dev_id)
{
	struct hero_rmi *ts = dev_id;
	u8 start = 0, buf[15];
	int len = ts->has_relative_report ? 15 : 13, i, ret = -EIO;
	struct i2c_msg msg[2] = {
		{ .addr = ts->client->addr, .flags = 0, .len = 1, .buf = &start },
		{ .addr = ts->client->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};

	if (time_after(jiffies, ts->irq_window + HZ)) {
		ts->irq_window = jiffies;
		ts->irq_count = 0;
	}
	if (++ts->irq_count > RMI_IRQ_PER_SEC_LIMIT) {
		rmi_backoff(ts, "interrupt storm");
		return IRQ_HANDLED;
	}

	for (i = 0; i < RMI_READ_TRIES; i++) {
		ret = i2c_transfer(ts->client->adapter, msg, 2);
		if (ret == 2)
			break;
	}
	if (ret != 2) {
		ts->n_fail++;
		if (++ts->fail_run >= RMI_FAIL_LIMIT)
			rmi_backoff(ts, "i2c read failing");
		return IRQ_HANDLED;
	}
	if ((buf[len - 1] & 0xc0) != 0x40) {		/* vendor sanity check of the status byte */
		ts->n_fail++;
		if (printk_ratelimit())
			dev_warn(&ts->client->dev, "bad read %02x %02x %02x %02x .. status %02x\n",
				 buf[0], buf[1], buf[2], buf[3], buf[len - 1]);
		if (ts->bad_reads++)
			rmi_init_panel(ts);		/* vendor: re-init on the second bad read in a row */
		if (++ts->fail_run >= RMI_FAIL_LIMIT)
			rmi_backoff(ts, "bad reports");
		return IRQ_HANDLED;
	}
	ts->bad_reads = 0;
	ts->fail_run = 0;
	if (buf[len - 1] & 1)				/* vendor: bit 0 = absolute data present */
		rmi_report(ts, buf);
	return IRQ_HANDLED;
}

static ssize_t rmi_stats_show(struct device *dev, struct device_attribute *attr, char *b)
{
	struct hero_rmi *ts = i2c_get_clientdata(to_i2c_client(dev));

	return sprintf(b, "reports %lu failed %lu backoffs %lu\n", ts->n_reports, ts->n_fail, ts->n_backoff);
}
static DEVICE_ATTR(stats, 0444, rmi_stats_show, NULL);

static void rmi_power(const struct hero_rmi_platform_data *pd, int on)
{
	if (on) {	/* vendor hero_ts_power(1) */
		gpio_set_value(pd->gpio_power, 1);
		msleep(250);
		gpio_set_value(pd->gpio_level_shift, 1);
		msleep(2);
	} else {
		gpio_set_value(pd->gpio_level_shift, 0);
		udelay(50);
		gpio_set_value(pd->gpio_power, 0);
	}
}

static int hero_rmi_probe(struct i2c_client *client)
{
	const struct hero_rmi_platform_data *pd = client->dev.platform_data;
	struct hero_rmi *ts;
	struct input_dev *in;
	u8 r0 = 0xe0, e0[8];
	struct i2c_msg msg[2] = {
		{ .addr = client->addr, .flags = 0, .len = 1, .buf = &r0 },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = 8, .buf = e0 },
	};
	int ret, retry, max_x, max_y;
	int in_l, in_r, in_t, in_b, sl_on, sl_off, sr_on, sr_off, st_on, st_off, sb_on, sb_off;
	bool swapxy;

	if (!pd || !client->irq)
		return -EINVAL;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;
	ts = kzalloc(sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->client = client;
	ts->pdata = pd;
	ts->flags = pd->flags;
	INIT_DELAYED_WORK(&ts->reenable, rmi_reenable);
	i2c_set_clientdata(client, ts);

	ret = gpio_request_one(pd->gpio_power, GPIOF_OUT_INIT_HIGH, "tp_en");
	if (ret)
		goto err_free;
	ret = gpio_request_one(pd->gpio_level_shift, GPIOF_OUT_INIT_LOW, "tp_ls_en");
	if (ret)
		goto err_gpio1;
	rmi_power(pd, 1);

	if (i2c_smbus_write_byte_data(client, 0xf4, 0x01) < 0)	/* device command = reset */
		dev_err(&client->dev, "reset command failed\n");
	for (retry = 10; retry > 0; retry--) {			/* vendor: 10 x 100 ms */
		ret = i2c_smbus_read_byte_data(client, 0xe4);
		if (ret >= 0)
			break;
		msleep(100);
	}
	if (ret < 0) {
		dev_err(&client->dev, "no answer after reset\n");
		goto err_detect;
	}
	dev_info(&client->dev, "Product Major Version %x\n", ret);
	ret = i2c_smbus_read_byte_data(client, 0xe5);
	if (ret < 0)
		goto err_detect;
	dev_info(&client->dev, "Product Minor Version %x\n", ret);
	ret = i2c_smbus_read_byte_data(client, 0xe3);
	if (ret < 0)
		goto err_detect;
	dev_info(&client->dev, "product property %x\n", ret);
	ret = i2c_smbus_read_byte_data(client, 0xf0);
	if (ret < 0)
		goto err_detect;
	dev_info(&client->dev, "device control %x\n", ret);
	ret = i2c_smbus_read_byte_data(client, 0xf1);
	if (ret < 0)
		goto err_detect;
	dev_info(&client->dev, "interrupt enable %x\n", ret);
	ret = i2c_smbus_write_byte_data(client, 0xf1, 0);	/* disable interrupt */
	if (ret < 0)
		goto err_detect;
	ret = i2c_transfer(client->adapter, msg, 2);
	if (ret != 2) {
		ret = -EIO;
		goto err_detect;
	}
	dev_info(&client->dev, "0xe0: %x %x %x %x %x %x %x %x\n",
		 e0[0], e0[1], e0[2], e0[3], e0[4], e0[5], e0[6], e0[7]);
	ret = i2c_smbus_write_byte_data(client, 0xff, 0x10);	/* page select = 0x10 */
	if (ret < 0)
		goto err_detect;
	ret = i2c_smbus_read_word_data(client, 0x02);
	if (ret < 0)
		goto err_detect;
	ts->has_relative_report = !(ret & 0x100);
	dev_info(&client->dev, "Sensor properties %x\n", ret);
	ret = i2c_smbus_read_word_data(client, 0x04);
	if (ret < 0)
		goto err_detect;
	ts->max[0] = max_x = (ret >> 8 & 0xff) | ((ret & 0x1f) << 8);
	ret = i2c_smbus_read_word_data(client, 0x06);
	if (ret < 0)
		goto err_detect;
	ts->max[1] = max_y = (ret >> 8 & 0xff) | ((ret & 0x1f) << 8);
	swapxy = !!(ts->flags & HERO_RMI_SWAP_XY);
	if (swapxy)
		swap(max_x, max_y);
	ret = rmi_init_panel(ts);
	if (ret < 0)
		goto err_detect;

	/* vendor geometry: fractions of the range, in 1/0x10000 */
	in_l = pd->inactive_left * max_x / 0x10000;
	in_r = pd->inactive_right * max_x / 0x10000;
	in_t = pd->inactive_top * max_y / 0x10000;
	in_b = pd->inactive_bottom * max_y / 0x10000;
	sl_on = pd->snap_left_on * max_x / 0x10000;
	sl_off = pd->snap_left_off * max_x / 0x10000;
	sr_on = pd->snap_right_on * max_x / 0x10000;
	sr_off = pd->snap_right_off * max_x / 0x10000;
	st_on = pd->snap_top_on * max_y / 0x10000;
	st_off = pd->snap_top_off * max_y / 0x10000;
	sb_on = pd->snap_bottom_on * max_y / 0x10000;
	sb_off = pd->snap_bottom_off * max_y / 0x10000;
	ts->snap_down[swapxy] = -in_l;
	ts->snap_up[swapxy] = max_x + in_r;
	ts->snap_down[!swapxy] = -in_t;
	ts->snap_up[!swapxy] = max_y + in_b;
	ts->snap_down_on[swapxy] = sl_on;
	ts->snap_down_off[swapxy] = sl_off;
	ts->snap_up_on[swapxy] = max_x - sr_on;
	ts->snap_up_off[swapxy] = max_x - sr_off;
	ts->snap_down_on[!swapxy] = st_on;
	ts->snap_down_off[!swapxy] = st_off;
	ts->snap_up_on[!swapxy] = max_y - sb_on;
	ts->snap_up_off[!swapxy] = max_y - sb_off;
	dev_info(&client->dev, "max_x %d, max_y %d, inactive_x %d %d, inactive_y %d %d\n",
		 max_x, max_y, in_l, in_r, in_t, in_b);
	dev_info(&client->dev, "snap_x %d-%d %d-%d, snap_y %d-%d %d-%d\n",
		 sl_on, sl_off, sr_on, sr_off, st_on, st_off, sb_on, sb_off);

	in = input_allocate_device();
	if (!in) {
		ret = -ENOMEM;
		goto err_detect;
	}
	ts->input = in;
	in->name = "synaptics-rmi-touchscreen";
	in->id.bustype = BUS_I2C;
	in->dev.parent = &client->dev;
	__set_bit(EV_SYN, in->evbit);
	__set_bit(EV_KEY, in->evbit);
	__set_bit(EV_ABS, in->evbit);
	__set_bit(BTN_TOUCH, in->keybit);
	__set_bit(BTN_TOOL_FINGER, in->keybit);
	__set_bit(BTN_TOOL_DOUBLETAP, in->keybit);
	__set_bit(INPUT_PROP_DIRECT, in->propbit);
	input_set_abs_params(in, ABS_X, -in_l, max_x + in_r, 0, 0);
	input_set_abs_params(in, ABS_Y, -in_t, max_y + in_b, 0, 0);
	input_set_abs_params(in, ABS_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(in, ABS_TOOL_WIDTH, 0, 15, 0, 0);
	if (mtproto != 'a') {
		ret = input_mt_init_slots(in, RMI_SLOTS, 0);
		if (ret)
			goto err_input;
	}
	input_set_abs_params(in, ABS_MT_POSITION_X, -in_l, max_x + in_r, 0, 0);
	input_set_abs_params(in, ABS_MT_POSITION_Y, -in_t, max_y + in_b, 0, 0);
	input_set_abs_params(in, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(in, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(in, ABS_MT_WIDTH_MAJOR, 0, 15, 0, 0);
	ret = input_register_device(in);
	if (ret)
		goto err_input;

	ts->irq_window = jiffies;
	ret = request_threaded_irq(client->irq, NULL, rmi_irq_thread,
				   IRQF_TRIGGER_LOW | IRQF_ONESHOT, client->name, ts);
	if (ret) {
		dev_err(&client->dev, "request_irq %d failed: %d\n", client->irq, ret);
		goto err_irq;
	}
	ret = rmi_w(ts, 0xf1, 0x01);				/* enable abs interrupt */
	if (ret < 0) {
		dev_err(&client->dev, "abs interrupt enable failed\n");
		goto err_irqen;
	}
	device_create_file(&client->dev, &dev_attr_stats);
	dev_info(&client->dev, "%s: MT protocol B, %d slots, IRQ %d (level low, threaded)\n",
		 in->name, RMI_SLOTS, client->irq);
	return 0;

err_irqen:
	free_irq(client->irq, ts);
err_irq:
	input_unregister_device(in);
	in = NULL;
err_input:
	input_free_device(in);
err_detect:
	if (ret >= 0)
		ret = -EIO;
	gpio_free(pd->gpio_level_shift);
err_gpio1:
	gpio_free(pd->gpio_power);
err_free:
	kfree(ts);
	return ret;
}

static void hero_rmi_remove(struct i2c_client *client)
{
	struct hero_rmi *ts = i2c_get_clientdata(client);

	device_remove_file(&client->dev, &dev_attr_stats);
	free_irq(client->irq, ts);
	cancel_delayed_work_sync(&ts->reenable);
	input_unregister_device(ts->input);
	i2c_smbus_write_byte_data(client, 0xf1, 0);
	gpio_free(ts->pdata->gpio_level_shift);
	gpio_free(ts->pdata->gpio_power);
	kfree(ts);
}

/* M9 9e: vendor synaptics_ts_suspend/resume (there run from earlysuspend; here the standard 3.4 PM
 * callbacks): IRQ off, interrupt enable 0xf1 = 0, deep sleep 0xf0 = 0x86, power off (vendor
 * hero_ts_power(0)); resume = power on, the vendor panel init, IRQ on, 0xf1 = 1 (abs int). */
#ifdef CONFIG_PM_SLEEP
static int hero_rmi_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct hero_rmi *ts = i2c_get_clientdata(client);

	disable_irq(client->irq);
	if (cancel_delayed_work_sync(&ts->reenable))
		enable_irq(client->irq);	/* a storm back-off held one more disable */
	if (i2c_smbus_write_byte_data(client, 0xf1, 0) < 0)
		dev_err(dev, "suspend: interrupt disable write failed\n");
	if (i2c_smbus_write_byte_data(client, 0xf0, 0x86) < 0)
		dev_err(dev, "suspend: deep sleep write failed\n");
	rmi_power(ts->pdata, 0);
	return 0;
}

static int hero_rmi_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct hero_rmi *ts = i2c_get_clientdata(client);

	rmi_power(ts->pdata, 1);
	rmi_init_panel(ts);
	ts->irq_count = 0;
	ts->irq_window = jiffies;
	enable_irq(client->irq);
	if (i2c_smbus_write_byte_data(client, 0xf1, 0x01) < 0)
		dev_err(dev, "resume: abs interrupt enable write failed\n");
	return 0;
}
#endif
static SIMPLE_DEV_PM_OPS(hero_rmi_pm, hero_rmi_suspend, hero_rmi_resume);

static const struct i2c_device_id hero_rmi_id[] = {
	{ HERO_RMI_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hero_rmi_id);

static struct i2c_driver hero_rmi_driver = {
	.probe		= hero_rmi_probe,
	.remove		= hero_rmi_remove,
	.id_table	= hero_rmi_id,
	.driver		= { .name = HERO_RMI_NAME, .owner = THIS_MODULE, .pm = &hero_rmi_pm },
};
module_i2c_driver(hero_rmi_driver);

MODULE_DESCRIPTION("HTC Hero Synaptics RMI touchscreen (vendor port, MT protocol B)");
MODULE_LICENSE("GPL");
