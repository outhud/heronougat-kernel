/*
 * drivers/input/misc/hero-vibrator.c
 *
 * HTC Hero vibration motor (driven by the PMIC on the modem side) as a standard input force-feedback
 * device (FF_RUMBLE, ff-memless). Hero M13 13b.
 *
 * Hardware access is the vendor 2.6.35 arch/arm/mach-msm/msm_vibrator.c call: ONCRPC program
 * PM_LIBPROG 0x30000061 version 0x00010001 (in the AMSS 6355 server list, docs/m6-evidence/6a),
 * procedure 21 (HTC_PROCEDURE_SET_VIB_ON_OFF) with one big-endian word: the motor voltage in mV
 * (board value 3000) or 0 = off.
 *
 * Interface: an input device "hero-vibrator" with EV_FF / FF_RUMBLE; any non-zero strong or weak
 * magnitude switches the motor on (the PMIC line is on/off), zero switches it off; ff-memless does
 * the timing (replay.length). Safety: whatever userspace does, the motor is never left on for more
 * than max_ms (default 15000, the vendor timed_output cap) and is switched off on close/remove.
 * RPC calls run from an ordered work item (ff play is called in atomic context).
 * Stats in /sys/devices/platform/hero-vibrator/stats.
 *
 * Why not timed_output: it is an Android staging interface; input FF is what mainline drivers
 * (e.g. drivers/input/misc/regulator-haptic.c, max77693-haptic.c) and Android's newer vibrator HALs use.
 * The Gingerbread vibrator HAL gets a small patch to use it (gb/patches/hardware/libhardware_legacy).
 *
 * 6.x mapping: same driver shape (input_ff_create_memless); the transport becomes the RPC-over-SMD
 * client that replaces the vendor router (see port-3.4/m12/4001.header), device from DT.
 *
 * GPL v2 (vendor RPC values from HTC's msm_vibrator.c).
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/input.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include "msm_rpcrouter.h"

#define PM_LIBPROG			0x30000061
#define PM_LIBVERS			0x00010001
#define HTC_PROCEDURE_SET_VIB_ON_OFF	21

static int level_mv = 3000;	/* vendor msm_init_pmic_vibrator(3000) */
module_param(level_mv, int, 0444);
MODULE_PARM_DESC(level_mv, "motor voltage in mV (vendor board value 3000)");
static int max_ms = 15000;
module_param(max_ms, int, 0644);
MODULE_PARM_DESC(max_ms, "hard limit on one vibration, ms (vendor timed_output cap 15000)");

struct hero_vib {
	struct input_dev *input;
	struct platform_device *pdev;
	struct msm_rpc_endpoint *ep;
	struct workqueue_struct *wq;
	struct work_struct work;
	struct delayed_work cap;
	spinlock_t lock;
	bool want, is_on;
	unsigned calls, errors, ons, capped;
};

static int hero_vib_rpc(struct hero_vib *v, int on)
{
	struct {
		struct rpc_request_hdr hdr;
		uint32_t data;
	} req;
	int rc;

	if (!v->ep) {
		v->ep = msm_rpc_connect(PM_LIBPROG, PM_LIBVERS, 0);
		if (IS_ERR(v->ep)) {
			rc = PTR_ERR(v->ep);
			v->ep = NULL;
			return rc;
		}
	}
	req.data = cpu_to_be32(on ? level_mv : 0);
	rc = msm_rpc_call(v->ep, HTC_PROCEDURE_SET_VIB_ON_OFF, &req, sizeof(req), 5 * HZ);
	v->calls++;
	return rc < 0 ? rc : 0;
}

static void hero_vib_work(struct work_struct *work)
{
	struct hero_vib *v = container_of(work, struct hero_vib, work);
	unsigned long flags;
	bool want;
	int rc;

	spin_lock_irqsave(&v->lock, flags);
	want = v->want;
	spin_unlock_irqrestore(&v->lock, flags);
	if (want == v->is_on)
		return;
	rc = hero_vib_rpc(v, want);
	if (rc) {
		v->errors++;
		dev_err(&v->pdev->dev, "PMIC vibrator %s: RPC failed %d\n", want ? "on" : "off", rc);
		if (want)
			return;	/* stays off as far as we know */
	}
	v->is_on = want;
	if (want) {
		v->ons++;
		queue_delayed_work(v->wq, &v->cap, msecs_to_jiffies(max_ms));
	} else {
		cancel_delayed_work(&v->cap);
	}
}

static void hero_vib_cap(struct work_struct *work)
{
	struct hero_vib *v = container_of(to_delayed_work(work), struct hero_vib, cap);
	unsigned long flags;

	spin_lock_irqsave(&v->lock, flags);
	v->want = false;
	spin_unlock_irqrestore(&v->lock, flags);
	v->capped++;
	dev_warn(&v->pdev->dev, "on for %d ms: forced off\n", max_ms);
	hero_vib_work(&v->work);
}

static int hero_vib_play(struct input_dev *dev, void *data, struct ff_effect *effect)
{
	struct hero_vib *v = input_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&v->lock, flags);
	v->want = effect->u.rumble.strong_magnitude || effect->u.rumble.weak_magnitude;
	spin_unlock_irqrestore(&v->lock, flags);
	queue_work(v->wq, &v->work);
	return 0;
}

static void hero_vib_close(struct input_dev *dev)
{
	struct hero_vib *v = input_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&v->lock, flags);
	v->want = false;
	spin_unlock_irqrestore(&v->lock, flags);
	queue_work(v->wq, &v->work);
}

static ssize_t hero_vib_stats(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_vib *v = platform_get_drvdata(to_platform_device(dev));

	return sprintf(buf, "on %d rpc_calls %u errors %u ons %u capped %u level_mv %d\n",
		       v->is_on, v->calls, v->errors, v->ons, v->capped, level_mv);
}
static DEVICE_ATTR(stats, 0444, hero_vib_stats, NULL);

static int hero_vib_probe(struct platform_device *pdev)
{
	struct hero_vib *v;
	int ret;

	v = kzalloc(sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;
	v->pdev = pdev;
	spin_lock_init(&v->lock);
	INIT_WORK(&v->work, hero_vib_work);
	INIT_DELAYED_WORK(&v->cap, hero_vib_cap);
	v->wq = alloc_ordered_workqueue("hero-vibrator", 0);
	if (!v->wq) {
		ret = -ENOMEM;
		goto err_free;
	}
	v->input = input_allocate_device();
	if (!v->input) {
		ret = -ENOMEM;
		goto err_wq;
	}
	v->input->name = "hero-vibrator";
	v->input->dev.parent = &pdev->dev;
	v->input->close = hero_vib_close;
	input_set_drvdata(v->input, v);
	input_set_capability(v->input, EV_FF, FF_RUMBLE);
	ret = input_ff_create_memless(v->input, NULL, hero_vib_play);
	if (ret)
		goto err_input;
	ret = input_register_device(v->input);
	if (ret)
		goto err_input;
	platform_set_drvdata(pdev, v);
	device_create_file(&pdev->dev, &dev_attr_stats);
	dev_info(&pdev->dev, "PMIC vibrator via RPC %08x:%08x proc %d, %d mV, cap %d ms\n",
		 PM_LIBPROG, PM_LIBVERS, HTC_PROCEDURE_SET_VIB_ON_OFF, level_mv, max_ms);
	return 0;

err_input:
	input_free_device(v->input);
err_wq:
	destroy_workqueue(v->wq);
err_free:
	kfree(v);
	return ret;
}

static void hero_vib_remove(struct platform_device *pdev)
{
	struct hero_vib *v = platform_get_drvdata(pdev);

	device_remove_file(&pdev->dev, &dev_attr_stats);
	input_unregister_device(v->input);	/* ff-memless stops its effects */
	cancel_delayed_work_sync(&v->cap);
	flush_workqueue(v->wq);
	if (v->is_on)
		hero_vib_rpc(v, 0);
	destroy_workqueue(v->wq);
	if (v->ep)
		msm_rpc_close(v->ep);
	kfree(v);
}

static void hero_vib_shutdown(struct platform_device *pdev)
{
	struct hero_vib *v = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&v->cap);
	flush_workqueue(v->wq);
	if (v->is_on)
		hero_vib_rpc(v, 0);
}

static struct platform_driver hero_vib_driver = {
	.probe = hero_vib_probe,
	.remove = hero_vib_remove,
	.shutdown = hero_vib_shutdown,
	.driver = { .name = "hero-vibrator", .owner = THIS_MODULE },
};
module_platform_driver(hero_vib_driver);

MODULE_DESCRIPTION("HTC Hero PMIC vibrator as an input force-feedback device");
MODULE_LICENSE("GPL");
