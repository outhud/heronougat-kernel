/*
 * hero_battery.c - HTC Hero battery/charger client for Linux 3.4 (M6 6c/6d)
 *
 * Derived from the vendor 2.6.35 arch/arm/mach-msm/htc_battery.c (HTC, GPL v2), reduced to what
 * the Hero uses: guage_driver = GUAGE_MODEM, charger = LINEAR_CHARGER, no charger GPIOs.
 * All program/version/procedure numbers are the ones captured on this phone (M6 6a,
 * docs/m6-evidence/6a): the modem's battery server 30100001:00000000 and the apps callback
 * server 30100000:00000000 that the modem calls.
 *
 *   A2M (we call the modem): proc 4 SET_BATT_DELTA(1) once, proc 2 GET_BATT_INFO at start, every
 *        30 s and after every modem callback.
 *   M2A (the modem calls us): proc 1 SET_CHARGING (recorded only: Hero has no charger GPIOs; the
 *        vendor driver would drive GPIO 0 here), proc 2 CABLE_STATUS_UPDATE, proc 3 LEVEL_UPDATE.
 *
 * sysfs matches the stock kernel's /sys/class/power_supply/battery/{capacity,batt_vol,batt_temp,
 * status,health,charging_source,charging_enabled,...} so the same reading method compares them.
 *
 * Charging (6d): on Hero the modem's PMIC does the charging; the apps side tells it the cable type
 * through SMEM_BATT_INFO.a2m_cable_type (vendor htc_set_smem_cable_type, CONFIG_HTC_BATTCHG_SMEM).
 * hero_battery.smem_cable=1 enables that, and only while the last GET_BATT_INFO says the battery is
 * safe: valid reply, batt_id != 255, 0 < temp < 48.0 C (the vendor Hero OVERHEAT bounds),
 * batt_vol < 4250 mV, over_vchg == 0. Otherwise it writes 0 (no cable -> modem does not charge).
 * Never charging while the temperature is unknown: no valid reply = not safe.
 * Writing smem_cable=0 at run time writes 0 at the next poll (<= poll_s): charging stops with USB in.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/err.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/hero_crumb.h>
#include "msm_rpcrouter.h"
#include "smd_private.h"

#define APP_BATT_PROG			0x30100001	/* 6a: modem server 30100001:00000000 */
#define APP_BATT_VER			0x00000000
#define HTC_PROCEDURE_GET_BATT_INFO	2
#define HTC_PROCEDURE_SET_BATT_DELTA	4

#define BATT_MTOA_PROG			0x30100000	/* 6a: apps server 30100000:00000000 */
#define BATT_MTOA_VERS			0x00000000
#define RPC_BATT_MTOA_NULL		0
#define RPC_BATT_MTOA_SET_CHARGING	1
#define RPC_BATT_MTOA_CABLE_STATUS	2
#define RPC_BATT_MTOA_LEVEL_UPDATE	3

enum { CHARGER_BATTERY = 0, CHARGER_USB, CHARGER_AC, CHARGER_SUPER_AC };

static int debug = 1;
module_param(debug, int, 0644);
static int smem_cable;			/* 6d: tell the modem the cable type (enables its charging) */
module_param(smem_cable, int, 0644);
static int poll_s = 30;
module_param(poll_s, int, 0644);
static int delta = 1;			/* SET_BATT_DELTA value after the first GET_BATT_INFO; 0 = do not send */
module_param(delta, int, 0644);
/* M7 7-0: battery-guard trigger test without pulling the cable. inject_status=1 makes the
 * power_supply status read "Discharging" (what the guard sees when charging stops); charging
 * itself (modem, SMEM cable type) is untouched. Cmdline hero_battery.inject_status=1 or sysfs. */
static int inject_status;
module_param(inject_status, int, 0644);

struct battery_info_reply {		/* vendor include/mach/htc_battery.h, big-endian on the wire */
	u32 batt_id;
	u32 batt_vol;			/* mV */
	s32 batt_temp;			/* 0.1 C */
	s32 batt_current;
	u32 level;			/* % */
	u32 charging_source;
	u32 charging_enabled;
	u32 full_bat;
	u32 full_level;
	u32 over_vchg;
	s32 eval_current;
};

/* vendor struct htc_batt_info_full: only the leading fields and a2m_cable_type matter here */
struct htc_batt_info_full {
	u32 batt_id, batt_vol, batt_vol_last, batt_temp;
	s32 batt_current, batt_current_last;
	u32 batt_discharge_current;
	u32 VREF_2, VREF, ADC4096_VREF;
	u32 Rtemp;
	s32 Temp, Temp_last;
	u32 pd_M, MBAT_pd;
	s32 I_MBAT;
	u32 pd_temp, percent_last, percent_update, dis_percent, vbus, usbid, charging_source;
	u32 MBAT_IN, full_bat;
	u32 eval_current, eval_current_last, charging_enabled;
	u32 timeout, fullcharge, level, delta;
	u32 chg_time;
	s32 level_change;
	u32 sleep_timer_count, OT_led_on, overloading_charge;
	u32 a2m_cable_type;
	u32 vchg, over_vchg, reserve4, hv_enabled;	/* exact vendor layout */
};

static struct {
	struct mutex lock;
	struct battery_info_reply rep;	/* host order */
	int valid;			/* a GET_BATT_INFO reply has been seen */
	int source;			/* from the modem's CABLE_STATUS_UPDATE */
	int m2a_set_charging;		/* last SET_CHARGING from the modem (-1 never) */
	int smem_written;		/* last a2m_cable_type written (-1 never) */
	int reply_words;		/* u32 fields the modem's GET_BATT_INFO reply carried (c2: ovchg not among them) */
	int smem_ok;			/* SMEM_BATT_INFO readable: over_vchg/vchg below are real */
	u32 smem_vchg, smem_over_vchg;
	unsigned long updated;		/* jiffies */
	struct msm_rpc_endpoint *ep;
	struct delayed_work work;
	struct platform_device *pdev;
} hb = { .source = CHARGER_BATTERY, .m2a_set_charging = -1, .smem_written = -1 };

static struct power_supply *hero_supplies[3];	/* LTS: power_supply_desc API */

/* over_vchg comes from SMEM, as in the vendor driver ("Over_vchg only update in SMEM from A9"):
 * the modem's GET_BATT_INFO reply stops before it (c2). Unknown = not safe. */
static int hb_safe_to_charge(void)
{
	return hb.valid && hb.smem_ok && hb.rep.batt_id != 255 && hb.rep.batt_temp > 0 &&
	       hb.rep.batt_temp < 480 && hb.rep.batt_vol < 4250 && hb.smem_over_vchg == 0;
}

/* called with hb.lock held */
static void hb_read_smem(void)
{
	struct htc_batt_info_full *s = smem_alloc(SMEM_BATT_INFO, sizeof(*s));

	hb.smem_ok = !!s;
	if (s) {
		hb.smem_vchg = s->vchg;
		hb.smem_over_vchg = s->over_vchg;
	}
}

/* called with hb.lock held */
static void hb_update_smem_cable(void)
{
	struct htc_batt_info_full *s;
	u32 want;

	/* smem_cable=0 at run time (C8 drain runs: USB in, charging off) must clear what we wrote,
	 * not just stop updating it: the modem keeps charging on the last a2m_cable_type. Never
	 * enabled (smem_written < 0): leave HBOOT's value alone, as before.
	 */
	if (!smem_cable && hb.smem_written < 0)
		return;
	s = smem_alloc(SMEM_BATT_INFO, sizeof(*s));
	if (!s) {
		pr_err("[BATT] SMEM_BATT_INFO not found\n");
		return;
	}
	want = (smem_cable && hb.source != CHARGER_BATTERY && hb_safe_to_charge()) ? hb.source : CHARGER_BATTERY;
	if (want != hb.smem_written || s->a2m_cable_type != want) {
		pr_info("[BATT] SMEM a2m_cable_type %u -> %u (source=%d safe=%d temp=%d vol=%u id=%u ovchg=%u)\n",
			s->a2m_cable_type, want, hb.source, hb_safe_to_charge(), hb.rep.batt_temp,
			hb.rep.batt_vol, hb.rep.batt_id, hb.smem_over_vchg);
		s->a2m_cable_type = want;
		hb.smem_written = want;
	}
}

static int hb_get_batt_info(void)
{
	struct rpc_request_hdr req;
	struct {
		struct rpc_reply_hdr hdr;
		struct battery_info_reply info;
	} rep;
	int rc;

	if (IS_ERR_OR_NULL(hb.ep))
		return -ENODEV;
	memset(&rep, 0, sizeof(rep));	/* the reply may be shorter than the struct (c2) */
	rc = msm_rpc_call_reply(hb.ep, HTC_PROCEDURE_GET_BATT_INFO, &req, sizeof(req), &rep, sizeof(rep),
				5 * HZ);
	if (rc < 0) {
		pr_err("[BATT] GET_BATT_INFO failed: %d\n", rc);
		return rc;
	}
	mutex_lock(&hb.lock);
	hb.reply_words = rc > (int)sizeof(rep.hdr) ? (rc - (int)sizeof(rep.hdr)) / 4 : 0;
	hb_read_smem();
	hb.rep.batt_id = be32_to_cpu(rep.info.batt_id);
	hb.rep.batt_vol = be32_to_cpu(rep.info.batt_vol);
	hb.rep.batt_temp = be32_to_cpu(rep.info.batt_temp);
	hb.rep.batt_current = be32_to_cpu(rep.info.batt_current);
	hb.rep.level = be32_to_cpu(rep.info.level);
	hb.rep.charging_source = be32_to_cpu(rep.info.charging_source);
	hb.rep.charging_enabled = be32_to_cpu(rep.info.charging_enabled);
	hb.rep.full_bat = be32_to_cpu(rep.info.full_bat);
	hb.rep.full_level = be32_to_cpu(rep.info.full_level);
	hb.rep.over_vchg = be32_to_cpu(rep.info.over_vchg);
	hb.rep.eval_current = be32_to_cpu(rep.info.eval_current);
	hb.valid = 1;
	hb.updated = jiffies;
	hb_update_smem_cable();
	mutex_unlock(&hb.lock);
	if (debug)
		pr_info("[BATT] A2M get_batt_info (%d words): id=%u vol=%u temp=%d cur=%d level=%u src=%u chg_en=%u full=%u; SMEM ok=%d vchg=%u over_vchg=%u\n",
			hb.reply_words, hb.rep.batt_id, hb.rep.batt_vol, hb.rep.batt_temp, hb.rep.batt_current,
			hb.rep.level, hb.rep.charging_source, hb.rep.charging_enabled, hb.rep.full_bat,
			hb.smem_ok, hb.smem_vchg, hb.smem_over_vchg);
	return 0;
}

static int hb_set_delta(u32 delta)
{
	struct {
		struct rpc_request_hdr hdr;
		u32 data;
	} req;

	req.data = cpu_to_be32(delta);
	return msm_rpc_call(hb.ep, HTC_PROCEDURE_SET_BATT_DELTA, &req, sizeof(req), 5 * HZ);
}

static void hb_changed(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(hero_supplies); i++)
		if (!IS_ERR_OR_NULL(hero_supplies[i]))
			power_supply_changed(hero_supplies[i]);
}

static void hb_work_fn(struct work_struct *w)
{
	if (!hb_get_batt_info())
		hb_changed();
	schedule_delayed_work(&hb.work, (poll_s > 0 ? poll_s : 30) * HZ);
}

/* ---- the modem calls us (30100000:00000000) ---- */
static int hb_handle_call(struct msm_rpc_server *server, struct rpc_request_hdr *req, unsigned len)
{
	u32 arg = be32_to_cpu(*(u32 *)(req + 1));

	switch (req->procedure) {
	case RPC_BATT_MTOA_NULL:
		return 0;
	case RPC_BATT_MTOA_SET_CHARGING:
		pr_info("[BATT] M2A set_charging: %u (recorded; Hero has no apps-side charger GPIO)\n", arg);
		mutex_lock(&hb.lock);
		hb.m2a_set_charging = arg;
		mutex_unlock(&hb.lock);
		break;
	case RPC_BATT_MTOA_CABLE_STATUS:
		pr_info("[BATT] M2A cable_update: %u\n", arg);
		if (arg > CHARGER_SUPER_AC)
			return 0;
		mutex_lock(&hb.lock);
		hb.source = arg;
		hb_update_smem_cable();
		mutex_unlock(&hb.lock);
		break;
	case RPC_BATT_MTOA_LEVEL_UPDATE:
		pr_info("[BATT] M2A level_update: %u\n", arg);
		mutex_lock(&hb.lock);
		hb.rep.level = arg;
		mutex_unlock(&hb.lock);
		break;
	default:
		pr_err("[BATT] M2A unknown procedure %u\n", req->procedure);
		return -ENODEV;
	}
	/* refresh soon (outside the RPC server thread), once the client side is up */
	if (!IS_ERR_OR_NULL(hb.ep)) {
		cancel_delayed_work(&hb.work);
		schedule_delayed_work(&hb.work, HZ / 2);
	}
	return 0;
}

static struct msm_rpc_server hb_server = {
	.prog = BATT_MTOA_PROG,
	.vers = BATT_MTOA_VERS,
	.rpc_call = hb_handle_call,
};

/* ---- power_supply ---- */
static int hb_status(void)
{
	int ret;

	mutex_lock(&hb.lock);
	if (!hb.valid || hb.rep.batt_id == 255)
		ret = POWER_SUPPLY_STATUS_UNKNOWN;
	else if (hb.source == CHARGER_BATTERY)
		ret = POWER_SUPPLY_STATUS_NOT_CHARGING;	/* as the vendor driver reports it */
	else if (hb.rep.level == 100)
		ret = POWER_SUPPLY_STATUS_FULL;
	else if (hb.rep.charging_enabled)
		ret = POWER_SUPPLY_STATUS_CHARGING;
	else
		ret = POWER_SUPPLY_STATUS_DISCHARGING;
	mutex_unlock(&hb.lock);
	if (inject_status == 1)
		ret = POWER_SUPPLY_STATUS_DISCHARGING;
	return ret;
}

static int hb_battery_get(struct power_supply *psy, enum power_supply_property psp,
			  union power_supply_propval *val)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = hb_status();
		break;
	case POWER_SUPPLY_PROP_HEALTH:		/* vendor Hero rule: OVERHEAT if >= 48.0 C or <= 0 */
		val->intval = !hb.valid ? POWER_SUPPLY_HEALTH_UNKNOWN :
			(hb.rep.batt_temp >= 480 || hb.rep.batt_temp <= 0) ? POWER_SUPPLY_HEALTH_OVERHEAT :
			POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = hb.rep.level;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = hb.rep.batt_vol * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = hb.rep.batt_temp;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int hb_power_get(struct power_supply *psy, enum power_supply_property psp,
			union power_supply_propval *val)
{
	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	val->intval = (psy == hero_supplies[1]) ? hb.source == CHARGER_USB :
		      (hb.source == CHARGER_AC || hb.source == CHARGER_SUPER_AC);
	return 0;
}

static enum power_supply_property hb_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS, POWER_SUPPLY_PROP_HEALTH, POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY, POWER_SUPPLY_PROP_CAPACITY, POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TEMP,
};
static enum power_supply_property hb_power_props[] = { POWER_SUPPLY_PROP_ONLINE };
static char *hb_supplied_to[] = { "battery" };

static const struct power_supply_desc hero_descs[3] = {
	{ .name = "battery", .type = POWER_SUPPLY_TYPE_BATTERY, .properties = hb_battery_props,
	  .num_properties = ARRAY_SIZE(hb_battery_props), .get_property = hb_battery_get },
	{ .name = "usb", .type = POWER_SUPPLY_TYPE_USB,
	  .properties = hb_power_props, .num_properties = 1, .get_property = hb_power_get },
	{ .name = "ac", .type = POWER_SUPPLY_TYPE_MAINS,
	  .properties = hb_power_props, .num_properties = 1, .get_property = hb_power_get },
};

/* stock-compatible extra attributes on the battery supply */
#define HB_ATTR(_n, _fmt, _v) \
static ssize_t _n##_show(struct device *d, struct device_attribute *a, char *buf) \
{ return sprintf(buf, _fmt "\n", _v); } \
static DEVICE_ATTR(_n, 0444, _n##_show, NULL)
HB_ATTR(batt_id, "%u", hb.rep.batt_id);
HB_ATTR(batt_vol, "%u", hb.rep.batt_vol);
HB_ATTR(batt_temp, "%d", hb.rep.batt_temp);
HB_ATTR(batt_current, "%d", hb.rep.batt_current);
HB_ATTR(charging_source, "%d", hb.source);
HB_ATTR(charging_enabled, "%u", hb.rep.charging_enabled);
HB_ATTR(full_bat, "%u", hb.rep.full_bat);
HB_ATTR(over_vchg, "%u", hb.smem_over_vchg);
HB_ATTR(vchg, "%u", hb.smem_vchg);
HB_ATTR(reply_words, "%d", hb.reply_words);
HB_ATTR(m2a_set_charging, "%d", hb.m2a_set_charging);
HB_ATTR(smem_cable_type, "%d", hb.smem_written);
HB_ATTR(safe_to_charge, "%d", hb_safe_to_charge());
HB_ATTR(age_s, "%lu", hb.valid ? (jiffies - hb.updated) / HZ : 0UL);
static struct attribute *hb_attrs[] = {
	&dev_attr_batt_id.attr, &dev_attr_batt_vol.attr, &dev_attr_batt_temp.attr,
	&dev_attr_batt_current.attr, &dev_attr_charging_source.attr, &dev_attr_charging_enabled.attr,
	&dev_attr_full_bat.attr, &dev_attr_over_vchg.attr, &dev_attr_vchg.attr, &dev_attr_reply_words.attr,
	&dev_attr_m2a_set_charging.attr,
	&dev_attr_smem_cable_type.attr, &dev_attr_safe_to_charge.attr, &dev_attr_age_s.attr, NULL,
};
static const struct attribute_group hb_attr_group = { .attrs = hb_attrs };

/*
 * M6 c1 (HW): calling SET_BATT_DELTA first, right as BATT_MTOA was being announced, crashed the
 * modem 0.19 s later. 2.6.35 (6a) does it in two drivers: BATT_MTOA is registered at module_init
 * (announced 11 ms before any battery call), and the client starts when the router creates the
 * platform device for the modem's announced server ("rs30100001:00000000"): connect, power
 * supplies, GET_BATT_INFO first, then SET_BATT_DELTA(1). This does exactly that.
 */
static int hb_core_probe(struct platform_device *pdev)
{
	int i, rc;

	hb.ep = msm_rpc_connect(APP_BATT_PROG, APP_BATT_VER, 0);
	if (IS_ERR(hb.ep)) {
		pr_err("[BATT] connect 30100001:00000000 failed: %ld\n", PTR_ERR(hb.ep));
		return PTR_ERR(hb.ep);
	}
	pr_info("[BATT] %s: connected to 30100001:00000000\n", pdev->name);
	for (i = 0; i < ARRAY_SIZE(hero_supplies); i++) {
		struct power_supply_config cfg = { };

		if (i) {
			cfg.supplied_to = hb_supplied_to;
			cfg.num_supplicants = 1;
		}
		hero_supplies[i] = power_supply_register(&hb.pdev->dev, &hero_descs[i], &cfg);
		if (IS_ERR(hero_supplies[i]))
			pr_err("[BATT] power_supply_register %s: %ld\n", hero_descs[i].name,
			       PTR_ERR(hero_supplies[i]));
	}
	if (!IS_ERR_OR_NULL(hero_supplies[0]) &&
	    sysfs_create_group(&hero_supplies[0]->dev.kobj, &hb_attr_group))
		pr_err("[BATT] extra attributes failed\n");
	rc = hb_get_batt_info();			/* 2.6.35 order: GET_BATT_INFO first ... */
	if (!rc && delta > 0) {
		rc = hb_set_delta(delta);		/* ... then SET_BATT_DELTA(1) */
		pr_info("[BATT] SET_BATT_DELTA(%d): %d\n", delta, rc);
	} else if (!rc) {
		pr_info("[BATT] SET_BATT_DELTA not sent (hero_battery.delta=0)\n");
	} else {
		pr_err("[BATT] first GET_BATT_INFO failed (%d): SET_BATT_DELTA not sent\n", rc);
	}
	schedule_delayed_work(&hb.work, (poll_s > 0 ? poll_s : 30) * HZ);
	return 0;
}

static struct platform_driver hb_core_driver = {
	.probe = hb_core_probe,
	.driver = { .name = "rs30100001:00000000", .owner = THIS_MODULE },	/* router-created */
};

static int hb_probe(struct platform_device *pdev)
{
	int rc;

	mutex_init(&hb.lock);
	INIT_DELAYED_WORK(&hb.work, hb_work_fn);
	hb.pdev = pdev;
	rc = msm_rpc_create_server(&hb_server);	/* 2.6.35 registers it before connecting (6a: 1.788 s) */
	pr_info("[BATT] hero_battery: M2A server 30100000:00000000 registered: %d (smem_cable=%d)\n",
		rc, smem_cable);
	return 0;
}

static struct platform_driver hb_driver = {
	.probe = hb_probe,
	.driver = { .name = "htc_battery", .owner = THIS_MODULE },
};

static int __init hb_init(void)
{
	int rc = platform_driver_register(&hb_driver);		/* board "htc_battery": BATT_MTOA server */

	if (!rc)
		rc = platform_driver_register(&hb_core_driver);	/* router "rs30100001:...": the client */
	return rc;
}
module_init(hb_init);

MODULE_DESCRIPTION("HTC Hero battery client (vendor htc_battery.c reduced for 3.4)");
MODULE_LICENSE("GPL");
