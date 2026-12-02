// SPDX-License-Identifier: GPL-2.0
/*
 * HTC Hero WL1251: the HBOOT calibration (TI NVS) as /proc/calibration, and the SDCC1 pins.
 *
 * Source: port-3.4/m10/2001 board-hero-wifi.c (vendor htc_wifi_nvs.c: ATAG 0x57494649 "WIFI",
 *         length at +0x0c, data at +0x40; wifi_on_gpio_table), docs/m10-evidence (10-0: 752 B NVS).
 * Why:    the NVS is not a file: HBOOT passes it as an ATAG. On 6.x the ATAG list stays in the reserved
 *         page at 0x19200100 (DT reserved-memory), so it is read from there after boot. Userspace copies
 *         It is handed to wl1251 directly (hero_wifi_get_nvs, port-lts wl1251 patch: 6.x needs it at probe
 *         for the MAC address); /proc/calibration stays for userspace. The chip is mainline wl1251_sdio + DT.
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/export.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/hero_crumb.h>
#include <asm/setup.h>
#include "pcom.h"

#define ATAG_MSM_WIFI	0x57494649
#define NVS_MAX		0x800U
#define NVS_LEN_OFF	0x0c
#define NVS_DATA_OFF	0x40

static u8 *nvs;
static unsigned int nvs_tag_size;

static unsigned int nvs_len(void)
{
	u32 len;

	if (!nvs || nvs_tag_size < NVS_DATA_OFF)
		return 0;
	memcpy(&len, nvs + NVS_LEN_OFF, 4);
	return min(len, nvs_tag_size - NVS_DATA_OFF);
}

static ssize_t cal_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	return simple_read_from_buffer(buf, count, ppos, nvs + NVS_DATA_OFF, nvs_len());
}

/* wl1251_fetch_nvs(): the HBOOT calibration, straight from the ATAG copy (no firmware file needed) */
const u8 *hero_wifi_get_nvs(size_t *len)
{
	*len = nvs_len();
	return *len ? nvs + NVS_DATA_OFF : NULL;
}
/* wl1251 built as a module (the release kernel): its weak reference resolves only to an exported symbol */
EXPORT_SYMBOL_GPL(hero_wifi_get_nvs);

static const struct proc_ops cal_ops = {
	.proc_read	= cal_read,
	.proc_lseek	= default_llseek,
};

static int __init hero_wifi_init(void)
{
	const struct tag *t = __va(HC_ATAGS_PHYS), *end = __va(HC_ATAGS_PHYS + 0x1000);
	static const unsigned int pins[] = {	/* SDCC1 = WL1251, function 1 (vendor table) */
		PCOM_GPIO_CFG(51, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_4MA),	/* DAT3 */
		PCOM_GPIO_CFG(52, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_4MA),	/* DAT2 */
		PCOM_GPIO_CFG(53, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_4MA),	/* DAT1 */
		PCOM_GPIO_CFG(54, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_4MA),	/* DAT0 */
		PCOM_GPIO_CFG(55, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_8MA),	/* CMD */
		PCOM_GPIO_CFG(56, 1, PCOM_GPIO_OUTPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_8MA),	/* CLK */
		PCOM_GPIO_CFG(29, 0, 0, PCOM_GPIO_NO_PULL, PCOM_GPIO_4MA),			/* WLAN IRQ in */
	};
	unsigned int i, n = 0;

	if (t->hdr.tag == ATAG_CORE)
		for (; t < end && t->hdr.size >= 2 && t->hdr.size < 0x400 && n++ < 64; t = tag_next(t)) {
			if (t->hdr.tag != ATAG_MSM_WIFI)
				continue;
			nvs_tag_size = min_t(unsigned int, (t->hdr.size - 2) * 4, NVS_MAX);
			nvs = kmemdup(&t->u, nvs_tag_size, GFP_KERNEL);
			break;
		}
	pr_info("hero_wifi: ATAG 0x%08x %s (%u bytes, NVS %u bytes)\n", ATAG_MSM_WIFI,
		nvs ? "found" : "NOT found", nvs_tag_size, nvs_len());
	if (nvs && nvs_len())
		proc_create("calibration", 0444, NULL, &cal_ops);
	if (!msm_proc_comm_wait_ready())
		for (i = 0; i < ARRAY_SIZE(pins); i++)
			msm_gpio_tlmm_config(pins[i]);
	return 0;
}
subsys_initcall(hero_wifi_init);
