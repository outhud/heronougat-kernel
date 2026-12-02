// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x00A clocks over proc_comm (the modem owns the clock controller).
 *
 * Source: 3.4 arch/arm/mach-msm/clock-pcom.c (CLKCTL_RPC_* calls), clock-pcom.h (P_* ids) and the
 *         msm_clocks_7x01a[] table in devices-msm7x00.c (names); reference state:
 *         docs/baseline-3.4/capture/c4/capture/clk.txt.
 * Why:    no 6.x provider exists. #clock-cells = 1, the cell is the P_* id. Every clock carries
 *         CLK_IGNORE_UNUSED: 3.4 auto-offed 22 clocks where 2.6.35 offs 15 (M4 4d, unexplained),
 *         so nothing HBOOT or the modem left on is turned off behind their back.
 *         hero_clk.l3check=1: L3 readback (all clocks, then usb_hs_clk/usb_hs_pclk enabled).
 */
#include <linux/clk-provider.h>
#include <linux/clk.h>
#include <linux/clkdev.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include "pcom.h"
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "hero_clk."

static const char *const pcom_names[] = {
	[1] = "adm_clk", [2] = "adsp_clk", [3] = "ebi1_clk", [4] = "ebi2_clk", [5] = "ecodec_clk",
	[6] = "emdh_clk", [7] = "gp_clk", [8] = "grp_3d_clk", [9] = "i2c_clk", [10] = "icodec_rx_clk",
	[11] = "icodec_tx_clk", [12] = "imem_clk", [13] = "mdc_clk", [14] = "mdp_clk", [15] = "pbus_clk",
	[16] = "pcm_clk", [17] = "pmdh_clk", [18] = "sdac_clk", [19] = "sdc1_clk", [20] = "sdc1_p_clk",
	[21] = "sdc2_clk", [22] = "sdc2_p_clk", [23] = "sdc3_clk", [24] = "sdc3_p_clk", [25] = "sdc4_clk",
	[26] = "sdc4_p_clk", [27] = "tsif_clk", [28] = "tsif_ref_clk", [29] = "tv_dac_clk",
	[30] = "tv_enc_clk", [31] = "uart1_clk", [32] = "uart2_clk", [33] = "uart3_clk",
	[34] = "uart1dm_clk", [35] = "uart2dm_clk", [36] = "usb_hs_clk", [37] = "usb_hs_p_clk",
	[38] = "usb_otg_clk", [39] = "vdc_clk", [40] = "vfe_mdc_clk", [41] = "vfe_clk",
};
#define NCLK ARRAY_SIZE(pcom_names)

struct pcom_clk {
	struct clk_hw hw;
	unsigned int id;
};
#define to_pcom(h) container_of(h, struct pcom_clk, hw)

static int l3check;
module_param(l3check, int, 0444);

/* EBI1 (memory bus) minimum-rate vote. The vendor kernel votes MIN_RATE per CPU level (acpuclock
 * axiclk: 61.44 MHz up to 245 MHz, 128 at 264/352, 120 at 480, 160 at 528). HBOOT leaves 61.44 MHz,
 * which halves memory bandwidth (memcpy 66 -> 151 MB/s, Wi-Fi 0.6 -> 1.2 MB/s at 160 MHz).
 * hero_clk.ebi1_min_khz:
 *   not given: 160000 at probe; once the cpufreq driver (acpuclock-hero.c) runs, the vote follows
 *              the CPU level (the vendor's behaviour: the bus drops with the CPU);
 *   N > 0:     N at probe and a floor under every cpufreq level vote (max(level, N));
 *   0:         no vote at all, from probe or cpufreq (HBOOT's rate stays).
 * Never above 160000.
 */
static unsigned int ebi1_min_khz = 160000;
static bool ebi1_min_given;

static int ebi1_min_set(const char *val, const struct kernel_param *kp)
{
	int rc = param_set_uint(val, kp);

	if (!rc)
		ebi1_min_given = true;
	return rc;
}
static const struct kernel_param_ops ebi1_min_ops = { .set = ebi1_min_set, .get = param_get_uint };
module_param_cb(ebi1_min_khz, &ebi1_min_ops, &ebi1_min_khz, 0444);
MODULE_PARM_DESC(ebi1_min_khz, "EBI1 minimum in kHz (default 160000, then per CPU level once cpufreq runs; N: floor; 0: no vote)");

/* MIN_RATE vote for EBI1 (P_EBI1_CLK = 3); returns the readback in Hz or a negative error */
static long pcom_ebi1_vote(unsigned int khz)
{
	unsigned int id = 3, rate = khz * 1000;
	int ret = msm_proc_comm(PCOM_CLKCTL_RPC_MIN_RATE, &id, &rate);

	if (ret || (int)id < 0)
		return ret ? ret : (int)id;
	id = 3;
	ret = msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &id, NULL);
	return ret ? ret : (long)id;
}

/* hero_clk.ebi1_vote (write kHz, test knob for the INT power steps): one MIN_RATE vote now, outside the
 * cpufreq levels (the next level change votes again); 0 = no minimum. Read: that vote's readback in Hz. */
static long ebi1_vote_hz;

static int ebi1_vote_set(const char *val, const struct kernel_param *kp)
{
	unsigned int khz;
	int rc = kstrtouint(val, 0, &khz);

	if (rc)
		return rc;
	if (khz > 160000)
		return -EINVAL;
	ebi1_vote_hz = pcom_ebi1_vote(khz);
	pr_info("hero_clk: ebi1_vote %u kHz: readback %ld Hz\n", khz, ebi1_vote_hz);
	return ebi1_vote_hz < 0 ? (int)ebi1_vote_hz : 0;
}

static int ebi1_vote_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%ld\n", ebi1_vote_hz);
}
static const struct kernel_param_ops ebi1_vote_ops = { .set = ebi1_vote_set, .get = ebi1_vote_get };
module_param_cb(ebi1_vote, &ebi1_vote_ops, NULL, 0644);

long hero_clk_ebi1_level(unsigned int level_khz)
{
	unsigned int khz = level_khz;

	if (ebi1_min_given) {
		if (!ebi1_min_khz || ebi1_min_khz > 160000)	/* no vote (probe refused > 160000 too) */
			return 0;
		khz = max(khz, ebi1_min_khz);
	}
	return pcom_ebi1_vote(min(khz, 160000U));
}

static int pcom_prepare(struct clk_hw *hw)
{
	unsigned int id = to_pcom(hw)->id;
	int rc = msm_proc_comm(PCOM_CLKCTL_RPC_ENABLE, &id, NULL);

	return rc < 0 ? rc : ((int)id < 0 ? -EINVAL : 0);
}

static void pcom_unprepare(struct clk_hw *hw)
{
	unsigned int id = to_pcom(hw)->id;

	msm_proc_comm(PCOM_CLKCTL_RPC_DISABLE, &id, NULL);
}

static int pcom_is_prepared(struct clk_hw *hw)
{
	unsigned int id = to_pcom(hw)->id;

	return msm_proc_comm(PCOM_CLKCTL_RPC_ENABLED, &id, NULL) ? 0 : !!id;
}

static unsigned long pcom_recalc_rate(struct clk_hw *hw, unsigned long parent)
{
	unsigned int id = to_pcom(hw)->id;

	return msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &id, NULL) ? 0 : id;
}

static int pcom_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	/* the modem rounds on its own (3.4 pc_clk_round_rate); only the clock's rate range applies */
	req->rate = clamp(req->rate, req->min_rate, req->max_rate);
	return 0;
}

static int pcom_set_rate(struct clk_hw *hw, unsigned long rate, unsigned long parent)
{
	unsigned int id = to_pcom(hw)->id, r = rate;
	int rc = msm_proc_comm(PCOM_CLKCTL_RPC_SET_RATE, &id, &r);

	return rc < 0 ? rc : ((int)id < 0 ? -EINVAL : 0);
}

static const struct clk_ops pcom_clk_ops = {
	.prepare	= pcom_prepare,
	.unprepare	= pcom_unprepare,
	.is_prepared	= pcom_is_prepared,
	.recalc_rate	= pcom_recalc_rate,
	.determine_rate	= pcom_determine_rate,
	.set_rate	= pcom_set_rate,
};

static struct clk_hw *pcom_hws[NCLK];

static struct clk_hw *pcom_of_get(struct of_phandle_args *a, void *data)
{
	unsigned int id = a->args[0];

	return id < NCLK && pcom_hws[id] ? pcom_hws[id] : ERR_PTR(-EINVAL);
}

static void pcom_l3_dump(const char *when)
{
	unsigned int i;

	for (i = 1; i < NCLK; i++) {
		unsigned int e = i, r = i;

		msm_proc_comm(PCOM_CLKCTL_RPC_ENABLED, &e, NULL);
		msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &r, NULL);
		pr_info("hero-l3 clk %s %s enable=%u rate=%u\n", when, pcom_names[i], !!e, r);
	}
}

/* hero_clk.state (read): every PCOM clock as the modem sees it now, whoever turned it on (the modem's own
 * users included), in the format of the 3.4 capture (docs/baseline-3.4/capture/c4/capture/clk.txt) */
static int pcom_state_get(char *buf, const struct kernel_param *kp)
{
	unsigned int i;
	int n = 0;

	if (!pcom_hws[1])
		return -ENODEV;
	for (i = 1; i < NCLK; i++) {
		unsigned int e = i, r = i;

		if (msm_proc_comm(PCOM_CLKCTL_RPC_ENABLED, &e, NULL))
			e = -1;
		if (msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &r, NULL))
			r = 0;
		n += sysfs_emit_at(buf, n, "%s enable=%d rate=%u\n", pcom_names[i], (int)e < 0 ? -1 : !!e, r);
	}
	return n;
}
static const struct kernel_param_ops pcom_state_ops = { .get = pcom_state_get };
module_param_cb(state, &pcom_state_ops, NULL, 0444);

static void pcom_ebi1_min_rate(struct device *dev)
{
	unsigned int id = 3, rate, before = 3, after = 3; /* P_EBI1_CLK */
	int ret;

	if (!ebi1_min_khz)
		return;
	if (ebi1_min_khz > 160000) {
		dev_warn(dev, "ebi1_clk min rate %u kHz exceeds 160000 kHz; leaving unchanged\n",
			 ebi1_min_khz);
		return;
	}
	rate = ebi1_min_khz * 1000;
	ret = msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &before, NULL);
	if (ret || (int)before < 0) {
		dev_warn(dev, "ebi1_clk initial rate unavailable: %d; skipping min rate vote\n",
			 ret ? ret : (int)before);
		return;
	}
	ret = msm_proc_comm(PCOM_CLKCTL_RPC_MIN_RATE, &id, &rate);
	if (ret || (int)id < 0) {
		dev_warn(dev, "ebi1_clk min rate %u kHz rejected: %d (before %u Hz)\n",
			 ebi1_min_khz, ret ? ret : (int)id, before);
		return;
	}
	ret = msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &after, NULL);
	if (ret || (int)after < 0) {
		dev_warn(dev, "ebi1_clk min rate %u kHz accepted, readback failed: %d\n",
			 ebi1_min_khz, ret ? ret : (int)after);
		return;
	}
	dev_info(dev, "ebi1_clk min rate %u kHz: rate %u -> %u Hz\n",
		 ebi1_min_khz, before, after);
	if (after < ebi1_min_khz * 1000)
		dev_warn(dev, "ebi1_clk readback below requested minimum\n");
}

static int pcom_clk_probe(struct platform_device *pdev)
{
	unsigned int i;
	int ret;

	ret = msm_proc_comm_wait_ready();
	if (ret)
		return ret;
	for (i = 1; i < NCLK; i++) {
		struct pcom_clk *c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
		struct clk_init_data init = {
			.name = pcom_names[i], .ops = &pcom_clk_ops,
			.flags = CLK_IGNORE_UNUSED | CLK_GET_RATE_NOCACHE,
		};

		if (!c)
			return -ENOMEM;
		c->id = i;
		c->hw.init = &init;
		ret = devm_clk_hw_register(&pdev->dev, &c->hw);
		if (ret)
			return ret;
		clk_hw_register_clkdev(&c->hw, pcom_names[i], NULL);
		/* UART DM: 3.4 msm_serial_hs never asks the modem for less than 7.3728 MHz (UARTCLK: <= 460800
		 * baud is a divisor of it). msm_serial asks for 16 x baud (1.8432 MHz at 115200), which the
		 * modem does not give: L8 t2, chip silent. With the floor, msm_serial picks 7.3728 MHz / 4. */
		if (i == 34 || i == 35)
			clk_hw_set_rate_range(&c->hw, 7372800, ULONG_MAX);
		pcom_hws[i] = &c->hw;
	}
	ret = devm_of_clk_add_hw_provider(&pdev->dev, pcom_of_get, NULL);
	if (ret)
		return ret;
	dev_info(&pdev->dev, "%zu proc_comm clocks\n", NCLK - 1);
	pcom_ebi1_min_rate(&pdev->dev);
	if (l3check) {
		static const char *const want[] = { "usb_hs_clk", "usb_hs_p_clk" };

		pcom_l3_dump("boot");
		for (i = 0; i < ARRAY_SIZE(want); i++) {
			struct clk *k = clk_get(NULL, want[i]);

			if (IS_ERR(k) || clk_prepare_enable(k))
				pr_err("hero-l3 clk %s: enable failed\n", want[i]);
			else
				pr_info("hero-l3 clk set %s enabled: enable=%d rate=%lu\n", want[i],
					__clk_is_enabled(k) || clk_hw_is_prepared(__clk_get_hw(k)), clk_get_rate(k));
		}
	}
	return ret;
}

static const struct of_device_id pcom_clk_of[] = {
	{ .compatible = "qcom,msm7x00-pcom-clocks" },
	{ }
};

static struct platform_driver pcom_clk_driver = {
	.probe = pcom_clk_probe,
	.driver = { .name = "msm7x00-pcom-clk", .of_match_table = pcom_clk_of },
};
static int __init pcom_clk_init(void)
{
	return platform_driver_register(&pcom_clk_driver);
}
arch_initcall(pcom_clk_init);

/* Unused clocks HBOOT leaves running (L3 t1 readback): the 3D core at 122.88 MHz, MDC, UART1, UART3. No LTS
 * driver or DT node uses them, and 3.4 (clock_late_init, 22 clocks) and 2.6.35 (15) switched unused clocks
 * off; every clock here carries CLK_IGNORE_UNUSED, so on LTS they ran forever (INT d1b drain: screen-off base
 * ~16 %/h against 3.4's 5.8). Switched off once, at late_initcall_sync; a later clk_prepare() turns one on
 * again through the normal ops. hero_clk.off_unused=0 keeps HBOOT's state. Audio (pcm, codecs, adsp), bus
 * (ebi1, ebi2, pbus, adm, imem) and every clock a DT node names are never touched here.
 */
static bool off_unused = true;
module_param(off_unused, bool, 0444);
MODULE_PARM_DESC(off_unused, "switch off unused clocks HBOOT left on: grp_3d, mdc, uart1, uart3 (default 1)");

static int __init pcom_clk_off_unused(void)
{
	static const unsigned int ids[] = { 8, 13, 31, 33 };	/* grp_3d_clk, mdc_clk, uart1_clk, uart3_clk */
	unsigned int i, id;

	if (!off_unused || !pcom_hws[1])	/* no provider: nothing registered */
		return 0;
	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		id = ids[i];
		if (msm_proc_comm(PCOM_CLKCTL_RPC_ENABLED, &id, NULL) || !id)
			continue;			/* off already, or no answer: leave it */
		id = ids[i];
		msm_proc_comm(PCOM_CLKCTL_RPC_DISABLE, &id, NULL);
		id = ids[i];
		pr_info("hero_clk: %s was left on by HBOOT, unused: off (now %s)\n", pcom_names[ids[i]],
			msm_proc_comm(PCOM_CLKCTL_RPC_ENABLED, &id, NULL) ? "?" : (id ? "ON" : "off"));
	}
	return 0;
}
late_initcall_sync(pcom_clk_off_unused);
