// SPDX-License-Identifier: GPL-2.0
/*
 * HTC Hero (MSM7200A) ARM11 clock scaling as a cpufreq driver.
 *
 * Source: port-3.4/m9/acpuclock-arm11.c (Hero M9 9b, PASS on hardware: every level verified with the
 *         PMU cycle counter, 300 random switches, 0 PLL/VDD failures), itself the vendor 2.6.35 driver
 *         (msm72xx_tbl, CONFIG_TURBO_MODE: PLL0 245.76, PLL1 960, PLL2 1056 MHz) restricted to:
 *   - table rows <= 528 MHz, none of the "OC" rows that rewrite the PLL2 L value: A11S_CLK_CTL_PLL2 is
 *     never written, and scaling is refused unless it reads the vendor 0x37 (1056 MHz) at init;
 *   - the vendor switching sequence unchanged: PLL request through proc_comm before a PLL is used,
 *     VDD raised before / lowered after (A11S_VDD_SVS_PLEVEL, read back), the source switch through
 *     the idle SRC0/SRC1 field, AHB divider ordering, WT_ST_CNT, 256 MHz largest step, loops_per_jiffy
 *     per step (udelay is a CPU loop on this board), unused PLLs released afterwards;
 *   - the bus vote per level as the vendor's axiclk_khz: EBI1 minimum rate through clk-pcom
 *     (hero_clk_ebi1_level(), which applies the hero_clk.ebi1_min_khz floor).
 * Not here: the vendor's SWFI / power-collapse rate changes (cpuidle work).
 * Bus vote hysteresis (INT s8: EBI1 at 160 instead of 61.44 MHz costs ~76 mA; ondemand jumps to 528 on
 * every short burst): a raise of the EBI1 vote waits hero_acpu.ebi1_defer_ms (default 200) and is dropped
 * if the CPU has come back down by then; a lower vote applies at once. 0 = the vendor behaviour (vote with
 * the switch). ebi1_stats: raises sent, raises skipped, and the time spent voted above the 61.44 floor.
 *
 * Overclock (hero-art D96, opt-in): hero_acpu.oc_khz=N on the cmdline adds the vendor's "OC" rows up to N kHz
 * (576000, 614400, 652800, 691200: PLL2 L 0x1e/0x20/0x22/0x24 x 19.2 MHz, the CPU on PLL2 undivided, VDD level
 * 6 as at 528 MHz, AHB = CPU/4). They stay out of reach until hero_acpu.oc_allow=1 (written at run time; the
 * verify hook caps the policy at 528000 otherwise), so ondemand never meets them at boot. Unlike the vendor,
 * PLL2 is retuned only while the CPU runs from PLL1 (480 MHz): every move into or out of an OC row goes through
 * that row, the L value is written, then 200 us before PLL2 is used. Leaving the OC rows restores L 0x37.
 * hero_acpu.enable=0: do not register (HBOOT's clock and clk-pcom's boot-time bus vote stay as they are).
 * Counters and probes: /sys/module/hero_acpu/parameters/{cur,ebi1,pmu,n_*}.
 */
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/hero_crumb.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>
#include "pcom.h"
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "hero_acpu."

#define CSR(off)		((void __iomem *)(HC_IO_CSR + (off)))	/* board static map, phys 0xc0100000 */
#define A11S_CLK_CNTL		CSR(0x100)
#define A11S_CLK_SEL		CSR(0x104)
#define A11S_VDD_SVS_PLEVEL	CSR(0x124)
#define CLK_CTL_PHYS		0xa8600000
#define A11S_CLK_CTL_PLL2_OFF	0x33c
#define PLL2_L_VENDOR		0x37	/* 55 x 19.2 = 1056 MHz */

#define ACPU_PLL_TCXO	-1
#define ACPU_PLL_0	0
#define ACPU_PLL_1	1
#define ACPU_PLL_2	2

/* vendor hero_clock_data (CONFIG_TURBO_MODE) */
#define ACPU_SWITCH_TIME_US	20
#define MAX_SPEED_DELTA_KHZ	256000
#define VDD_SWITCH_TIME_US	62

struct acpu_speed {
	unsigned int a11clk_khz;
	int pll;
	unsigned int src_sel;
	unsigned int src_div;
	unsigned int ahbclk_khz;
	unsigned int ahbclk_div;
	int vdd;
	unsigned int axiclk_khz;	/* EBI1 minimum for this level */
	short down, up;			/* steps for jumps > MAX_SPEED_DELTA_KHZ */
	u8 pll2_l;			/* OC rows: PLL2 L value (0: the vendor 0x37) */
};

/* 3.4 M9 9b table: vendor rows 0..7 and 9, 'up' indices that pointed at removed OC rows -> 8 (528000) */
static const struct acpu_speed acpu_tbl[] = {
/* 0*/	{  19200, ACPU_PLL_TCXO, 0, 0,  19200, 0, 0,  30720, 0,  3 },
/* 1*/	{ 122880, ACPU_PLL_0,    4, 1,  61440, 1, 3,  61440, 0,  4 },
/* 2*/	{ 160000, ACPU_PLL_1,    1, 5,  53333, 2, 3,  61440, 0,  6 },
/* 3*/	{ 176000, ACPU_PLL_2,    2, 5,  88000, 1, 3,  61440, 0,  6 },
/* 4*/	{ 245760, ACPU_PLL_0,    4, 0,  81920, 2, 4,  61440, 0,  6 },
/* 5*/	{ 264000, ACPU_PLL_2,    2, 3,  88000, 2, 3, 128000, 0,  8 },
/* 6*/	{ 352000, ACPU_PLL_2,    2, 2,  88000, 3, 5, 128000, 0,  8 },
/* 7*/	{ 480000, ACPU_PLL_1,    1, 1, 120000, 3, 6, 120000, 0,  8 },
/* 8*/	{ 528000, ACPU_PLL_2,    2, 1, 132000, 3, 6, 160000, 0, -1 },
/* OC rows (vendor msm72xx_tbl 12/14/16/18), reached only through row 7 (acpu_set_rate) */
/* 9*/	{ 576000, ACPU_PLL_2,    2, 0, 144000, 3, 6, 160000, 7, -1, 0x1e },
/*10*/	{ 614400, ACPU_PLL_2,    2, 0, 153600, 3, 6, 160000, 7, -1, 0x20 },
/*11*/	{ 652800, ACPU_PLL_2,    2, 0, 163200, 3, 6, 160000, 7, -1, 0x22 },
/*12*/	{ 691200, ACPU_PLL_2,    2, 0, 172800, 3, 6, 160000, 7, -1, 0x24 },
	{ 0 }
};
#define ROW_PLL1_480	7
#define BASE_MAX_KHZ	528000
#define is_oc(s)	((s)->pll2_l != 0)

/* cpufreq levels = 3.4 9b (all PMU-verified there); never above 528000 */
static struct cpufreq_frequency_table freq_table[] = {
	{ .frequency = 176000 }, { .frequency = 245760 }, { .frequency = 264000 },
	{ .frequency = 352000 }, { .frequency = 480000 }, { .frequency = 528000 },
	{ .frequency = CPUFREQ_TABLE_END }, { .frequency = CPUFREQ_TABLE_END },	/* room for 4 OC rows */
	{ .frequency = CPUFREQ_TABLE_END }, { .frequency = CPUFREQ_TABLE_END },
	{ .frequency = CPUFREQ_TABLE_END },
};
#define FREQ_BASE_ROWS	6

static unsigned int oc_khz;
module_param(oc_khz, uint, 0444);
MODULE_PARM_DESC(oc_khz, "highest overclock row in the cpufreq table (cmdline; 0 = none, as the vendor's 528000)");
static unsigned int n_oc_in, n_oc_out;
module_param(n_oc_in, uint, 0444);
module_param(n_oc_out, uint, 0444);
static unsigned int n_l_rewrite;
module_param(n_l_rewrite, uint, 0444);
static bool oc_allow;
static int set_oc_allow(const char *val, const struct kernel_param *kp)
{
	int rc = param_set_bool(val, kp);

	if (!rc)
		cpufreq_update_policy(0);	/* re-run verify: lift or restore the 528000 cap */
	return rc;
}
static const struct kernel_param_ops oc_allow_ops = { .set = set_oc_allow, .get = param_get_bool };
module_param_cb(oc_allow, &oc_allow_ops, &oc_allow, 0644);
MODULE_PARM_DESC(oc_allow, "1: the OC rows may be used (the policy is capped at 528000 otherwise)");

static const struct acpu_speed *cur_speed;
static DEFINE_MUTEX(acpu_lock);
static void __iomem *clk_ctl;
static unsigned long lpj_ref;		/* loops_per_jiffy at the handoff speed */
static unsigned int lpj_ref_khz;
static int ebi1_hz;			/* readback after the last vote (0: none sent, <0: error) */
static unsigned int voted_khz;		/* level of the last vote sent */

#define EBI1_FLOOR_KHZ	61440
static unsigned int ebi1_defer_ms = 200;
module_param(ebi1_defer_ms, uint, 0644);
MODULE_PARM_DESC(ebi1_defer_ms, "delay before raising the EBI1 vote after a speed-up (0: with the switch)");
static unsigned int n_raise, n_raise_skipped;
static u64 high_ns, high_since;		/* time voted above the floor */
static void ebi1_raise_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(ebi1_raise_work, ebi1_raise_fn);

static bool enable = true;
module_param(enable, bool, 0444);
static int debug;
module_param(debug, int, 0644);
static unsigned int n_switch, n_steps, n_pll_on, n_pll_off, n_pll_fail, n_vdd, n_vdd_fail, n_ebi1_fail;
module_param(n_switch, uint, 0444);
module_param(n_steps, uint, 0444);
module_param(n_pll_on, uint, 0444);
module_param(n_pll_off, uint, 0444);
module_param(n_pll_fail, uint, 0444);
module_param(n_vdd, uint, 0444);
module_param(n_vdd_fail, uint, 0444);
module_param(n_ebi1_fail, uint, 0444);

static int get_cur(char *buf, const struct kernel_param *kp)
{
	const struct acpu_speed *s = cur_speed;

	return sysfs_emit(buf, "%u pll=%d vdd=%d axi=%u plevel=0x%x cntl=0x%08x sel=0x%x pll2_l=0x%x\n",
			  s ? s->a11clk_khz : 0, s ? s->pll : -9, s ? s->vdd : -1, s ? s->axiclk_khz : 0,
			  readl(A11S_VDD_SVS_PLEVEL), readl(A11S_CLK_CNTL), readl(A11S_CLK_SEL),
			  clk_ctl ? readl(clk_ctl + A11S_CLK_CTL_PLL2_OFF) : 0);
}
static const struct kernel_param_ops cur_ops = { .get = get_cur };
module_param_cb(cur, &cur_ops, NULL, 0444);

/* last vote's readback and the live EBI1 rate from the modem */
static int get_ebi1(char *buf, const struct kernel_param *kp)
{
	unsigned int id = 3;	/* P_EBI1_CLK */
	int rc = msm_proc_comm(PCOM_CLKCTL_RPC_RATE, &id, NULL);

	return sysfs_emit(buf, "voted_readback=%d live=%d\n", ebi1_hz, rc ? rc : (int)id);
}
static const struct kernel_param_ops ebi1_ops = { .get = get_ebi1 };
module_param_cb(ebi1, &ebi1_ops, NULL, 0444);

/* frequency check (as 3.4 9b): CCNT (PMNC.D: CPU cycles / 64; set up by hero_crumb) against ktime
 * (the DGT clocksource, independent of the CPU clock); read twice under a busy loop */
static int get_pmu(char *buf, const struct kernel_param *kp)
{
	u32 pmnc, ccnt;
	u64 ns;
	unsigned long flags;

	local_irq_save(flags);
	asm volatile("mrc p15, 0, %0, c15, c12, 0" : "=r" (pmnc));
	asm volatile("mrc p15, 0, %0, c15, c12, 1" : "=r" (ccnt));
	ns = ktime_get_ns();
	local_irq_restore(flags);
	return sysfs_emit(buf, "ns=%llu ccnt=%u pmnc=0x%x\n", ns, ccnt, pmnc);
}
static const struct kernel_param_ops pmu_ops = { .get = get_pmu };
module_param_cb(pmu, &pmu_ops, NULL, 0444);

static int pll_request(unsigned int id, unsigned int on)
{
	int rc = msm_proc_comm(PCOM_CLKCTL_RPC_PLL_REQUEST, &id, &on);

	if (rc < 0)
		n_pll_fail++;
	else if (on)
		n_pll_on++;
	else
		n_pll_off++;
	return rc;
}

static void pll2_set_l(u8 l)
{
	writel(l, clk_ctl + A11S_CLK_CTL_PLL2_OFF);
	udelay(200);
}

static int set_vdd(int vdd)
{
	writel((1 << 7) | (vdd << 3), A11S_VDD_SVS_PLEVEL);
	udelay(VDD_SWITCH_TIME_US);
	if ((readl(A11S_VDD_SVS_PLEVEL) & 7) != vdd) {
		n_vdd_fail++;
		return -EIO;
	}
	n_vdd++;
	return 0;
}

/* vendor acpuclk_set_div, minus the PLL2 L block (never needed: init refuses a non-vendor L value) */
static void set_div(const struct acpu_speed *s)
{
	u32 ctl, sel, ahb = (readl(A11S_CLK_SEL) >> 1) & 3;

	if (s->ahbclk_div > ahb) {
		sel = readl(A11S_CLK_SEL) & ~(3 << 1);
		writel(sel | (s->ahbclk_div << 1), A11S_CLK_SEL);
	}
	if (!(readl(A11S_CLK_SEL) & 1)) {	/* SRC0 live: program SRC1, then select it */
		ctl = readl(A11S_CLK_CNTL) & ~(7 << 4);
		writel(ctl | (s->src_sel << 4), A11S_CLK_CNTL);
		ctl = readl(A11S_CLK_CNTL) & ~0xf;
		writel(ctl | s->src_div, A11S_CLK_CNTL);
		writel(readl(A11S_CLK_SEL) | 1, A11S_CLK_SEL);
	} else {				/* SRC1 live: program SRC0, then select it */
		ctl = readl(A11S_CLK_CNTL) & ~(7 << 12);
		writel(ctl | (s->src_sel << 12), A11S_CLK_CNTL);
		ctl = readl(A11S_CLK_CNTL) & ~(0xf << 8);
		writel(ctl | (s->src_div << 8), A11S_CLK_CNTL);
		writel(readl(A11S_CLK_SEL) & ~1, A11S_CLK_SEL);
	}
	if (s->ahbclk_div < ahb) {
		sel = readl(A11S_CLK_SEL) & ~(3 << 1);
		writel(sel | (s->ahbclk_div << 1), A11S_CLK_SEL);
	}
}

/* under acpu_lock */
static void ebi1_vote(const struct acpu_speed *s)
{
	u64 now = ktime_get_ns();
	long r = hero_clk_ebi1_level(s->axiclk_khz);

	if (r < 0)
		n_ebi1_fail++;
	ebi1_hz = r;
	if (voted_khz > EBI1_FLOOR_KHZ && high_since)
		high_ns += now - high_since;
	high_since = s->axiclk_khz > EBI1_FLOOR_KHZ ? now : 0;
	if (s->axiclk_khz > voted_khz)
		n_raise++;
	voted_khz = s->axiclk_khz;
}

static void ebi1_raise_fn(struct work_struct *w)
{
	mutex_lock(&acpu_lock);
	if (cur_speed && cur_speed->axiclk_khz > voted_khz)
		ebi1_vote(cur_speed);
	mutex_unlock(&acpu_lock);
}

/* under acpu_lock, after a switch to tgt */
static void ebi1_follow(const struct acpu_speed *tgt)
{
	if (tgt->axiclk_khz == voted_khz) {
		if (cancel_delayed_work(&ebi1_raise_work))
			n_raise_skipped++;
	} else if (tgt->axiclk_khz < voted_khz || !ebi1_defer_ms) {
		if (cancel_delayed_work(&ebi1_raise_work))
			n_raise_skipped++;
		ebi1_vote(tgt);
	} else {
		/* a raise: only if the CPU is still up when the delay runs out (keeps the first deadline) */
		queue_delayed_work(system_wq, &ebi1_raise_work, msecs_to_jiffies(ebi1_defer_ms));
	}
}

static int get_ebi1_stats(char *buf, const struct kernel_param *kp)
{
	u64 h;

	mutex_lock(&acpu_lock);
	h = high_ns + (high_since ? ktime_get_ns() - high_since : 0);
	mutex_unlock(&acpu_lock);
	return sysfs_emit(buf, "raises=%u skipped=%u high_ms=%llu voted_khz=%u defer_ms=%u\n",
			  n_raise, n_raise_skipped, div_u64(h, NSEC_PER_MSEC), voted_khz, ebi1_defer_ms);
}
static const struct kernel_param_ops ebi1_stats_ops = { .get = get_ebi1_stats };
module_param_cb(ebi1_stats, &ebi1_stats_ops, NULL, 0444);

/* vendor acpuclk_set_rate(SETRATE_CPUFREQ), under acpu_lock; never called across an OC boundary except to or
 * from row 7 */
static int switch_to(const struct acpu_speed *tgt)
{
	const struct acpu_speed *strt = cur_speed, *cur = cur_speed;
	unsigned int plls = 0, pll;
	int rc = 0;

	if (tgt == cur)
		return 0;
	if (strt->pll != ACPU_PLL_TCXO)
		plls |= 1 << strt->pll;
	if (strt->pll != tgt->pll && tgt->pll != ACPU_PLL_TCXO) {
		rc = pll_request(tgt->pll, 1);
		if (rc < 0) {
			pr_err("acpuclock: PLL%d enable failed (%d)\n", tgt->pll, rc);
			goto out;
		}
		plls |= 1 << tgt->pll;
	}
	if (tgt->vdd > cur->vdd) {
		rc = set_vdd(tgt->vdd);
		if (rc < 0) {
			pr_err("acpuclock: VDD %d failed\n", tgt->vdd);
			goto out;
		}
	}
	writel(readl(A11S_CLK_CNTL) | (100 << 16), A11S_CLK_CNTL);	/* WT_ST_CNT */

	while (cur != tgt) {
		int d = abs((int)cur->a11clk_khz - (int)tgt->a11clk_khz);

		if (d > MAX_SPEED_DELTA_KHZ) {
			int i = tgt->a11clk_khz > cur->a11clk_khz ? cur->up : cur->down;

			if (i < 0) {
				rc = -EINVAL;
				goto out;
			}
			cur = &acpu_tbl[i];
		} else {
			cur = tgt;
		}
		if (cur->pll != ACPU_PLL_TCXO && !(plls & (1 << cur->pll))) {
			rc = pll_request(cur->pll, 1);
			if (rc < 0) {
				pr_err("acpuclock: PLL%d enable failed (%d)\n", cur->pll, rc);
				goto out;
			}
			plls |= 1 << cur->pll;
		}
		/* PLL2 rows: the L value must be the one this row expects before the CPU runs from it (an OC L with
		 * the /2 divider is only slow; the vendor L undivided would be 1056 MHz) */
		if (cur->pll == ACPU_PLL_2) {
			u32 want = cur->pll2_l ? cur->pll2_l : PLL2_L_VENDOR;
			u32 l = readl(clk_ctl + A11S_CLK_CTL_PLL2_OFF);

			/* the modem programs PLL2 back to the vendor L when it turns PLL2 on from off (s13-oc2: 7 of 13
			 * entries saw 0x37 after the request): set it again now that PLL2 is on, while the CPU still
			 * runs from another PLL, then check once more */
			if (l != want && cur_speed->pll != ACPU_PLL_2) {
				pll2_set_l(want);
				n_l_rewrite++;
				l = readl(clk_ctl + A11S_CLK_CTL_PLL2_OFF);
			}
			if (l != want) {
				pr_err("acpuclock: PLL2 L 0x%x, row %u wants 0x%x: not switching\n", l,
				       cur->a11clk_khz, cur->pll2_l ? cur->pll2_l : PLL2_L_VENDOR);
				rc = -EIO;
				goto out;
			}
		}
		set_div(cur);
		cur_speed = cur;
		n_steps++;
		loops_per_jiffy = cpufreq_scale(lpj_ref, lpj_ref_khz, cur->a11clk_khz);
		udelay(ACPU_SWITCH_TIME_US);
	}
	n_switch++;

	ebi1_follow(tgt);

	plls &= ~(1 << tgt->pll);
	for (pll = ACPU_PLL_0; pll <= ACPU_PLL_2; pll++)
		if (plls & (1 << pll)) {
			rc = pll_request(pll, 0);
			if (rc < 0) {
				pr_err("acpuclock: PLL%d disable failed (%d)\n", pll, rc);
				goto out;
			}
		}
	if (tgt->vdd < strt->vdd && set_vdd(tgt->vdd) < 0)
		pr_err("acpuclock: cannot drop VDD to %d\n", tgt->vdd);
	if (debug)
		pr_info("acpuclock: %u -> %u kHz\n", strt->a11clk_khz, tgt->a11clk_khz);
out:
	return rc;
}

static int acpu_set_rate(unsigned int khz)
{
	const struct acpu_speed *tgt, *via = &acpu_tbl[ROW_PLL1_480];
	int rc = 0;

	for (tgt = acpu_tbl; tgt->a11clk_khz; tgt++)
		if (tgt->a11clk_khz == khz)
			break;
	if (!tgt->a11clk_khz || (is_oc(tgt) && (!oc_allow || tgt->a11clk_khz > oc_khz)))
		return -EINVAL;
	mutex_lock(&acpu_lock);
	if (tgt == cur_speed)
		goto out;
	if (is_oc(cur_speed)) {			/* leave the OC rows: PLL1, then PLL2 back to the vendor L */
		rc = switch_to(via);
		if (rc)
			goto out;
		pll2_set_l(PLL2_L_VENDOR);
		n_oc_out++;
	}
	if (is_oc(tgt)) {			/* enter: from PLL1, retune the idle PLL2, then use it */
		rc = switch_to(via);
		if (rc)
			goto out;
		pll2_set_l(tgt->pll2_l);
		n_oc_in++;
	}
	rc = switch_to(tgt);
out:
	mutex_unlock(&acpu_lock);
	return rc;
}

static int hero_cpufreq_target(struct cpufreq_policy *policy, unsigned int index)
{
	return acpu_set_rate(freq_table[index].frequency);
}

static unsigned int hero_cpufreq_get(unsigned int cpu)
{
	return cur_speed ? cur_speed->a11clk_khz : 0;
}

static int hero_cpufreq_verify(struct cpufreq_policy_data *policy)
{
	if (!oc_allow)
		cpufreq_verify_within_limits(policy, 0, BASE_MAX_KHZ);
	return cpufreq_generic_frequency_table_verify(policy);
}

static int hero_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->freq_table = freq_table;
	policy->cpuinfo.transition_latency = 1000 * 1000;	/* ns: PLL requests through proc_comm */
	return 0;
}

static struct cpufreq_driver hero_cpufreq_driver = {
	.verify		= hero_cpufreq_verify,
	.target_index	= hero_cpufreq_target,
	.get		= hero_cpufreq_get,
	.init		= hero_cpufreq_init,
	.name		= "hero-acpu",
};

static int __init hero_acpu_init(void)
{
	const struct acpu_speed *s;
	u32 sel, div, pll2_l;
	int rc;

	if (!of_machine_is_compatible("htc,hero") || !enable)
		return 0;
	rc = msm_proc_comm_wait_ready();
	if (rc)
		return rc;
	clk_ctl = ioremap(CLK_CTL_PHYS, SZ_4K);
	if (!clk_ctl)
		return -ENOMEM;
	/* the live source (vendor: SEL bit 0 clear -> the [14:12]/[11:8] fields) */
	if (!(readl(A11S_CLK_SEL) & 1)) {
		sel = (readl(A11S_CLK_CNTL) >> 12) & 7;
		div = (readl(A11S_CLK_CNTL) >> 8) & 0xf;
	} else {
		sel = (readl(A11S_CLK_CNTL) >> 4) & 7;
		div = readl(A11S_CLK_CNTL) & 0xf;
	}
	for (s = acpu_tbl; s->a11clk_khz; s++)
		if (s->src_sel == sel && s->src_div == div)
			break;
	pll2_l = readl(clk_ctl + A11S_CLK_CTL_PLL2_OFF);
	if (!s->a11clk_khz || pll2_l != PLL2_L_VENDOR) {
		pr_warn("acpuclock: sel %u div %u PLL2 L 0x%x: not a known state, no scaling\n", sel, div, pll2_l);
		return -ENODEV;
	}
	cur_speed = s;
	lpj_ref = loops_per_jiffy;
	lpj_ref_khz = s->a11clk_khz;
	ebi1_vote(s);
	if (oc_khz) {
		const struct acpu_speed *o;
		int n = FREQ_BASE_ROWS;

		for (o = acpu_tbl; o->a11clk_khz; o++)
			if (is_oc(o) && o->a11clk_khz <= oc_khz)
				freq_table[n++].frequency = o->a11clk_khz;
		pr_info("acpuclock: overclock rows up to %u kHz in the table (%d), oc_allow=%d\n",
			oc_khz, n - FREQ_BASE_ROWS, oc_allow);
	}
	pr_info("acpuclock: ACPU at %u kHz (vdd %d, plevel 0x%x, PLL2 L 0x%x), EBI1 %d Hz\n",
		s->a11clk_khz, s->vdd, readl(A11S_VDD_SVS_PLEVEL), pll2_l, ebi1_hz);
	return cpufreq_register_driver(&hero_cpufreq_driver);
}
late_initcall(hero_acpu_init);
