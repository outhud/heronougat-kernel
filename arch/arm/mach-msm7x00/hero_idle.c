// SPDX-License-Identifier: GPL-2.0
/*
 * HTC Hero (MSM7200A, ARM1136) cpuidle driver: LTS C8 stage 1.
 *
 * Source: 3.4 port-3.4/m9/idle.c (M7 7-0, M9 9c), the vendor 2.6.35 arch/arm/mach-msm/idle-v6.S
 *         msm_arch_idle (the non-7x27 path the Hero kernel runs).
 * Why:    7.3 without this idles through arm_pm_idle/cpu_v6_do_idle: a plain WFI with the caches on
 *         (CCNT stops, the core clock is gated; 3.4 M7 7-0 measured 96.5 % of the idle time gated).
 *         cpuidle adds per-state accounting (/sys/devices/system/cpu/cpu0/cpuidle/state0: usage, time)
 *         and is the place for the deeper modem-coupled state (power collapse, C8 README: not booted).
 *
 * One state, "WFI", with two entry sequences (hero_idle.mode, writable at run time, for an A/B in one
 * boot):
 *   0 = cpu_do_idle(): ARMv6 WFI with the caches on (what 7.3 did before this driver);
 *   1 = the vendor msm_arch_idle ("work around bugs with SWFI"): I/A/F masked, I+D caches off,
 *       I-cache invalidated, D-cache cleaned+invalidated, DSB, WFI, caches back on, ISB, CPSR restored.
 *       A masked IRQ or FIQ still ends the WFI; a pending FIQ (watchdog poll) is taken right after.
 * Wake-up accounting (hero_idle.stats): after the WFI, GPT COUNT - MATCH tells a tick wake (the GPT is the
 * oneshot tick; COUNT keeps running past MATCH until the handler disables it) from any other interrupt,
 * and how late the CPU came out for the tick, in 32 kHz GPT ticks (30.5 us).
 */
#include <linux/cpuidle.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/string.h>
#include <asm/cpuidle.h>
#include <asm/proc-fns.h>

#define GPT_PHYS		0xc0100000	/* CSR timers: GPT at +0x00 (MATCH 0, COUNT 4) */
#define GPT_MATCH		0x00
#define GPT_COUNT		0x04

static int mode;
module_param(mode, int, 0644);
MODULE_PARM_DESC(mode, "idle entry: 0 = ARMv6 WFI, caches on (default); 1 = vendor msm_arch_idle (caches off around WFI)");

static void __iomem *gpt;
#define NLAT 4
static unsigned long n_mode[2], n_tick, n_other, lat[NLAT];

/* vendor idle-v6.S msm_arch_idle, non-7x27 path (as 3.4 idle.c hero_msm_arch_idle) */
static void __cpuidle hero_vendor_wfi(void)
{
	asm volatile (
	"mrs	r2, cpsr                  /* save the CPSR state */ \n\t"
	"cpsid	iaf                       /* explicitly disable I,A and F */ \n\t"
	"mrc	p15, 0, r1, c1, c0, 0     /* read current CR    */ \n\t"
	"bic	r0, r1, #(1 << 2)         /* clear dcache bit   */ \n\t"
	"bic	r0, r0, #(1 << 12)        /* clear icache bit   */ \n\t"
	"mcr	p15, 0, r0, c1, c0, 0     /* disable d/i cache  */ \n\t"
	"mov	r0, #0 \n\t"
	"mcr	p15, 0, r0, c7, c5, 0     /* invalidate icache and flush BTC */ \n\t"
	"mcr	p15, 0, r0, c7, c14, 0    /* clean and invalidate dcache */ \n\t"
	"mcr	p15, 0, r0, c7, c10, 4    /* dsb                */ \n\t"
	"mcr	p15, 0, r0, c7, c0, 4     /* wait for interrupt */ \n\t"
	"mcr	p15, 0, r1, c1, c0, 0     /* restore d/i cache  */ \n\t"
	"mcr	p15, 0, r0, c7, c5, 4     /* isb                */ \n\t"
	"msr	cpsr_c, r2                /* restore the CPSR state */ \n\t"
	: : : "r0", "r1", "r2", "memory", "cc");
}

/* a COUNT read can be torn under bus load (timer-msm7x00.c, L6 t9): read until two agree */
static u32 __cpuidle gpt_count(void)
{
	u32 a = readl_relaxed(gpt + GPT_COUNT), b;
	int i;

	for (i = 0; i < 4; i++) {
		b = readl_relaxed(gpt + GPT_COUNT);
		if (a == b)
			break;
		a = b;
	}
	return a;
}

static int __cpuidle hero_idle_enter(struct cpuidle_device *dev, struct cpuidle_driver *drv, int index)
{
	int m = READ_ONCE(mode) == 1;
	u32 d;

	if (m)
		hero_vendor_wfi();
	else
		cpu_do_idle();
	n_mode[m]++;
	d = gpt_count() - readl_relaxed(gpt + GPT_MATCH);
	if (d < 0x8000) {		/* COUNT at or past MATCH: the tick woke us, d ticks late */
		n_tick++;
		lat[d < NLAT ? d : NLAT - 1]++;
	} else {
		n_other++;
	}
	return index;
}

static struct cpuidle_driver hero_idle_driver = {
	.name = "hero_idle",
	.owner = THIS_MODULE,
	.states[0] = {
		.enter			= hero_idle_enter,
		.exit_latency		= 1,
		.target_residency	= 1,
		.name			= "WFI",
		.desc			= "ARM1136 WFI (hero_idle.mode)",
	},
	.state_count = 1,
};

static int stats_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "mode %d entries wfi %lu vendor %lu wakes tick %lu other %lu tick_late_gpt 0:%lu 1:%lu 2:%lu 3+:%lu\n",
		       mode, n_mode[0], n_mode[1], n_tick, n_other, lat[0], lat[1], lat[2], lat[3]);
}

static int stats_set(const char *val, const struct kernel_param *kp)
{
	n_mode[0] = n_mode[1] = n_tick = n_other = 0;
	memset(lat, 0, sizeof(lat));
	return 0;
}

static const struct kernel_param_ops stats_ops = { .get = stats_get, .set = stats_set };
module_param_cb(stats, &stats_ops, NULL, 0644);	/* write anything: reset */

static int __init hero_idle_init(void)
{
	int ret;

	gpt = ioremap(GPT_PHYS, 0x10);
	if (!gpt)
		return -ENOMEM;
	ret = cpuidle_register(&hero_idle_driver, NULL);
	if (ret) {
		pr_err("hero_idle: cpuidle_register failed %d\n", ret);
		iounmap(gpt);
		return ret;
	}
	pr_info("hero_idle: cpuidle WFI state registered (mode %d)\n", mode);
	return 0;
}
device_initcall(hero_idle_init);
