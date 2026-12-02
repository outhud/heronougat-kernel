// SPDX-License-Identifier: GPL-2.0
/*
 * hero_crumb.c — HTC Hero early-boot breadcrumb ring (HCRB) v2, restart chain and FIQ watchdog:
 * the 6.x LTS port of m4/kernel/hero_crumb.c (2.6.35 collector / 3.4 port).
 *
 * Source: m4/kernel/hero_crumb.c (v2.2: slot layout, records, restart chain, FIQ watchdog), rewritten
 *         for 6.x (no mach/msm_iomap.h, no proc_comm.h, DT boot: r2 is a DTB, not ATAGs).
 * Why:    the LTS bring-up has no serial console. Every stage writes a CRC-checked record into SMI
 *         RAM that survives a soft restart and a chip reset with USB attached; the 2.6.35 collector
 *         and tools/m4_crumbs.py read it unchanged. The restart chain (proc_comm RESET_CHIP ->
 *         PS_HOLD -> jump to HBOOT) and the FIQ watchdog work from setup_arch on, so a boot that
 *         stops, panics, faults or hangs with IRQs off comes back to fastboot by itself.
 *
 * States (hc_state):
 *   0  nothing yet
 *   1  start_kernel .. paging_init: our own 1 MiB sections (HC_IO_*) in swapper_pg_dir
 *   3  inside paging_init (devicemaps_init clears the sections): records are dropped
 *   2  board .map_io called hero_crumb_map_io(): static map of the same sections, same VAs
 *  -1  off
 *
 * Early exceptions: right after early_fixmap_init (setup_arch) a page of our own is mapped at the
 * high vectors 0xffff0000 (a PTE in the fixmap table). Any exception before the real vectors exist
 * records HC_EXC/HC_EXC_LR/HC_EXC_FAR and runs the restart chain. paging_init replaces it with the
 * kernel's vectors; hero_crumb_vectors() then puts our FIQ handler into them (set_fiq_handler).
 *
 * Cmdline (from the DTB /chosen/bootargs, which the decompressor filled from the HBOOT ATAG):
 *   hero_crumb.fail=STAGE:TYPE  TYPE = hang|panic|reset|pcreset|fault|hwreset|jump0 (default panic)
 *   hero_crumb.tag=XXXX         per-attempt identity (<= 15 chars)
 *   hero_crumb.reason=HEX       RESET_CHIP reason (default 0x77665500 = HBOOT fastboot)
 *   hero_crumb.rst=MASK         restart chain before the jump (default 3): 1 proc_comm, 2 PS_HOLD
 *   hero_crumb.wdog=N[,ps]      FIQ watchdog, N s (needs nohz=off); armed in setup_arch
 *   hero_crumb.sub=MASK         subsystem mask (HCS_*), default all
 *   hero_crumb.tickchk=0|1, hero_crumb.stall=N, panic=N, nohz=off
 *   hero_crumb.life=N           panic -> restart chain N s after boot, whatever userland does (0 = off)
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/string.h>
#include <linux/jiffies.h>
#include <linux/ioport.h>
#include <linux/reboot.h>
#include <linux/irqflags.h>
#include <linux/delay.h>
#include <linux/hero_crumb.h>
#include <linux/sched/debug.h>
#include <linux/moduleparam.h>
#include <linux/panic.h>
#include <linux/io.h>
#include <linux/libfdt.h>
#include <linux/pgtable.h>
#include <linux/workqueue.h>
#include <asm/cacheflush.h>
#include <asm/proc-fns.h>
#include <asm/setup.h>
#include <asm/memory.h>
#include <asm/fiq.h>
#include <asm/idmap.h>
#include <asm/tlbflush.h>
#include <asm/system_misc.h>
#include <asm/mach/map.h>
#include <asm/domain.h>
#include "hero_crumb_build.h"		/* #define HERO_CRUMB_BUILD "lts-..." (tools/lts/build.sh) */

extern unsigned int __atags_pointer;	/* r2 from the decompressor: the DTB */
extern void *vectors_page;

struct hc_rec {
	u16 stage, seq;
	u32 jif, arg, crc;
};
struct hc_slot {
	u32 magic, ver, boot_seq, nrec;
	char build[64];
	char tag[16];
	u32 fail_stage, fail_type, flags, hdr_crc;
	struct hc_rec rec[HC_RECS];
	u32 live_magic, live_fn, live_n, live_crc;
};

static int hc_state;
static volatile struct hc_slot *hc_slot;
static unsigned int hc_slot_idx, hc_nrec, hc_seq;
static unsigned int hc_fail_stage, hc_fail_type;
static unsigned int hc_reason = 0x77665500;	/* "bootloader" */
static char hc_tag[16];
static unsigned int hc_rst_mask = 3;
static unsigned int hc_sub = ~0u;
static unsigned int hc_live_n;
static unsigned long hc_live_jif;
static int hc_boot_done;
static int hc_nohz_off;
static unsigned int hc_wdog_secs;
static int hc_wdog_ps;
static volatile int hc_wdog_armed;
static u32 hc_wdog_ticks;
static u32 hc_kick_count, hc_kick_jif, hc_kicks;	/* L6: last kick (DGT COUNT, jiffies), number of kicks */
static int hc_tickchk = 1;
static unsigned int hc_stall_s = 30;
static unsigned int hc_life_s;	/* hero_crumb.life=N: panic -> restart chain N s after boot (L9, 0 = off) */
static int hc_in_chain;
static unsigned int hc_smsm_apps;	/* hero_crumb.smsm=HEX, 0 = the kernel's own value */

static const char *const hc_names[HC_NSTAGES] = {
	"none", "start_kernel", "fixup", "setup_arch", "map_io", "paging_init",
	"trap_init", "mm_init", "init_irq", "time_init", "irqs_on", "console_init",
	"calibrate", "rest_init", "kernel_init", "init_machine", "ram_console",
	"late_initcall", "pre_init",
	"reserve", "init_early", "b_init_irq", "b_timer", "initcall", "panic", "oops", "oops_lr",
	"restart", "ccnt", "pmnc", "pre_paging", "setup_done", "parse_args", "sched_init", "vfs_init",
	"pcom", "pcom_done", "user",
	"timeout", "tick", "wdog_arm", "wdog", "wdog_lr", "wdog_psr",
	"smem_peek", "sub", "smsm", "usb", "reason",
	"atags", "atag_mem", "atag_memsz", "dtb", "initrd", "exc", "exc_lr", "exc_far",
	"fixmap", "machine", "dbgc", "vec", "jump_from",
};
static const char *const hc_tmo_names[] = { "?", "pcom_ready", "pcom_done", "smem", "modem_crash",
	"uart", "tick", "stall", "life" };
static const char *const hc_fail_names[HCF_N] = { "none", "hang", "panic", "reset", "pcreset",
	"fault", "hwreset", "jump0" };

/* CRC-32/IEEE (= zlib), bitwise: no tables, no dependencies, usable before anything else */
static u32 hc_crc(const volatile void *p, unsigned int n)
{
	const volatile u8 *s = p;
	u32 c = 0xffffffff;
	int k;

	while (n--) {
		c ^= *s++;
		for (k = 0; k < 8; k++)
			c = (c & 1) ? 0xedb88320 ^ (c >> 1) : c >> 1;
	}
	return ~c;
}

static inline void hc_dsb(void)
{
	asm volatile("mcr p15, 0, %0, c7, c10, 4" : : "r" (0) : "memory");
}

/* ---------------------------------------------------------------------------------------------
 * Mappings. State 1: 1 MiB section descriptors written into swapper_pg_dir by hand (ARMv6 short
 * descriptor, XP=1: type 0b10, B=C=TEX=0 -> strongly ordered, XN, AP=01 kernel RW, DOMAIN_KERNEL).
 * State 2: the same VAs as static mappings (iotable_init from the board's .map_io).
 * ------------------------------------------------------------------------------------------- */
static const struct { unsigned long va, pa; } hc_io[] = {
	{ HC_IO_SMI, HC_PHYS_SMI }, { HC_IO_SMEM, HC_PHYS_SMEM },
	{ HC_IO_GPIO1, HC_PHYS_GPIO1 }, { HC_IO_GPIO2, HC_PHYS_GPIO2 },
	{ HC_IO_VIC, HC_PHYS_VIC }, { HC_IO_CSR, HC_PHYS_CSR },
};

static void hc_tlb_flush(void)
{
	hc_dsb();
	asm volatile("mcr p15, 0, %0, c8, c7, 0" : : "r" (0) : "memory");	/* inv unified TLB */
	asm volatile("mcr p15, 0, %0, c7, c5, 4" : : "r" (0) : "memory");	/* flush prefetch */
}

static void __init hc_early_map(void)
{
	u32 *pgd = (u32 *)swapper_pg_dir;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hc_io); i++) {
		u32 *e = &pgd[hc_io[i].va >> 20];

		*e = (hc_io[i].pa & 0xfff00000) | (1 << 10) | (DOMAIN_KERNEL << 5) | (1 << 4) | 2;
		asm volatile("mcr p15, 0, %0, c7, c10, 1" : : "r" (e) : "memory");	/* clean D line */
	}
	hc_tlb_flush();
	hc_state = 1;
}

void __init hero_crumb_map_io(void)
{
	static struct map_desc d[ARRAY_SIZE(hc_io)] __initdata;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hc_io); i++) {
		d[i].virtual = hc_io[i].va;
		d[i].pfn = __phys_to_pfn(hc_io[i].pa);
		d[i].length = SZ_1M;
		/* MT_DEVICE for SMI too: 6.x MT_UNCACHED sections carry no AP bits (QEMU proof: the
		 * first crumb after map_io took a section permission fault). = 3.4's ioremap_nocache */
		d[i].type = MT_DEVICE;
	}
	iotable_init(d, ARRAY_SIZE(d));
	if (hc_state >= 0)
		hc_state = 2;
	{	/* proc_comm words as the modem left them: MDM_STATUS | APP_COMMAND<<8 | MDM_COMMAND<<16 | APP_STATUS<<24 */
		void __iomem *b = (void __iomem *)HC_IO_SMEM;

		hero_crumb_arg(HC_SMEM_PEEK, (readl(b + 0x14) & 0xff) | (readl(b + 0x00) & 0xff) << 8 |
			       (readl(b + 0x10) & 0xff) << 16 | (readl(b + 0x04) & 0xff) << 24);
	}
	hero_crumb_arg(HC_SUB, hc_sub);
}

/* ------------------------------------------------------------------------------------------- */
static unsigned int hc_parse_u(const char *s, int base, const char **end)
{
	unsigned int v = 0;

	if (base == 16 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
		s += 2;
	for (;; s++) {
		unsigned int d;

		if (*s >= '0' && *s <= '9')
			d = *s - '0';
		else if (base == 16 && *s >= 'a' && *s <= 'f')
			d = *s - 'a' + 10;
		else if (base == 16 && *s >= 'A' && *s <= 'F')
			d = *s - 'A' + 10;
		else
			break;
		v = v * base + d;
	}
	if (end)
		*end = s;
	return v;
}

static int hc_word_eq(const char *s, const char *w)
{
	while (*w && *s == *w)
		s++, w++;
	return !*w && (*s == ':' || *s == ' ' || *s == 0);
}

static void hc_parse(const char *cl)
{
	const char *p;
	unsigned int i;

	for (p = cl; p && *p; p++) {
		if (p != cl && p[-1] != ' ')
			continue;
		if (!strncmp(p, "hero_crumb.fail=", 16)) {
			const char *v = p + 16, *t;

			if (*v >= '0' && *v <= '9')
				hc_fail_stage = hc_parse_u(v, 10, NULL);
			else
				for (i = 1, hc_fail_stage = 0; i < HC_NSTAGES; i++)
					if (hc_word_eq(v, hc_names[i]))
						hc_fail_stage = i;
			for (t = v; *t && *t != ' ' && *t != ':'; t++)
				;
			hc_fail_type = HCF_PANIC;
			if (*t == ':')
				for (i = 1; i < HCF_N; i++)
					if (hc_word_eq(t + 1, hc_fail_names[i]))
						hc_fail_type = i;
		} else if (!strncmp(p, "hero_crumb.tag=", 15)) {
			for (i = 0; i < sizeof(hc_tag) - 1 && p[15 + i] > ' '; i++)
				hc_tag[i] = p[15 + i];
			hc_tag[i] = 0;
		} else if (!strncmp(p, "hero_crumb.reason=", 18)) {
			hc_reason = hc_parse_u(p + 18, 16, NULL);
		} else if (!strncmp(p, "hero_crumb.rst=", 15)) {
			hc_rst_mask = hc_parse_u(p + 15, 10, NULL);
		} else if (!strncmp(p, "hero_crumb.smsm=", 16)) {
			hc_smsm_apps = hc_parse_u(p + 16, 16, NULL);
		} else if (!strncmp(p, "hero_crumb.sub=", 15)) {
			hc_sub = hc_parse_u(p + 15, 16, NULL);
		} else if (!strncmp(p, "hero_crumb.wdog=", 16)) {
			const char *e;

			hc_wdog_secs = hc_parse_u(p + 16, 10, &e);
			if (hc_wdog_secs > 120)
				hc_wdog_secs = 120;	/* DGT 19.2 MHz: 32-bit match wraps at 223 s */
			hc_wdog_ps = e && e[0] == ',' && e[1] == 'p';
		} else if (!strncmp(p, "hero_crumb.tickchk=", 19)) {
			hc_tickchk = p[19] != '0';
		} else if (!strncmp(p, "hero_crumb.stall=", 17)) {
			hc_stall_s = hc_parse_u(p + 17, 10, NULL);
		} else if (!strncmp(p, "hero_crumb.life=", 16)) {
			hc_life_s = hc_parse_u(p + 16, 10, NULL);
		} else if (!strncmp(p, "nohz=off", 8) && (p[8] == ' ' || !p[8])) {
			hc_nohz_off = 1;
		} else if (!strncmp(p, "panic=", 6)) {
			/* honour panic= from the first crumb (core_param parses it only after setup_arch) */
			if (p[6] == '-')
				panic_timeout = -(int)hc_parse_u(p + 7, 10, NULL);
			else
				panic_timeout = hc_parse_u(p + 6, 10, NULL);
		}
	}
}

/* the cmdline from the DTB the decompressor handed over (FDT mapped at FDT_FIXED_BASE by head.S) */
static void __init hc_parse_dtb(void)
{
	const void *fdt;
	const char *bootargs;
	int node, len;

	if (!__atags_pointer)
		return;
	fdt = FDT_VIRT_BASE(__atags_pointer);
	if (fdt_magic(fdt) != FDT_MAGIC)
		return;
	node = fdt_path_offset(fdt, "/chosen");
	if (node < 0)
		return;
	bootargs = fdt_getprop(fdt, node, "bootargs", &len);
	if (bootargs && len > 0 && bootargs[len - 1] == 0)
		hc_parse(bootargs);
}

/* What HBOOT handed over: its ATAG list at the boot.img tags_addr (unchanged by the decompressor) */
static void __init hc_atags(void)
{
	const struct tag *t = __va(HC_ATAGS_PHYS), *end = __va(HC_ATAGS_PHYS + 0x1000);
	unsigned int n = 0, nmem = 0, initrd = 0, cmdlen = 0;
	u32 mstart = 0, msize = 0, istart = 0;

	if (t->hdr.tag != ATAG_CORE) {
		hero_crumb_arg(HC_ATAGS, t->hdr.tag & 0x7fff);	/* no ATAG_CORE: bit 15 clear */
		return;
	}
	for (; t < end && t->hdr.size >= 2 && t->hdr.size < 0x400 && n < 64; t = tag_next(t)) {
		n++;
		if (t->hdr.tag == ATAG_MEM && !nmem++) {
			mstart = t->u.mem.start;
			msize = t->u.mem.size;
		} else if (t->hdr.tag == ATAG_MEM) {
			nmem++;
		} else if (t->hdr.tag == ATAG_INITRD2 || t->hdr.tag == ATAG_INITRD) {
			initrd = t->hdr.tag == ATAG_INITRD2 ? 1 : 2;
			istart = t->u.initrd.start;
		} else if (t->hdr.tag == ATAG_CMDLINE) {
			cmdlen = strnlen(t->u.cmdline.cmdline, (t->hdr.size - 2) * 4);
		}
	}
	hero_crumb_arg(HC_ATAGS, (n & 0xff) | (min(nmem, 15u) << 8) | (initrd << 12) | (1 << 15) |
		       (min(cmdlen, 0xffffu) << 16));
	if (nmem) {
		hero_crumb_arg(HC_ATAG_MEM, mstart);
		hero_crumb_arg(HC_ATAG_MEMSZ, msize);
	}
	if (initrd)
		hero_crumb_arg(HC_INITRD, istart);
}

/* ------------------------------------------------------------------------------------------- */
static void hc_write_hdr(void)
{
	volatile struct hc_slot *s = hc_slot;
	unsigned int i;

	for (i = 0; i < sizeof(hc_tag); i++)
		s->tag[i] = hc_tag[i];
	s->fail_stage = hc_fail_stage;
	s->fail_type = hc_fail_type;
	s->hdr_crc = hc_crc(s, offsetof(struct hc_slot, hdr_crc));
	hc_dsb();
}

static void hc_open_slot(void)
{
	volatile u8 *base = (volatile u8 *)HC_VIRT;
	volatile struct hc_slot *s;
	u32 best = 0;
	unsigned int i;
	const char *b = HERO_CRUMB_BUILD;

	for (i = 0; i < HC_SLOTS; i++) {
		s = (volatile struct hc_slot *)(base + i * HC_SLOT_SZ);
		if (s->magic == HC_MAGIC &&
		    s->hdr_crc == hc_crc(s, offsetof(struct hc_slot, hdr_crc)) &&
		    s->boot_seq > best)
			best = s->boot_seq;
	}
	hc_slot_idx = (best + 1) % HC_SLOTS;
	s = (volatile struct hc_slot *)(base + hc_slot_idx * HC_SLOT_SZ);
	for (i = 0; i < HC_SLOT_SZ / 4; i++)
		((volatile u32 *)s)[i] = 0;
	s->magic = HC_MAGIC;
	s->ver = HC_VER;
	s->boot_seq = best + 1;
	s->nrec = 0;
	for (i = 0; i < sizeof(s->build) - 1 && b[i]; i++)
		s->build[i] = b[i];
	hc_slot = s;
	hc_write_hdr();
}

static int hc_rec_busy;	/* hc_rec writing a record (the FIQ sampler must not interleave) */
#define busy hc_rec_busy
static void hc_rec(unsigned int stage, u32 arg)
{
	volatile struct hc_rec *r;
	struct hc_rec t;
	unsigned int k;

	if (busy) {		/* a fault while writing a record (die -> HC_OOPS -> here): stop, never recurse */
		hc_state = -1;
		return;
	}
	/* L6 t6: proc_comm traffic filled the slot and the panic record was lost; keep the last 10
	 * records for everything but proc_comm / SMSM chatter */
	if (hc_nrec >= HC_RECS - 10 && (stage == HC_PCOM || stage == HC_PCOM_DONE || stage == HC_SMSM))
		return;
	busy = 1;
	/* full: the last 16 entries become a ring of the newest records (decoders sort by seq) */
	k = hc_nrec < HC_RECS ? hc_nrec : HC_RECS - 16 + (hc_nrec - HC_RECS) % 16;
	hc_nrec++;

	t.stage = stage;
	t.seq = hc_seq++;
	t.jif = (u32)jiffies;
	t.arg = arg;
	t.crc = hc_crc(&t, 12);
	r = &hc_slot->rec[k];
	r->stage = t.stage;
	r->seq = t.seq;
	r->jif = t.jif;
	r->arg = t.arg;
	r->crc = t.crc;
	hc_dsb();
	busy = 0;
}
#undef busy

/* ---------------------------------------------------------------------------------------------
 * Bounded waits on CP15 CCNT (ARM11 PMU: CPU-internal, works with IRQs off, before any timer)
 * ------------------------------------------------------------------------------------------- */
static u32 hc_ccnt(void)
{
	u32 pmnc, c;

	asm volatile("mrc p15, 0, %0, c15, c12, 0" : "=r" (pmnc));
	if (!(pmnc & 1))
		asm volatile("mcr p15, 0, %0, c15, c12, 0" : : "r" (0x9));
	asm volatile("mrc p15, 0, %0, c15, c12, 1" : "=r" (c));
	return c;
}

void hero_crumb_wait_start(struct hero_crumb_wait *w)
{
	w->last = hc_ccnt();
	w->el = 0;
}

int hero_crumb_wait_expired(struct hero_crumb_wait *w, unsigned int ms)
{
	u32 now = hc_ccnt();

	if ((s32)(now - w->last) > 0)
		w->el += now - w->last;
	w->last = now;
	return w->el >= ms * (HC_CCNT_HZ / 1000);
}

static void hc_spin_ms(unsigned int ms)
{
	struct hero_crumb_wait w;

	hero_crumb_wait_start(&w);
	while (!hero_crumb_wait_expired(&w, ms))
		;
}

void hero_crumb_timeout(unsigned int what, u32 detail, int fatal)
{
	hero_crumb_arg(HC_TIMEOUT, (what << 24) | (detail & 0xffffff));
	if (fatal)
		panic("hero_crumb: bounded wait expired: %s (0x%x)",
		      hc_tmo_names[what < ARRAY_SIZE(hc_tmo_names) ? what : 0], detail);
}

/* ---------------------------------------------------------------------------------------------
 * Restart chain (M4 p1b/p1c: the bare jump into HBOOT does not come back while AMSS is intact).
 *   rst bit 0: proc_comm RESET_CHIP, data1 = hc_reason (0x77665500 -> HBOOT fastboot), raw SMEM
 *              writes + A2M interrupt 6. The modem boots from scratch after HBOOT's handoff and
 *              shows READY only seconds later (4d), so wait <= 10 s for READY first.
 *   rst bit 1: PS_HOLD (GPIO 25) low: raw GPIO2 bank-1 OUT/OE (p1c: chip reset -> stock, RAM kept).
 *   then:      the 1:1 jump to phys 0 (last resort).
 * Works in state 1 (early sections) and state 2 (static map). Crumbs: HC_RESTART 0x300|MDM_STATUS
 * = RESET_CHIP sent; 0x500|APP_COMMAND = still alive 5 s later; 0x400 PS_HOLD low; 0x600 alive 3 s
 * later; 0x100 soft_restart via idmap; 0x200 early 1:1 jump.
 * ------------------------------------------------------------------------------------------- */
#define HC_SMEM_APP_COMMAND	0x00
#define HC_SMEM_APP_DATA1	0x08
#define HC_SMEM_APP_DATA2	0x0c
#define HC_SMEM_MDM_STATUS	0x14
#define HC_PCOM_RESET_CHIP	3
#define HC_PCOM_STATUS_READY	1
#define HC_GPIO_OUT_1		(HC_IO_GPIO2 + 0xc00 + 0x00)	/* gpio 16-42 */
#define HC_GPIO_OE_1		(HC_IO_GPIO2 + 0xc00 + 0x08)
#define HC_PS_HOLD_BIT		(1u << (25 - 16))
#define HC_A2M_PCOM		(HC_IO_CSR + 0x400 + 6 * 4)

static void hc_rst_pcom(void)
{
	void __iomem *b = (void __iomem *)HC_IO_SMEM;
	struct hero_crumb_wait w;
	u32 st;

	hero_crumb_wait_start(&w);
	while ((st = readl(b + HC_SMEM_MDM_STATUS)) != HC_PCOM_STATUS_READY &&
	       !hero_crumb_wait_expired(&w, 10000))
		;
	if (st != HC_PCOM_STATUS_READY) {
		hero_crumb_arg(HC_SMSM, readl(b + 0x23d8 + 1 * 4));
		hero_crumb_arg(HC_SMSM, readl(b + 0x23d8 + 3 * 4));
	}
	hero_crumb_arg(HC_RESTART, 0x300 | (st & 0xff));
	writel(HC_PCOM_RESET_CHIP, b + HC_SMEM_APP_COMMAND);
	writel(hc_reason, b + HC_SMEM_APP_DATA1);
	writel(0, b + HC_SMEM_APP_DATA2);
	hc_dsb();
	writel(1, (void __iomem *)HC_A2M_PCOM);
	hc_dsb();
	hc_spin_ms(5000);
	hero_crumb_arg(HC_RESTART, 0x500 | (readl(b + HC_SMEM_APP_COMMAND) & 0xff));
}

static void hc_rst_ps_hold(void)
{
	void __iomem *out = (void __iomem *)HC_GPIO_OUT_1, *oe = (void __iomem *)HC_GPIO_OE_1;

	hero_crumb_arg(HC_RESTART, 0x400);
	writel(readl(out) & ~HC_PS_HOLD_BIT, out);
	writel(readl(oe) | HC_PS_HOLD_BIT, oe);
	hc_dsb();
	hc_spin_ms(3000);
	hero_crumb_arg(HC_RESTART, 0x600);
}

/*
 * Before early_initcall(init_static_idmap) there is no idmap_pgd and soft_restart() would switch to
 * a NULL mm: write a 1:1 section for cpu_reset (cpu_v6_reset, .idmap.text) into the live table.
 */
static void hc_jump0_early(void)
{
	unsigned long pa = virt_to_phys((void *)cpu_reset);
	u32 ttb, *pgd;
	unsigned int i;

	asm volatile("mrc p15, 0, %0, c2, c0, 0" : "=r" (ttb));
	pgd = (u32 *)phys_to_virt(ttb & ~0x3fffUL);
	for (i = 0; i < 2; i++) {
		unsigned long sec = (pa & 0xfff00000UL) + (i << 20);
		u32 *e = &pgd[sec >> 20];

		*e = sec | (1 << 10) | (DOMAIN_KERNEL << 5) | 2;
		asm volatile("mcr p15, 0, %0, c7, c10, 1" : : "r" (e) : "memory");
	}
	hc_tlb_flush();
	flush_cache_all();
	cpu_proc_fin();
	flush_cache_all();
	((void (*)(unsigned long))pa)(0);	/* cpu_v6_reset(0): MMU off, branch to phys 0 */
}

static void hc_wdog_disarm(void);

void hero_crumb_jump0(void)
{
	hero_crumb_arg(HC_JUMP_FROM, (unsigned long)__builtin_return_address(0));
	local_irq_disable();
	local_fiq_disable();
	hc_wdog_disarm();	/* never hand HBOOT a live FIQ source */
	if (hc_in_chain++)	/* a fault inside the chain: go straight to the jump */
		goto jump;
	if (hc_state == 1 || hc_state == 2) {
		if (hc_rst_mask & 1)
			hc_rst_pcom();
		if (hc_rst_mask & 2)
			hc_rst_ps_hold();
	}
jump:
	if (idmap_pgd) {
		hero_crumb_arg(HC_RESTART, 0x100);
		soft_restart(0);
	}
	hero_crumb_arg(HC_RESTART, 0x200);
	hc_jump0_early();
	for (;;)
		barrier();
}

void hero_crumb_set_reason(u32 reason)
{
	hc_reason = reason;
	hero_crumb_arg(HC_REASON, reason);
}

unsigned int hero_crumb_smsm_apps(unsigned int dflt)
{
	return hc_smsm_apps ? hc_smsm_apps : dflt;
}

int hero_crumb_sub(unsigned int bits)
{
	return (hc_sub & bits) == bits;
}

/* ---------------------------------------------------------------------------------------------
 * FIQ watchdog (hero_crumb.wdog=N[,ps]; MSM7x00 has no apps watchdog). The DGT (CSR+0x10, free
 * running 19.2 MHz) raises IRQ 8 on COUNT == MATCH; the VIC routes IRQ 8 to FIQ; every timer tick
 * pushes MATCH N s ahead (hero_crumb_tick). Before a tick driver exists nothing kicks it: it fires
 * N s after arming, which bounds the whole early boot. Armed in setup_arch (hero_crumb_fixmap),
 * right after our early vector page exists; hero_crumb_vectors() moves the handler into the
 * kernel's vector page after paging_init. HW-proven on 2.6.35 (W1) and 3.4 (4d d5).
 * ------------------------------------------------------------------------------------------- */
#define HC_DGT(off)	((void __iomem *)(HC_IO_CSR + 0x10 + (off)))	/* MATCH 0, COUNT 4, ENABLE 8, CLEAR c */
#define HC_GPT(off)	((void __iomem *)(HC_IO_CSR + (off)))		/* MATCH 0, COUNT 4, ENABLE 8, CLEAR c */
#define HC_VIC(off)	((void __iomem *)(HC_IO_VIC + (off)))
#define HC_VIC_SELECT0	0x00
#define HC_VIC_SELECT1	0x04
#define HC_VIC_ENCLEAR0	0x20
#define HC_VIC_ENCLEAR1	0x24
#define HC_VIC_ENSET0	0x30
#define HC_VIC_TYPE0	0x40
#define HC_VIC_POL0	0x50
#define HC_VIC_MASTEREN	0x64
#define HC_VIC_CLEAR0	0xb0
#define HC_VIC_CLEAR1	0xb4
#define HC_WDOG_IRQ	8	/* INT_DEBUG_TIMER_EXP */
#define HC_DGT_HZ	19200000U

asmlinkage void hc_wdog_fire(u32 pc, u32 psr, u32 lr);
extern unsigned char hc_fiq_start[], hc_fiq_end[];
/* Our FIQ handler, copied to 0xffff001c. r0-r3 clobbered (never returns). Reads the interrupted
 * mode's lr (sys for usr), then runs C in SVC mode on the live kernel stack. */
asm(
"	.text\n"
"	.align	2\n"
"	.global	hc_fiq_start\n"
"hc_fiq_start:\n"
"	ldr	sp, 3f\n"		/* banked sp_fiq: our own small FIQ stack */
"	push	{r0-r3, ip, lr}\n"
"	sub	r0, lr, #4\n"		/* interrupted pc */
"	mrs	r1, spsr\n"
"	ldr	r3, 4f\n"
"	blx	r3\n"			/* hc_fiq_check(pc, psr): 0 = poll done, re-armed */
"	cmp	r0, #0\n"
"	pop	{r0-r3, ip, lr}\n"
"	subseq	pc, lr, #4\n"		/* return from FIQ */
"	sub	r0, lr, #4\n"
"	mrs	r1, spsr\n"
"	and	r3, r1, #0x1f\n"
"	cmp	r3, #0x10\n"
"	moveq	r3, #0x1f\n"
"	orr	r3, r3, #0xc0\n"
"	msr	cpsr_c, r3\n"
"	mov	r2, lr\n"
"	msr	cpsr_c, #0xd3\n"
"	ldr	r3, 1f\n"
"	blx	r3\n"
"2:	b	2b\n"
"1:	.word	hc_wdog_fire\n"
"3:	.word	hc_fiq_stack + 512\n"
"4:	.word	hc_fiq_check\n"
"	.global	hc_fiq_end\n"
"hc_fiq_end:\n"
);

/*
 * The FIQ is a 100 ms poll (DGT MATCH, re-armed here), not a 20 s alarm:
 *  - VIC unstick (L6 t15-t19, 2026-11-19): under SD PIO traffic the apps VIC sometimes stops raising
 *    nIRQ while enabled lines are pending (no handler entry for 50 ms with I=0; IN_SERVICE = 1). Reading
 *    VEC_RD (0xD0) and writing VEC_WR (0xD8) restarts it (t18: the tick resumed, nothing was lost).
 *    Condition: enabled lines pending and no IRQ handler entry since the previous poll.
 *  - watchdog: fire when the tick has not kicked for hc_wdog_secs (DGT time; the "DGT jump" of L6
 *    t6-t10 was this VIC stall seen from a sleeping CPU: the DGT is honest).
 */
#define HC_POLL_TICKS	(HC_DGT_HZ / 10)
u32 hc_fiq_stack[128] __aligned(8);
extern u32 hero_vic_count[];		/* irq-msm-vic.c: [64] = handler entries */
extern volatile u32 hero_vic_in_handler;
static u32 hc_poll_entries, hc_unstick, hc_polls;
asmlinkage int __used hc_fiq_check(u32 pc, u32 psr)
{
	u32 now = readl(HC_DGT(4)), ent = hero_vic_count[64];
	u32 st = (readl(HC_VIC(0x80)) & ~(1U << HC_WDOG_IRQ)) | readl(HC_VIC(0x84));

	if (!hc_wdog_armed)
		return 1;
	hc_polls++;
	if (st && ent && ent == hc_poll_entries && !hero_vic_in_handler) {
		u32 sv = readl(HC_VIC(0xe0));

		(void)readl(HC_VIC(0xd0));
		writel(0, HC_VIC(0xd8));
		hc_unstick++;
		if (hc_unstick <= 8 && !hc_rec_busy)
			hero_crumb_arg(HC_USER, 0x4abb0000 | (sv & 0xff) << 8 | (hc_unstick & 0xff));
	}
	hc_poll_entries = ent;
	if (now - hc_kick_count < hc_wdog_ticks) {
		writel(now + HC_POLL_TICKS, HC_DGT(0));
		writel(1U << HC_WDOG_IRQ, HC_VIC(HC_VIC_CLEAR0));
		return 0;
	}
	return 1;
}

static void hc_wdog_disarm(void)
{
	u32 bit = 1U << HC_WDOG_IRQ;

	if (!hc_wdog_armed)
		return;
	hc_wdog_armed = 0;
	writel(bit, HC_VIC(HC_VIC_ENCLEAR0));
	writel(readl(HC_VIC(HC_VIC_SELECT0)) & ~bit, HC_VIC(HC_VIC_SELECT0));
	writel(bit, HC_VIC(HC_VIC_CLEAR0));
}

asmlinkage void __used hc_wdog_fire(u32 pc, u32 psr, u32 lr)
{
	u32 now = readl(HC_DGT(4));

	u32 gm = readl(HC_GPT(0)), gc = readl(HC_GPT(4)), ge = readl(HC_GPT(8));

	hc_wdog_disarm();
	/*
	 * L6 t9 re-read (2026-11-19): the fire came in WFI one jiffy after the last kick, with the DGT
	 * exactly 20 s on: the DGT did not jump, the tick (GPT, IRQ 7) stopped and the CPU slept. Record
	 * why: GPT MATCH/COUNT/ENABLE and the VIC view of line 7 (raw, enabled, pending, in service).
	 * The crumb slot is full by now (16-record ring), so this replaces the DGT records of t9/t10.
	 */
	hero_crumb_arg(HC_USER, 0x4a6a0000 | (hc_unstick & 0xff) << 8 | (hc_kicks & 0xff));
	hero_crumb_arg(HC_USER, readl(HC_VIC(0x80)));	/* IRQ_STATUS0 (pending & enabled) */
	hero_crumb_arg(HC_USER, readl(HC_VIC(0xe0)) << 16 | (hero_vic_count[64] & 0xffff));
	hero_crumb_arg(HC_USER, gc - gm);		/* GPT: cycles past MATCH */
	(void)ge; (void)now;
	hero_crumb_arg(HC_WDOG, pc);
	hero_crumb_arg(HC_WDOG_LR, lr);
	hero_crumb_arg(HC_WDOG_PSR, psr);
	if (hc_wdog_ps && (hc_state == 1 || hc_state == 2))
		hc_rst_mask = 2;	/* ,ps: PS_HOLD only */
	hero_crumb_jump0();
}

static void hc_wdog_arm(int first)
{
	u32 bit = 1U << HC_WDOG_IRQ;

	if (!hc_nohz_off) {	/* NO_HZ idle would stop the kicks: refuse, say so */
		hero_crumb_arg(HC_WDOG_ARM, hc_wdog_secs | 0x8000);
		return;
	}
	hc_wdog_ticks = hc_wdog_secs * HC_DGT_HZ;
	if (first) {
		/* HBOOT's VIC state is unknown: nothing enabled, nothing routed to FIQ, nothing
		 * pending before we unmask FIQ (the irqchip driver resets the VIC again later) */
		writel(~0u, HC_VIC(HC_VIC_ENCLEAR0));
		writel(~0u, HC_VIC(HC_VIC_ENCLEAR1));
		writel(0, HC_VIC(HC_VIC_SELECT0));
		writel(0, HC_VIC(HC_VIC_SELECT1));
		writel(~0u, HC_VIC(HC_VIC_CLEAR0));
		writel(~0u, HC_VIC(HC_VIC_CLEAR1));
	}
	writel(bit, HC_VIC(HC_VIC_ENCLEAR0));
	if (!(readl(HC_DGT(8)) & 1))
		writel(1, HC_DGT(8));
	hc_kick_count = hero_dgt_read(HC_DGT(4));	/* the reference until the first tick */
	writel(hc_kick_count + HC_POLL_TICKS, HC_DGT(0));
	writel(readl(HC_VIC(HC_VIC_TYPE0)) | bit, HC_VIC(HC_VIC_TYPE0));	/* rising edge */
	writel(readl(HC_VIC(HC_VIC_POL0)) & ~bit, HC_VIC(HC_VIC_POL0));
	writel(bit, HC_VIC(HC_VIC_CLEAR0));
	writel(readl(HC_VIC(HC_VIC_SELECT0)) | bit, HC_VIC(HC_VIC_SELECT0));
	writel(readl(HC_VIC(HC_VIC_MASTEREN)) | 2, HC_VIC(HC_VIC_MASTEREN));
	hc_wdog_armed = 1;
	writel(bit, HC_VIC(HC_VIC_ENSET0));
	local_fiq_enable();
	hero_crumb_arg(HC_WDOG_ARM, hc_wdog_secs | (hc_wdog_ps ? 0x100 : 0) | (first ? 0x200 : 0));
}

/* ---------------------------------------------------------------------------------------------
 * Early vector page (setup_arch .. paging_init). Every vector: ldr pc, [pc, #0x18] -> a stub that
 * loads its number into r0 and goes to hc_vec_common (exception mode: lr, spsr), which switches to
 * SVC (IRQ+FIQ masked) and calls hc_early_exc(vec, lr, spsr). Never returns.
 * ------------------------------------------------------------------------------------------- */
asmlinkage void hc_early_exc(u32 vec, u32 lr, u32 spsr);
extern u32 hc_vecpage[];
asm(
"	.pushsection .data..page_aligned, \"aw\"\n"
"	.balign	4096\n"
"	.global	hc_vecpage\n"
"hc_vecpage:\n"
"	.rept	8\n"
"	ldr	pc, [pc, #0x18]\n"
"	.endr\n"
"	.word	hc_vec0, hc_vec1, hc_vec2, hc_vec3, hc_vec4, hc_vec5, hc_vec6, hc_vec7\n"
"	.balign	4096, 0\n"
"	.popsection\n"
"	.text\n"
"	.align	2\n"
"hc_vec0:	mov	r0, #0\n	b	hc_vec_common\n"
"hc_vec1:	mov	r0, #1\n	b	hc_vec_common\n"
"hc_vec2:	mov	r0, #2\n	b	hc_vec_common\n"
"hc_vec3:	mov	r0, #3\n	b	hc_vec_common\n"
"hc_vec4:	mov	r0, #4\n	b	hc_vec_common\n"
"hc_vec5:	mov	r0, #5\n	b	hc_vec_common\n"
"hc_vec6:	mov	r0, #6\n	b	hc_vec_common\n"
"hc_vec7:	mov	r0, #7\n	b	hc_vec_common\n"
"hc_vec_common:\n"
"	mov	r1, lr\n"
"	mrs	r2, spsr\n"
"	msr	cpsr_c, #0xd3\n"
"	ldr	r3, 3f\n"
"	blx	r3\n"
"4:	b	4b\n"
"3:	.word	hc_early_exc\n"
);

asmlinkage void __used hc_early_exc(u32 vec, u32 lr, u32 spsr)
{
	u32 fsr, far;

	if (vec == 7 && hc_wdog_armed) {	/* the watchdog, before the real vectors exist */
		hc_wdog_fire(lr - 4, spsr, 0);
		return;
	}
	if (vec == 3) {		/* prefetch abort: IFSR, IFAR */
		asm volatile("mrc p15, 0, %0, c5, c0, 1" : "=r" (fsr));
		asm volatile("mrc p15, 0, %0, c6, c0, 2" : "=r" (far));
	} else {		/* data abort and the rest: DFSR, DFAR */
		asm volatile("mrc p15, 0, %0, c5, c0, 0" : "=r" (fsr));
		asm volatile("mrc p15, 0, %0, c6, c0, 0" : "=r" (far));
	}
	hero_crumb_arg(HC_EXC, vec << 24 | (fsr & 0xfff) << 8 | (spsr & 0xff));
	hero_crumb_arg(HC_EXC_LR, lr);
	hero_crumb_arg(HC_EXC_FAR, far);
	hero_crumb_jump0();
}

/* right after early_fixmap_init(): a kernel-only, executable PTE for 0xffff0000 in the fixmap
 * table (bm_pte covers 0xffe00000-0xffffffff); devicemaps_init later maps the real vectors there */
void __init hero_crumb_fixmap(void)
{
	unsigned long va = 0xffff0000UL;
	pte_t *ptep = pte_offset_kernel(pmd_off_k(va), va);
	pte_t pte = pfn_pte(__phys_to_pfn(__pa(hc_vecpage)),
			    __pgprot(L_PTE_PRESENT | L_PTE_YOUNG | L_PTE_MT_WRITEBACK));

	set_pte_ext(ptep, pte, 0);
	hc_tlb_flush();
	asm volatile("mcr p15, 0, %0, c7, c5, 0" : : "r" (0) : "memory");	/* inv I-cache */
	hero_crumb_arg(HC_FIXMAP, pte_val(pte));
	if (hc_wdog_secs)
		hc_wdog_arm(1);
}

/* right after paging_init(): the kernel's vectors are live; put our FIQ handler into them */
void __init hero_crumb_vectors(void)
{
	if (!vectors_page)
		return;
	set_fiq_handler(hc_fiq_start, hc_fiq_end - hc_fiq_start);
	hero_crumb_arg(HC_VEC, (u32)vectors_page);
}

/*
 * Process-context heartbeat (LTS L4): the tick alone would keep kicking through an IRQ livelock
 * (a stuck level interrupt re-entering forever, the timer still served) or a CPU-bound kernel loop.
 * Once the heartbeat runs (late_initcall), the tick kicks only while a 1 s delayed work item in
 * process context has run within the watchdog period; otherwise the FIQ watchdog fires.
 */
static unsigned long hc_alive_jif;
static void hc_alive_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(hc_alive_work, hc_alive_fn);
static void hc_alive_fn(struct work_struct *w)
{
	hc_alive_jif = jiffies | 1;
	schedule_delayed_work(&hc_alive_work, HZ);
}

/*
 * L6 t9: a single DGT COUNT read can be wrong. With SD PIO traffic on the bus a kick read COUNT as
 * 0x14038840 when it was 0x2ae6e840 - 20 s worth - so MATCH landed 10 ms ahead and the watchdog fired
 * after 7 s. Read until two consecutive values agree (they normally differ by a few ticks).
 */
u32 hero_dgt_read(void __iomem *reg)
{
	u32 a = readl(reg), b;
	int i;

	for (i = 0; i < 8; i++) {
		b = readl(reg);
		if (b - a < 0x1000)	/* forward and close: both reads are good */
			return b;
		a = b;
	}
	return b;
}
EXPORT_SYMBOL_GPL(hero_dgt_read);

/* from the timer interrupt */
void hero_crumb_tick(void)
{
	if (hc_wdog_armed && !(hc_alive_jif &&
			       time_after(jiffies, hc_alive_jif + hc_wdog_secs * HZ - HZ))) {
		u32 c = hero_dgt_read(HC_DGT(4));
		static unsigned int njump;

		/* DGT jump detector: more than 0.5 s of DGT between two 10 ms ticks (up to 8 records) */
		if (hc_kicks && c - hc_kick_count > HC_DGT_HZ / 2 && njump < 8) {
			njump++;
			hero_crumb_arg(HC_USER, 0x4a500000 | (njump << 16) | ((u32)jiffies & 0xffff));
			hero_crumb_arg(HC_USER, c - hc_kick_count);
		}
		hc_kick_count = c;	/* the 100 ms FIQ poll owns MATCH */
		hc_kick_jif = jiffies;
		hc_kicks++;
	}
	if (hc_stall_s && !hc_boot_done && hc_live_jif &&
	    time_after(jiffies, hc_live_jif + hc_stall_s * HZ)) {
		hc_stall_s = 0;
		hero_crumb_timeout(HCT_STALL, hc_live_n, 1);
	}
	/* L9: a userland-independent bound on the whole boot (the new userland's own life timer is a
	 * shell script); same path as the stall check: HC_TIMEOUT record, panic, restart chain. */
	if (hc_life_s && time_after(jiffies, (unsigned long)INITIAL_JIFFIES + hc_life_s * HZ)) {
		unsigned int s = hc_life_s;

		hc_life_s = 0;
		/* where is everyone? (L9 t2/t3: init stalled before rcS, no hung-task report) */
		pr_emerg("hero_crumb: life %u s expired, task states:\n", s);
		show_state_filter(0);
		hero_crumb_timeout(HCT_LIFE, s, 1);
	}
}

/* right after local_irq_enable in start_kernel: does the tick run? (needs a timer driver) */
static void hc_irqs_on(void)
{
	if (hc_tickchk) {
		struct hero_crumb_wait w;
		unsigned long j0 = jiffies, j1;
		u32 c0;

		hero_crumb_wait_start(&w);
		while ((j1 = jiffies) == j0)
			if (hero_crumb_wait_expired(&w, 2000))
				hero_crumb_timeout(HCT_TICK, j0, 1);
		c0 = hc_ccnt();
		while (jiffies == j1)
			if (hero_crumb_wait_expired(&w, 4000))
				hero_crumb_timeout(HCT_TICK, 0x800000 | (j1 & 0x7fffff), 1);
		hero_crumb_arg(HC_TICK, hc_ccnt() - c0);
	}
	hc_live_jif = jiffies | 1;
}

static void hc_inject(unsigned int stage)
{
	u32 arg = HC_INJECT_ARG | hc_fail_type;

	hc_rec(stage, arg);
	switch (hc_fail_type) {
	case HCF_PANIC:
		panic("hero_crumb: injected panic at %s", hc_names[stage]);
	case HCF_RESET:
		machine_restart(NULL);
		break;
	case HCF_PCRESET:
		hc_rst_mask = 1;
		hero_crumb_jump0();
		break;
	case HCF_HWRESET:
		hc_rst_mask = 2;
		hero_crumb_jump0();
		break;
	case HCF_JUMP0:
		hero_crumb_jump0();
		break;
	case HCF_FAULT:
		*(volatile u32 *)0 = 0x0badf00d;
		break;
	default:
		break;
	}
	local_irq_disable();
	for (;;)
		barrier();
}

static void __init hc_first(void)
{
	u32 pmnc, ccnt;

	/* cycle counter before anything else: running + nonzero = no chip reset since the last kernel */
	asm volatile("mrc p15, 0, %0, c15, c12, 0" : "=r" (pmnc));
	asm volatile("mrc p15, 0, %0, c15, c12, 1" : "=r" (ccnt));
	hc_parse_dtb();
	hc_early_map();
	hc_open_slot();
	hc_rec(HC_START_KERNEL, 0);
	hc_rec(HC_PMNC, pmnc);
	hc_rec(HC_CCNT, ccnt);
	hc_rec(HC_DTB, __atags_pointer);
	hc_atags();
	if (!(pmnc & 1))
		asm volatile("mcr p15, 0, %0, c15, c12, 0" : : "r" (0x9));
}

void __ref hero_crumb_arg(unsigned int stage, unsigned int arg)
{
	if (hc_state < 0 || stage >= HC_NSTAGES)
		return;
	if (hc_state == 0) {
		if (stage != HC_START_KERNEL)
			return;
		hc_first();
		goto inject;
	}
	if (hc_state == 3)
		return;
	hc_rec(stage, stage == HC_CALIBRATE ? (u32)loops_per_jiffy : arg);
	if (stage == HC_IRQS_ON)
		hc_irqs_on();
	else if (stage == HC_PRE_INIT)
		hc_boot_done = 1;
inject:
	if (hc_fail_stage && stage == hc_fail_stage)
		hc_inject(stage);
}

void __init hero_crumb_pre_paging(void)
{
	hero_crumb(HC_PRE_PAGING);
	if (hc_state == 1)
		hc_state = 3;
}

void hero_crumb_live(unsigned long fn)
{
	volatile struct hc_slot *s = hc_slot;
	u32 t[3];

	if (hc_state != 2)
		return;
	t[0] = HC_LIVE_MAGIC;
	t[1] = fn;
	t[2] = ++hc_live_n;
	s->live_magic = t[0];
	s->live_fn = t[1];
	s->live_n = t[2];
	s->live_crc = hc_crc(t, 12);
	hc_dsb();
	hc_live_jif = jiffies | 1;
}

static int __init hero_crumb_late(void)
{
	BUILD_BUG_ON(sizeof(struct hc_slot) != HC_SLOT_SZ);
	BUILD_BUG_ON(offsetof(struct hc_slot, live_magic) != HC_LIVE_OFF);
	BUILD_BUG_ON(HC_SLOTS * HC_SLOT_SZ > HC_SIZE);
	request_mem_region(HC_PHYS, HC_SIZE, "hero_crumb");
	hero_crumb(HC_LATE_INITCALL);
	hc_alive_fn(NULL);	/* the watchdog now also needs process context to run */
	pr_info("hero_crumb: v%d state %d slot %u boot_seq %u recs %u initcalls %u build %s tag %s fail %s:%s wdog %u%s unstick %u\n",
		HC_VER, hc_state, hc_slot_idx, hc_slot ? hc_slot->boot_seq : 0, hc_nrec, hc_live_n,
		HERO_CRUMB_BUILD, hc_tag[0] ? hc_tag : "-",
		hc_names[hc_fail_stage < HC_NSTAGES ? hc_fail_stage : 0],
		hc_fail_names[hc_fail_type < HCF_N ? hc_fail_type : 0], hc_wdog_secs,
		hc_wdog_armed ? " armed" : "", hc_unstick);
	return 0;
}
late_initcall(hero_crumb_late);

/* userland crumb: echo VALUE > /sys/module/hero_crumb/parameters/user (HC_USER) */
static int hc_user_set(const char *val, const struct kernel_param *kp)
{
	unsigned long v;

	if (kstrtoul(val, 0, &v))
		return -EINVAL;
	hero_crumb_arg(HC_USER, (unsigned int)v);
	return 0;
}
static const struct kernel_param_ops hc_user_ops = { .set = hc_user_set };
module_param_cb(user, &hc_user_ops, NULL, 0200);

/* echo 1 > /sys/module/hero_crumb/parameters/jump: the restart chain right now (RESET_CHIP to fastboot),
 * without device shutdown. The harness's fallback when "adb reboot bootloader" does not come back
 * (L6 t3: the reboot blocked with wifi up). */
static int hc_jump_set(const char *val, const struct kernel_param *kp)
{
	hero_crumb_arg(HC_USER, 0x4a4d5030);	/* "JMP0" */
	hero_crumb_set_reason(0x77665500);
	hero_crumb_jump0();
	return 0;
}
static const struct kernel_param_ops hc_jump_ops = { .set = hc_jump_set };
module_param_cb(jump, &hc_jump_ops, NULL, 0200);

/* cat /sys/module/hero_crumb/parameters/wdog_stat: kicks, FIQ polls, VIC unsticks, last kick (jiffies, DGT) */
static int hc_wdog_stat_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "kicks=%u polls=%u unstick=%u kick_jif=%u kick_dgt=0x%08x now_jif=%lu now_dgt=0x%08x\n",
		       hc_kicks, hc_polls, hc_unstick, hc_kick_jif, hc_kick_count, jiffies, readl(HC_DGT(4)));
}
static const struct kernel_param_ops hc_wdog_stat_ops = { .get = hc_wdog_stat_get };
module_param_cb(wdog_stat, &hc_wdog_stat_ops, NULL, 0444);
