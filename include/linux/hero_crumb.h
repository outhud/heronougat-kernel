/*
 * hero_crumb.h — HTC Hero early-boot breadcrumb ring (HCRB), v2 (Milestone 4), 6.x LTS port.
 *
 * LTS: same slot layout and stage numbers as the 2.6.35 collector and the 3.4 port (so
 * tools/m4_crumbs.py and the collector decode LTS boots unchanged); stages 49+ are new.
 *
 * Portable between the vendor 2.6.35 tree (collector) and the 3.4 port: the same file
 * goes to include/linux/hero_crumb.h, hero_crumb.c to arch/arm/mach-msm/. Hook lines are
 * plain hero_crumb()/hero_crumb_arg() calls; with CONFIG_HERO_CRUMB unset they compile away.
 * BOTH kernels must be built from the same version: the collector writes its own slot.
 *
 * Layout (little endian), shared with userland/heroinit/m3.c and tools/m4_crumbs.py:
 *   phys HC_PHYS, 8 slots x 1 KiB (v2; v1 was 8 x 512 B); one slot per boot
 *   (slot = boot_seq % 8, boot_seq = 1 + max valid boot_seq found), so the collector's
 *   own boot never overwrites the failed boot it is about to read.
 *   slot header (112 B, crc32 over the first 108 B):
 *     u32 magic "HCRB", ver(2), boot_seq, nrec; char build[64]; char tag[16];
 *     u32 fail_stage, fail_type, flags, hdr_crc
 *   56 records of 16 B (offset 112), each with its own crc32 over its first 12 B:
 *     u16 stage, seq; u32 jiffies; u32 arg; u32 crc
 *   live block (offset 1008, 16 B): u32 magic "LIVE", u32 last initcall fn (VA),
 *     u32 initcalls entered, u32 crc32 over the first 12 B. Overwritten in place on
 *     every initcall, so it names the initcall that was running when the boot died.
 */
#ifndef _LINUX_HERO_CRUMB_H
#define _LINUX_HERO_CRUMB_H
#include <linux/types.h>

enum hero_crumb_stage {
	HC_NONE = 0,
	HC_START_KERNEL,	/* 1  first line of start_kernel (MMU on, no page tables of ours) */
	HC_FIXUP,		/* 2  board .fixup (meminfo/ATAGs) */
	HC_SETUP_ARCH,		/* 3  setup_arch after parse_early_param */
	HC_MAP_IO,		/* 4  board .map_io, after the static mappings */
	HC_PAGING_INIT,		/* 5  setup_arch after paging_init */
	HC_TRAP_INIT,		/* 6  exception vectors installed */
	HC_MM_INIT,		/* 7  page/slab allocators up */
	HC_INIT_IRQ,		/* 8  init_IRQ (board .init_irq) done */
	HC_TIME_INIT,		/* 9  time_init (board .timer) done */
	HC_IRQS_ON,		/* 10 local_irq_enable in start_kernel */
	HC_CONSOLE_INIT,	/* 11 console_init (printk consoles may print) */
	HC_CALIBRATE,		/* 12 calibrate_delay done, arg = loops_per_jiffy */
	HC_REST_INIT,		/* 13 rest_init (about to spawn kernel_init) */
	HC_KERNEL_INIT,		/* 14 kernel_init, before the initcalls */
	HC_INIT_MACHINE,	/* 15 board .init_machine entry (arch_initcall) */
	HC_RAM_CONSOLE,		/* 16 ram_console registered (log now persists) */
	HC_LATE_INITCALL,	/* 17 late_initcall */
	HC_PRE_INIT,		/* 18 init_post, right before exec of /init */
	/* v2 (M4) */
	HC_RESERVE,		/* 19 board .reserve entry (memblock) */
	HC_INIT_EARLY,		/* 20 board .init_early entry (end of setup_arch) */
	HC_B_INIT_IRQ,		/* 21 board .init_irq entry */
	HC_B_TIMER,		/* 22 board .timer->init entry */
	HC_INITCALL,		/* 23 start of an initcall level, arg = level (0 early .. 7 late) */
	HC_PANIC,		/* 24 panic() entry, arg = caller address */
	HC_OOPS,		/* 25 die() entry, arg = faulting pc */
	HC_OOPS_LR,		/* 26 die(), arg = lr */
	HC_RESTART,		/* 27 board restart handler, arg = mode | 0x100 idmap | 0x200 early path */
	HC_CCNT,		/* 28 start_kernel: CP15 cycle counter at entry (survives a soft jump) */
	HC_PMNC,		/* 29 start_kernel: CP15 PMNC at entry (bit0 = counter was running) */
	HC_PRE_PAGING,		/* 30 right before paging_init (early section about to vanish) */
	HC_SETUP_DONE,		/* 31 start_kernel: setup_arch returned */
	HC_PARSE_ARGS,		/* 32 start_kernel: cmdline parsed (panic= etc. now set) */
	HC_SCHED_INIT,		/* 33 start_kernel: sched_init done */
	HC_VFS_INIT,		/* 34 start_kernel: vfs_caches_init done */
	HC_PCOM,		/* 35 proc_comm entry, arg = cmd | data1 << 16 (low 16 bits) */
	HC_PCOM_DONE,		/* 36 proc_comm exit, arg = cmd | rc << 16 | data1 low byte << 24 */
	HC_USER,		/* 37 userland crumb (/dev/hero_crumb write), arg = user value */
	/* v2.1 (M4 pre-mortem): bounded waits and the FIQ watchdog. Same slot layout. */
	HC_TIMEOUT,		/* 38 a bounded wait expired, arg = HCT_* << 24 | detail (24 bits) */
	HC_TICK,		/* 39 first timer tick seen, arg = CCNT ticks (CPU/64) in one jiffy */
	HC_WDOG_ARM,		/* 40 FIQ watchdog armed, arg = seconds | 0x100 ps | 0x8000 refused */
	HC_WDOG,		/* 41 FIQ watchdog fired, arg = interrupted pc */
	HC_WDOG_LR,		/* 42 FIQ watchdog fired, arg = interrupted mode's lr */
	HC_WDOG_PSR,		/* 43 FIQ watchdog fired, arg = interrupted cpsr */
	/* v2.2 (M4 4d) */
	HC_SMEM_PEEK,		/* 44 proc_comm words at map_io: MDM_STATUS | APP_COMMAND<<8 | MDM_COMMAND<<16 | APP_STATUS<<24 (low bytes) */
	HC_SUB,			/* 45 4d subsystem mask in force (hero_crumb.sub=), recorded at init_machine */
	HC_SMSM,		/* 46 SMSM shared state when proc_comm is not READY at restart: apps word, then modem word */
	HC_USB,			/* 47 M5 ci13xxx_hero probe progress: 1 clocks on, 2 PHY reset done, 3 udc_probe ok */
	HC_REASON,		/* 48 M5 reset reason the restart chain will send (0x77665500 fastboot, 0x776655aa normal) */
	/* v2.3 (LTS L1): 6.x boot path. Same slot layout. */
	HC_ATAGS,		/* 49 start_kernel: HBOOT ATAG list at phys 0x19200100: ntags | nmem << 8 | initrd2 << 12 | core ok << 15 | ATAG_CMDLINE len << 16 */
	HC_ATAG_MEM,		/* 50 first ATAG_MEM start (what HBOOT claims; the DT node is used instead) */
	HC_ATAG_MEMSZ,		/* 51 first ATAG_MEM size */
	HC_DTB,			/* 52 start_kernel: r2 = DTB phys (from the decompressor), 0 if none */
	HC_INITRD,		/* 53 ATAG_INITRD2 start (0x1a200000 expected), or DT linux,initrd-start */
	HC_EXC,			/* 54 exception before trap_init (early vector page): vector << 24 | spsr & 0xff | DFSR low 12 bits << 8 */
	HC_EXC_LR,		/* 55 early exception: lr of the exception mode (faulting pc + 4/8) */
	HC_EXC_FAR,		/* 56 early exception: DFAR (data abort) / IFAR */
	HC_FIXMAP,		/* 57 setup_arch: early_fixmap_init done, early vector page installed (arg = pte) */
	HC_MACHINE,		/* 58 setup_arch: setup_machine_fdt matched (arg = mdesc address) */
	HC_DBGC,		/* 59 DBGC ram_console registered (arg = old start | old size << 16, in 64 B units) */
	HC_VEC,			/* 60 real vectors installed (after paging_init): FIQ handler copied (arg = vectors_page) */
	HC_JUMP_FROM,		/* 61 hero_crumb_jump0 entry: arg = caller (return address) */
	HC_NSTAGES
};

/* M4 4d: subsystems the board/arch code may bring up (hero_crumb.sub=MASK, hex). Default: none
 * with CONFIG_HERO_MODEM_QUIET (4c/4d build), all without. */
enum hero_crumb_sub {
	HCS_PCOM	= 1 << 0,	/* msm_proc_comm may talk to the modem (else refused, rc 0xbb) */
	HCS_CLK		= 1 << 1,	/* clock_late_init: CLKCTL_RPC_DISABLE unused AUTO_OFF clocks */
	HCS_ADM		= 1 << 2,	/* msm_init_datamover (ADM channel registers + ISR) */
	HCS_SMD		= 1 << 3,	/* msm_device_smd (proc_comm_boot_wait, SMEM, SMSM, A2M IRQs) */
	HCS_KEYPAD	= 1 << 4,	/* hero_init_keypad (GPIO matrix) */
	HCS_MMC		= 1 << 5,	/* hero_init_mmc (SDCC, vreg/clk via proc_comm, ADM) */
	HCS_UART3	= 1 << 6,	/* msm_device_uart3 (no console= on the cmdline) */
	HCS_STUBDEV	= 1 << 7,	/* nand/i2c device records (no driver binds in this config) */
	HCS_USB		= 1 << 8,	/* M5: msm_device_hsusb (ci13xxx_hero UDC + the built-in gadget) */
	HCS_BATT	= 1 << 9,	/* M6: htc_battery device (hero_battery.c, needs SMD + the ONCRPC router) */
	HCS_DISP	= 1 << 10,	/* M7 7c: display driver (MDP + MDDI + EID panel); board stops holding mdp/mddi clocks */
	HCS_I2C		= 1 << 11,	/* M7 7d: msm_i2c bus with the vendor board data (else STUBDEV registers it bare) */
	HCS_TOUCH	= 1 << 12,	/* M8 8c: Synaptics RMI touchscreen on I2C 0x20 (needs HCS_I2C) */
	HCS_NAV		= 1 << 13,	/* M8 8d: hero-nav trackball (GPIO 94/83/39/37, enable 98) */
	HCS_LEDS	= 1 << 14,	/* M8 8e: microP LEDs on I2C 0x66 (needs HCS_I2C) */
	HCS_ACPU	= 1 << 15,	/* M9 9b: acpuclock (vendor 7200A turbo table <= 528 MHz) + cpufreq */
	HCS_IDLE	= 1 << 16,	/* M9 9c: apps low-power idle without the modem (ramp-down + SWFI) */
	HCS_SUSPEND	= 1 << 17,	/* M9 9e: suspend to RAM = vendor apps power collapse with the modem */
};

enum hero_crumb_fail {
	HCF_NONE = 0,
	HCF_HANG,		/* 1 local_irq_disable + spin forever */
	HCF_PANIC,		/* 2 panic() */
	HCF_RESET,		/* 3 machine_restart(NULL): whatever restart path is installed */
	HCF_PCRESET,		/* 4 proc_comm PCOM_RESET_CHIP, reason = hero_crumb.reason (needs map_io) */
	HCF_FAULT,		/* 5 NULL pointer write (early exception) */
	HCF_HWRESET,		/* 6 board msm_hw_reset_hook (Hero: PS_HOLD low), no proc_comm */
	HCF_JUMP0,		/* 7 generic ARM soft restart: caches off, 1:1 map, branch to phys 0 */
	HCF_N
};

/* HC_TIMEOUT kinds (arg bits 31..24) */
enum hero_crumb_timeout {
	HCT_PCOM_READY = 1,	/* proc_comm: modem never showed PCOM_READY, detail = cmd << 16 | status */
	HCT_PCOM_DONE,		/* 2 proc_comm: command never completed, detail = cmd << 16 | status */
	HCT_SMEM,		/* 3 smd_core_init: SMSM shared state never appeared, detail = size */
	HCT_MODEM_CRASH,	/* 4 SMSM_RESET seen (smd handle_modem_crash), detail = modem state */
	HCT_UART,		/* 5 msm_serial console TX never ready (non-fatal, console muted) */
	HCT_TICK,		/* 6 no timer tick within 2 s of local_irq_enable, detail = jiffies */
	HCT_STALL,		/* 7 boot made no initcall progress for hero_crumb.stall s, detail = n */
	HCT_LIFE,		/* 8 hero_crumb.life s since boot expired (userland-independent escape), detail = s */
};
#define HC_CCNT_HZ	8250000U	/* CCNT with PMNC.D: 528 MHz / 64 (HC_TICK records the real rate) */
#define HC_PCOM_TIMEOUT_MS 15000	/* = HTC 2.6.35 CONFIG_PROC_COMM_TIMEOUT_RESET (15 s) */

#define HC_PHYS		0x0079c000UL	/* SMI gap between fb and ram_console, see docs/m3-evidence/3a */
#define HC_SIZE		0x2000UL	/* v2: 2 pages, 0x0079c000-0x0079dfff */
#define HC_VIRT		0xfa09c000UL	/* HC_IO_SMI + (HC_PHYS & 0xfffff): same VA as 2.6.35 and 3.4 */
#define HC_VER		2
#define HC_SLOTS	8
#define HC_SLOT_SZ	1024
#define HC_RECS		56
#define HC_LIVE_OFF	1008
#define HC_MAGIC	0x42524348U	/* "HCRB" */
#define HC_LIVE_MAGIC	0x4556494cU	/* "LIVE" */
#define HC_INJECT_ARG	0xfa110000U	/* arg of the record written right before an injected failure */

/* LTS: kernel-virtual addresses of the 1 MiB sections the crumb code (and the restart chain, the
 * FIQ watchdog, the DBGC console) use. Identical in the early hand-made sections (before
 * paging_init) and in the board's static map (map_io), so every user works in both states. */
#define HC_IO_SMI	0xfa000000UL	/* phys 0x00700000: fb, HCRB 0x79c000, DBGC 0x7a0000 */
#define HC_IO_SMEM	0xfa100000UL	/* phys 0x01f00000: SMEM (proc_comm, SMSM) */
#define HC_IO_GPIO1	0xfa200000UL	/* phys 0xa9200000 (bank regs from +0x800) */
#define HC_IO_GPIO2	0xfa300000UL	/* phys 0xa9300000 (bank regs from +0xc00) */
#define HC_IO_VIC	0xfa400000UL	/* phys 0xc0000000 */
#define HC_IO_CSR	0xfa500000UL	/* phys 0xc0100000: GPT/DGT timers, A2M interrupts */
#define HC_PHYS_SMI	0x00700000UL
#define HC_PHYS_SMEM	0x01f00000UL
#define HC_PHYS_GPIO1	0xa9200000UL
#define HC_PHYS_GPIO2	0xa9300000UL
#define HC_PHYS_VIC	0xc0000000UL
#define HC_PHYS_CSR	0xc0100000UL
#define HC_ATAGS_PHYS	0x19200100UL	/* boot.img tags_addr (pack_bootimg.py) */
#define HC_DBGC_PHYS	0x007a0000UL	/* old-style ram_console: {u32 "DBGC", start, size, data[]} */
#define HC_DBGC_SIZE	0x20000UL
#define HC_DBGC_VIRT	(HC_IO_SMI + (HC_DBGC_PHYS & 0xfffff))
#define HC_DBGC_SIG	0x43474244U

#ifdef CONFIG_HERO_CRUMB
void hero_crumb_arg(unsigned int stage, unsigned int arg);
static inline void hero_crumb(unsigned int stage) { hero_crumb_arg(stage, 0); }
void hero_crumb_map_io(void);		/* board .map_io: static map of the HC_IO_* sections */
void hero_crumb_pre_paging(void);	/* right before paging_init: the early sections vanish */
void hero_crumb_fixmap(void);		/* right after early_fixmap_init: early vector page */
void hero_crumb_vectors(void);		/* right after paging_init: FIQ handler into the real vectors */
void hero_crumb_live(unsigned long fn);	/* do_one_initcall */
int hero_crumb_sub(unsigned int bits);	/* all HCS_* bits in 'bits' enabled (hero_crumb.sub=) */
void hero_crumb_jump0(void);		/* restart chain: proc_comm RESET_CHIP, PS_HOLD, jump to HBOOT */
void hero_crumb_set_reason(u32 reason);	/* reset reason for the restart chain's RESET_CHIP */
struct hero_crumb_wait { u32 last, el; };
void hero_crumb_wait_start(struct hero_crumb_wait *w);
int hero_crumb_wait_expired(struct hero_crumb_wait *w, unsigned int ms);
void hero_crumb_timeout(unsigned int what, u32 detail, int fatal);
void hero_crumb_tick(void);		/* from the timer interrupt: FIQ watchdog kick + stall check */
void hero_dbgc_init(void);
u32 hero_dgt_read(void __iomem *reg);	/* DGT COUNT, read until two reads agree (L6 t9) */
unsigned int hero_crumb_smsm_apps(unsigned int dflt);	/* hero_crumb.smsm=HEX: apps SMSM state SMD announces */		/* DBGC ram_console (board .map_io) */
#else
static inline void hero_crumb_arg(unsigned int stage, unsigned int arg) { }
static inline void hero_crumb(unsigned int stage) { }
static inline void hero_crumb_map_io(void) { }
static inline void hero_crumb_pre_paging(void) { }
static inline void hero_crumb_fixmap(void) { }
static inline void hero_crumb_vectors(void) { }
static inline void hero_crumb_live(unsigned long fn) { }
static inline int hero_crumb_sub(unsigned int bits) { return 1; }
static inline void hero_crumb_jump0(void) { }
static inline void hero_crumb_set_reason(u32 reason) { }
struct hero_crumb_wait { u32 last, el; };
static inline void hero_crumb_wait_start(struct hero_crumb_wait *w) { }
static inline int hero_crumb_wait_expired(struct hero_crumb_wait *w, unsigned int ms) { return 0; }
static inline void hero_crumb_timeout(unsigned int what, u32 detail, int fatal) { }
static inline void hero_crumb_tick(void) { }
#endif

#endif
