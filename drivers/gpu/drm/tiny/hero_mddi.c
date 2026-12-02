// SPDX-License-Identifier: GPL-2.0
/*
 * HTC Hero display: MDP DMA2 -> MDDI -> EID 24-pin panel (320x480, panel GRAM), as a tiny DRM driver.
 *
 * Source: Hero M7 7b (3.4: m4/kernel/hero_mdp7b.c, one frame over HBOOT's MDDI link, owner-confirmed),
 *         the vendor 2.6.35 mdp_dma_to_mddi (MDP22, RGB666 interface, DMA2 cfg 0x0032616a).
 * Why:    6.x has no MDP22/MDDI driver (drivers/gpu/drm/msm starts at MDP4). The panel keeps its GRAM, so
 *         a "display update" is one DMA2 transfer of the whole frame (the EID panel takes no partial
 *         windows: M7 7e) from the framebuffer's DMA address; nothing is scanned out continuously.
 *
 * Stage 1: HBOOT leaves the MDDI link active and the panel lit (M7 7a); every update refuses if the link
 * is not active.
 * Stage 2: panel commands as MDDI register-access packets (vendor mddi_remote_write_vals, M7 7c) on the
 * host's primary link list, polled (no MDDI IRQ), each bounded at 100 ms.
 *  - blank (CRTC off) = vendor eid_client_uninit without the power cut: brightness 0, DCON 06/00,
 *    PWRCTL off, SLPIN. No regulator, GPIO or MDDI link change, and not MDDICTL 02 (the vendor sends it
 *    just before cutting the panel's power; here the panel stays powered and must keep listening).
 *  - unblank (CRTC on) = vendor eid_client_init (starts with SLPOUT), one frame, 40 ms, then the vendor
 *    __turn_on_backlight (CABC block, M7 7c/7d).
 *  - the MDDI auto-hibernate setting is left as HBOOT has it (off: STAT 0x8063, 7a). The vendor toggles
 *    it around init/uninit and ends with it on; with it on, the link sleeps between frames.
 *  - backlight = the panel's CABC PWM (WRDISBV), a backlight class device "lcd-backlight", 0-255.
 *  - shutdown/reboot wakes a sleeping panel first, so HBOOT and the next kernel find it as HBOOT left it.
 * Stage 3 (LTS A4, 3.4 M9 9a): the panel's tearing-effect output (TE, TEON mode 0 = V-blank) on GPIO 97
 * paces DMA2: a push starts at a TE rising edge, so the write begins at the panel's V-blank. One transfer
 * takes 19.4 ms (A4b t10, busy-polled; 18.9 ms with EBI1 at 160 MHz), longer than one 16.4 ms panel frame:
 * the link, not the driver, caps tear-free full frames at every second TE (~30.5 fps). Bounded: no TE within hero_mddi.vsync_timeout_ms (50 ms = 3 frames, as 9a)
 * starts the DMA anyway (vsync_miss). Pad config as the vendor's config_vsync (TLMM function 1, input,
 * pull-down, 2 mA). DT: te-gpios on the display node.
 * Stage 4 (LTS A4b, hero-art's request): the push is asynchronous and TE is the DRM vblank.
 *  - A commit only arms the frame; the TE IRQ programs and starts DMA2 itself and sends the commit's
 *    event right then. A page-flip client gets its other buffer back at the start of the transfer (the
 *    panel keeps the frame in its GRAM, so nothing but the new buffer is read) and draws the next frame
 *    during the 19.4 ms write. Stage 3 returned only after the DMA, polled at jiffy granularity (HZ=100:
 *    ~20 ms after the edge), so back-to-back flips could make every second TE at best (30 fps).
 *  - Blocking commits (fbdev damage, DIRTYFB, SetCrtc) still return after the transfer: single-buffered
 *    clients write the same buffer again right away.
 *  - TE is the DRM vblank source (WAIT_VBLANK, flip events with real timestamps); the TE IRQ is on only
 *    while DRM holds a vblank reference (an armed frame, a waiting client, then drm.vblankoffdelay),
 *    not ~61/s for ever. An edge latched while the IRQ was off is replayed when it comes back on; it is
 *    ignored when it arrives within 2 ms of the enable with TE low (not in V-blank).
 *  - The fallback is a TE watchdog (hrtimer) that starts an armed frame itself at most vsync_timeout_ms
 *    after the last edge, and synthesises vblanks while TE is silent (this kernel has no high-res
 *    timers, HZ=100, so it is set one tick early).
 *  - CRTC off sleeps the panel 300 ms later, unless the CRTC is on again by then: a KMS client's exit
 *    removes its framebuffer, which switches the CRTC off, and fbdev switches it on again at once; that
 *    cost a full panel sleep + wake (~600 ms, a visible blink) per client exit (A4b t1/t2).
 *  - Panel commands (MDDI register writes share the link with DMA2) first hold off new starts and wait
 *    for a running transfer.
 *  - hero_mddi.fbdev_delay_ms: the fbdev emulation's deferred-I/O delay for mmap writers (DRM core:
 *    HZ/20 = 50 ms). Default 50: at 10 ms the panel got +10 % updates but the writer itself ran 2.5x
 *    slower (more write faults and shadow blits on the one CPU, A4b t1); the shadow blit, not the
 *    delay, is what limits fbdev clients.
 * LTS C8 (power): the deferred CRTC-off sleep also cuts the panel's power (hero_mddi.panel_power_off, default
 *   1): the vendor suspend order (eid_client_uninit with MDDICTL 02, hero_mddi_eid_power off = GPIO 58 low,
 *   rfrx2 and gp4 off, MDDI host RESET, PMDH clock off); CRTC on runs the vendor resume (power on, PMDH clock,
 *   mddi_init_registers with HBOOT's own values, LINK_ACTIVE, SEND_RTD) before the EID init. While cut, no
 *   PMDH register is touched. 0 = sleep only (stages 2-4). Counters: .../panel_power.
 * hero_mddi.vsync=0 = the unpaced, synchronous stage-2 behaviour (no vblank).
 * Counters: /sys/devices/platform/soc/aa200000.display/vsync.
 */
#include <linux/backlight.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#if IS_ENABLED(CONFIG_ARCH_MSM7X00)
#include <linux/hero_pcom.h>
#endif
#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#define HERO_W			320
#define HERO_H			480

/* MDP (MDP_CMD_DEBUG_ACCESS_BASE = 0x10000) */
#define MDP_INTR_STATUS		0x00024
#define MDP_INTR_CLEAR		0x00028
#define MDP_DMA_START		0x10044
#define MDP_DMA2_CFG		0x10180
#define MDP_DMA2_SIZE		0x10184
#define MDP_DMA2_IBUF		0x10188
#define MDP_DMA2_STRIDE		0x1018c
#define MDP_DMA2_XY		0x10194
#define MDP_DMA2_LD		0x101a0
#define MDP_DMA2_PKT		0x101a4
#define DL0_DMA2_TERM_DONE	BIT(2)
/* PACK_TIGHT | RGB order | MDDI out | primary | dither | RGB565 in | RGB666 out: the 2.6.35 value (M7 7a) */
#define HERO_DMA2_CFG		0x0032616a
#define HERO_DMA2_PKT		((0x5666 << 16) | 0xc3)	/* MDDI video packet, RGB666 */
/* MDDI host (PMDH) */
#define MDDI_PRI_PTR		0x08
#define MDDI_INT		0x18	/* latched, write 1 to clear */
#define MDDI_INTEN		0x1c
#define MDDI_STAT		0x28
#define MDDI_STAT_LINK_ACTIVE	BIT(0)
#define MDDI_INT_PRI_LINK_LIST_DONE	BIT(15)
#define TYPE_REGISTER_ACCESS	146
/* host re-init after a panel power cut (LTS C8): vendor mddi_hw.h / mddi.c mddi_init_registers, type I */
#define MDDI_CMD		0x00
#define MDDI_VERSION		0x04
#define MDDI_BPS		0x10
#define MDDI_SPM		0x14
#define MDDI_REV_PTR		0x20
#define MDDI_REV_SIZE		0x24
#define MDDI_REV_RATE_DIV	0x2c
#define MDDI_TA1_LEN		0x34
#define MDDI_TA2_LEN		0x38
#define MDDI_DRIVE_HI		0x48
#define MDDI_DRIVE_LO		0x4c
#define MDDI_DISP_WAKE		0x50
#define MDDI_REV_ENCAP_SZ	0x54
#define MDDI_PAD_CTL		0x68
#define MDDI_DRIVER_START_CNT	0x6c
#define MDDI_CORE_VER		0x8c
#define MDDI_CMD_POWERDOWN		0x0100
#define MDDI_CMD_HIBERNATE		0x0300
#define MDDI_CMD_RESET			0x0400
#define MDDI_CMD_DISP_IGNORE		0x0501
#define MDDI_CMD_SEND_RTD		0x0700
#define MDDI_CMD_LINK_ACTIVE		0x0900
#define MDDI_CMD_PERIODIC_REV_ENCAP	0x0a00
#define MDDI_CMD_FORCE_NEW_REV_PTR	0x0c00
#define MDDI_INT_IN_HIBERNATION		BIT(14)
#define MDDI_INT_NO_CMD_PKTS_PEND	BIT(17)
#define MDDI_MAX_REV_PKT_SIZE		0x60
#define MDDI_REV_BUFFER_SIZE		(MDDI_MAX_REV_PKT_SIZE * 4)
#define HERO_REV_OFF			0x200	/* reverse-link buffer, in the link-list page */
/* panel rails (vendor board-hero-panel.c hero_mddi_eid_power; vreg ids of vendor vreg.c) */
#define VREG_ID_GP4		7	/* 2V6 */
#define VREG_ID_RFRX2		13	/* 2V85 */
#define PCOM_VREG_SWITCH_CMD	30
#define PCOM_VREG_PULLDOWN_CMD	44
#define PM_VREG_PDOWN_AUX_ID	7	/* = GP4 */
#define PM_VREG_PDOWN_RFRX2_ID	13

/* S6D05A0 commands (vendor mddi_client_eid.h) */
#define SLPIN		0x10
#define SLPOUT		0x11
#define CASET		0x2a
#define PASET		0x2b
#define RAMWR		0x2c
#define TEOFF		0x34
#define TEON		0x35
#define MADCTL		0x36
#define COLMOD		0x3a
#define WRDISBV		0x51
#define WRCTRLD		0x53
#define WRCABC		0x55
#define MIECTL1		0xca
#define BCMODE		0xcb
#define MIECTL2		0xcc
#define MIECTL3		0xcd
#define MDDICTL		0xe0
#define DCON		0xef
#define DISCTL		0xf2
#define PWRCTL		0xf3
#define VCMCTL		0xf4
#define SRCCTL		0xf5
#define GAMCTL1		0xf7
#define GAMCTL2		0xf8
#define GATECTL		0xfd
#define BC_MANUAL	1
#define CABC_OFF	0

/* one link-list entry + register-access packet header, as the MDDI host reads it (packed, LE) */
struct hero_mddi_ll {
	u16 flags, header_count, data_count;
	u32 data, next;
	u16 reserved;
	u16 length, type, client_id, rw_info;
	u32 reg;
	u16 crc16;
	u16 pad;
} __packed;
#define HERO_LL_WORDS	(sizeof(struct hero_mddi_ll) / 4)
#define HERO_VALS_OFF	0x100		/* parameter words, after the entry in the same coherent page */
#define HERO_VALS_MAX	64

struct hero_mddi {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct backlight_device *bl;
	void __iomem *mdp, *pmdh;
	u32 *ll;			/* coherent (strongly ordered here: aligned word writes only) */
	dma_addr_t ll_dma;
	struct mutex lock;		/* DMA2 pushes and panel writes */
	bool panel_on, bl_set, shutting_down;
	unsigned int pushes, timeouts, refused, writes, wr_timeouts;
	/* stage 3: TE (vsync) pacing */
	struct gpio_desc *te;
	int te_irq;			/* 0: no TE, pushes unpaced */
	ktime_t te_last;
	unsigned int te_irqs, te_waits, te_hits, te_miss;
	unsigned int te_period_us, te_period_min, te_period_max, te_wait_max_us;
	bool te_on;			/* TEON sent by this driver (TEOFF via hero_mddi.te=0) */
	/* stage 4: asynchronous push, TE = DRM vblank */
	bool async;			/* TE present and vsync=1: drm_vblank_init done */
	spinlock_t te_lock;		/* leaf: te_enabled_at (DRM calls enable_vblank under its own locks) */
	ktime_t te_enabled_at;
	bool te_enabled;
	spinlock_t push_lock;		/* the armed frame and DMA2's state: TE IRQ, fallback timer, commits */
	bool armed, busy, hold;
	dma_addr_t next_addr;
	u32 next_pitch;
	struct drm_pending_vblank_event *next_event;
	bool next_vbl;			/* holds a vblank reference (TE IRQ on) until its DMA starts */
	ktime_t armed_at, dma_at;
	dma_addr_t last_addr;		/* the frame on the panel (for the DMA2 timing measurement) */
	u32 last_pitch, dma_us, dma_us_min, dma_us_max;
	struct hrtimer fallback;
	wait_queue_head_t push_wq;	/* frame started, DMA2 done */
	struct delayed_work sleep_work;	/* the deferred panel sleep after CRTC off */
	bool sleep_pending;
	unsigned int sleeps_skipped;
	unsigned int te_stale, te_low, te_enables, te_synth, events, busy_skips, superseded, cancelled, sync_waits;
	/* LTS C8: panel power cut while the CRTC is off (hero_mddi.panel_power_off) */
	struct clk *pmdh_clk, *mdp_clk;
	bool clks_off;			/* MDP + PMDH clocks unprepared (the modem switched them off) */
	struct gpio_desc *rst;		/* LCD_RSTz_ID1, GPIO 58 (DT reset-gpios, active low) */
	bool power_ok;			/* reset line found as HBOOT leaves it (output, deasserted) */
	bool powered_off;		/* rails off, host link reset, PMDH clock off: no PMDH access */
	unsigned int power_offs, power_ons, link_timeouts, wake_te;
	u32 hboot_regs[8];		/* HBOOT's host timing/pad setup, for the record */
};

static int vsync = 1;
module_param(vsync, int, 0444);
MODULE_PARM_DESC(vsync, "1 = pace DMA2 from the panel's TE line (te-gpios), 0 = unpaced (stage 2)");
static int vsync_timeout_ms = 50;
module_param(vsync_timeout_ms, int, 0644);
MODULE_PARM_DESC(vsync_timeout_ms, "longest wait for a TE edge before a push starts anyway (default 50 = 3 frames)");
static struct hero_mddi *hero_g;	/* for the hero_mddi.te knob */

/* 3.2" panel, 48 x 72 mm; 61 Hz = the panel's own frame rate as TE measures it (A4: 16.1-16.7 ms), so
 * userspace and the vblank code see the real refresh (a command-mode panel: the timings are nominal) */
static const struct drm_display_mode hero_mode = {
	DRM_MODE_INIT(61, HERO_W, HERO_H, 48, 72),
};

static unsigned int fbdev_delay_ms = 50;

static int panel_power_off = 1;	/* C8 t2: 8/8 cycles, 0 timeouts, TE back every time */
static bool cut_clocks = true;
module_param(panel_power_off, int, 0644);
MODULE_PARM_DESC(panel_power_off, "1 = CRTC off also cuts the panel's power after the sleep (vendor hero_mddi_eid_power off, "
		 "MDDI host reset, PMDH clock off; CRTC on restores it), 0 = sleep only (stage 2-4)");

static void hero_clocks_set(struct hero_mddi *h, bool off);

/* hero_mddi.cut_clocks: applies at once while the panel is cut (A-B-A power steps, tools/lts/pwr-steps.sh) */
static int cut_clocks_set(const char *val, const struct kernel_param *kp)
{
	struct hero_mddi *h = hero_g;
	int ret = param_set_bool(val, kp);

	if (ret || !h)
		return ret;
	mutex_lock(&h->lock);
	if (h->powered_off)
		hero_clocks_set(h, cut_clocks);
	mutex_unlock(&h->lock);
	return 0;
}
static const struct kernel_param_ops cut_clocks_ops = { .set = cut_clocks_set, .get = param_get_bool };
module_param_cb(cut_clocks, &cut_clocks_ops, &cut_clocks, 0644);
MODULE_PARM_DESC(cut_clocks, "1 = the panel power cut also switches the MDP and PMDH clocks off (default), 0 = they stay on");

/*
 * One MDDI register-access packet: reg + nr_bytes of parameters (multiple of 4), the vendor
 * mddi_remote_write_vals. The host reads the entry at PRI_PTR and latches PRI_LINK_LIST_DONE.
 */
static int hero_mddi_write(struct hero_mddi *h, u32 reg, const u8 *val, unsigned int nr_bytes)
{
	union { struct hero_mddi_ll e; u32 w[HERO_LL_WORDS]; } u = { };
	u32 words[HERO_VALS_MAX / 4] = { }, v;
	unsigned int i;
	int ret;

	if (!nr_bytes || nr_bytes > HERO_VALS_MAX || (nr_bytes & 3))
		return -EINVAL;
	memcpy(words, val, nr_bytes);
	u.e.flags = 1;
	u.e.header_count = 14;
	u.e.data_count = nr_bytes;
	u.e.data = h->ll_dma + HERO_VALS_OFF;
	u.e.length = 14 + nr_bytes;
	u.e.type = TYPE_REGISTER_ACCESS;
	u.e.rw_info = nr_bytes / 4;		/* bits 15:14 = 00: write */
	u.e.reg = reg;
	for (i = 0; i < HERO_LL_WORDS; i++)
		h->ll[i] = u.w[i];
	for (i = 0; i < nr_bytes / 4; i++)
		h->ll[HERO_VALS_OFF / 4 + i] = words[i];
	writel(MDDI_INT_PRI_LINK_LIST_DONE, h->pmdh + MDDI_INT);
	wmb();
	writel(h->ll_dma, h->pmdh + MDDI_PRI_PTR);
	ret = readl_poll_timeout(h->pmdh + MDDI_INT, v, v & MDDI_INT_PRI_LINK_LIST_DONE, 20, 100000);
	writel(MDDI_INT_PRI_LINK_LIST_DONE, h->pmdh + MDDI_INT);
	h->writes++;
	if (ret && h->wr_timeouts++ < 4)
		drm_warn(&h->drm, "MDDI write 0x%02x: no LINK_LIST_DONE in 100 ms (INT 0x%08x STAT 0x%08x)\n",
			 reg, v, readl(h->pmdh + MDDI_STAT));
	return ret;
}

#define EID(h, cmd, ...) do {							\
		static const u8 _p[] = { __VA_ARGS__ };				\
		hero_mddi_write(h, cmd, _p, sizeof(_p));			\
	} while (0)

/* vendor eid_pwrctl(), PANEL_EID_24pin branch */
static void hero_pwrctl(struct hero_mddi *h, u8 prm2, u8 prm5)
{
	u8 prm[12] = { 0, prm2, 0x2a, 0, prm5, 0x33, 0x29, 0x29 };

	hero_mddi_write(h, PWRCTL, prm, sizeof(prm));
}

/* vendor eid_client_init(), PANEL_EID_24pin path: command bytes and delays unchanged */
static void hero_panel_init(struct hero_mddi *h)
{
	hero_pwrctl(h, 0x00, 0x00);
	EID(h, SLPOUT, 0x00, 0x00, 0x00, 0x00);
	msleep(20);
	EID(h, DISCTL, 0x16, 0x16, 0x0f, 0x11, 0x11, 0x11, 0x11, 0x10, 0x00, 0x16, 0x16, 0x00);
	hero_pwrctl(h, 0x01, 0x00);
	EID(h, VCMCTL, 0x1b, 0x1b, 0x18, 0x18, 0x00, 0x00, 0x00, 0x00);
	EID(h, SRCCTL, 0x12, 0x00, 0x0a, 0x01, 0x01, 0x1d, 0x00, 0x00);
	EID(h, GATECTL, 0x44, 0x3b, 0x00, 0x00);
	msleep(20);
	hero_pwrctl(h, 0x03, 0x00);
	msleep(20);
	hero_pwrctl(h, 0x07, 0x00);
	msleep(20);
	hero_pwrctl(h, 0x0f, 0x02);
	msleep(20);
	hero_pwrctl(h, 0x1f, 0x02);
	msleep(20);
	hero_pwrctl(h, 0x3f, 0x08);
	msleep(30);
	hero_pwrctl(h, 0x7f, 0x08);
	msleep(40);
	EID(h, TEON, 0x00, 0x00, 0x00, 0x00);
	EID(h, MADCTL, 0x98, 0x00, 0x00, 0x00);
	EID(h, COLMOD, 0x66, 0x00, 0x00, 0x00);
	EID(h, GAMCTL1, 0x14, 0x00, 0x00, 0x1d, 0x25, 0x32, 0x34, 0x36, 0x06, 0x03, 0x08, 0x16,
	    0x00, 0x41, 0x81, 0x00);
	EID(h, GAMCTL2, 0x00, 0x14, 0x00, 0x1d, 0x25, 0x32, 0x34, 0x36, 0x06, 0x03, 0x08, 0x16,
	    0x00, 0x41, 0x81, 0x00);
	EID(h, 0xf9, 0x00, 0x00, 0x00, 0x1d, 0x25, 0x2b, 0x2a, 0x2b, 0x13, 0x11, 0x11, 0x11,
	    0x00, 0x12, 0x44, 0x00);
	EID(h, 0xfa, 0x00, 0x00, 0x00, 0x1d, 0x25, 0x2b, 0x2a, 0x2b, 0x13, 0x11, 0x11, 0x11,
	    0x00, 0x12, 0x44, 0x00);
	EID(h, 0xfb, 0x14, 0x00, 0x00, 0x28, 0x34, 0x3a, 0x3a, 0x3c, 0x00, 0x00, 0x00, 0x04,
	    0x00, 0x11, 0x11, 0x00);
	EID(h, 0xfc, 0x00, 0x14, 0x00, 0x28, 0x34, 0x3a, 0x3a, 0x3c, 0x00, 0x00, 0x00, 0x04,
	    0x00, 0x11, 0x11, 0x00);
	EID(h, BCMODE, 0x02, 0x00, 0x00, 0x00);
	EID(h, WRCABC, 0x00, 0x00, 0x00, 0x00);
	EID(h, CASET, 0x00, 0x00, 0x01, 0x3f);
	EID(h, PASET, 0x00, 0x00, 0x01, 0xdf);
	EID(h, DCON, 0x06, 0x00, 0x00, 0x00);
	EID(h, RAMWR, 0x00, 0x00, 0x00, 0x00);
	msleep(100);
	EID(h, DCON, 0x07, 0x00, 0x00, 0x00);
}

/* vendor eid_client_uninit(), PANEL_EID_24pin path. Without a power cut, minus MDDICTL 02 (see the header);
 * before a power cut (C8), the vendor tail exactly: SLPIN, MDDICTL 02, 210 ms */
static void hero_panel_sleep(struct hero_mddi *h, bool cut)
{
	EID(h, DCON, 0x06, 0x00, 0x00, 0x00);
	msleep(45);
	EID(h, DCON, 0x00, 0x00, 0x00, 0x00);
	msleep(30);
	hero_pwrctl(h, 0x00, 0x00);
	EID(h, SLPIN, 0x00, 0x00, 0x00, 0x00);
	if (cut) {
		EID(h, MDDICTL, 0x02, 0x00, 0x00, 0x00);
		msleep(210);
	} else {
		msleep(120);
	}
}

/*
 * LTS C8: the panel's power, as the vendor kernel cuts it in suspend (samsung_suspend: uninit, then
 * mddi_suspend: power_client(0), host RESET, mddi clock off; samsung_resume: mddi_resume, then init).
 * PANEL SAFETY (M7 rule): only the regulators, GPIO level, order and delays of the vendor
 * hero_mddi_eid_power() (3.4 M7 7c ran it on hardware, owner-confirmed): no voltage is ever set,
 * PCOM_VREG_SWITCH is sent every time (no refcount: HBOOT leaves both rails on with nobody counting).
 *   on:  pull-down off + gp4 (2V6) on, 1 ms, pull-down off + rfrx2 (2V85) on, 2 ms, GPIO 58 high, 15 ms
 *   off: 5 ms, GPIO 58 low, 3 ms, pull-down on + rfrx2 off, 1 ms, pull-down on + gp4 off
 * The MDDI host is re-initialised as the vendor mddi_resume does it (mddi_init_registers, LINK_ACTIVE,
 * SEND_RTD), polled like every other wait here (bounded 100 ms); auto-hibernate stays off as HBOOT has it.
 */
static void hero_vreg(struct hero_mddi *h, unsigned int vreg, unsigned int pdown, int on)
{
	unsigned int a = !on, b = pdown, id = vreg, en = !!on;
	int rc;

	rc = msm_proc_comm(PCOM_VREG_PULLDOWN_CMD, &a, &b);
	if (!rc)
		rc = msm_proc_comm(PCOM_VREG_SWITCH_CMD, &id, &en);
	if (rc)
		drm_warn(&h->drm, "panel power: vreg %u -> %d failed (%d)\n", vreg, on, rc);
}

static void hero_eid_power(struct hero_mddi *h, int on)
{
	if (on) {
		hero_vreg(h, VREG_ID_GP4, PM_VREG_PDOWN_AUX_ID, 1);
		mdelay(1);
		hero_vreg(h, VREG_ID_RFRX2, PM_VREG_PDOWN_RFRX2_ID, 1);
		mdelay(2);
		gpiod_set_value(h->rst, 0);	/* active low: deasserted = high */
		mdelay(15);
	} else {
		mdelay(5);
		gpiod_set_value(h->rst, 1);	/* low: panel in reset */
		mdelay(3);
		hero_vreg(h, VREG_ID_RFRX2, PM_VREG_PDOWN_RFRX2_ID, 0);
		mdelay(1);
		hero_vreg(h, VREG_ID_GP4, PM_VREG_PDOWN_AUX_ID, 0);
	}
}

/* one host command, then wait (polled, 100 ms) for its INT bit, as the vendor mddi_wait_interrupt */
static int hero_host_cmd(struct hero_mddi *h, u32 cmd, u32 bit)
{
	u32 v;
	int ret;

	writel(bit, h->pmdh + MDDI_INT);
	wmb();
	writel(cmd, h->pmdh + MDDI_CMD);
	ret = readl_poll_timeout(h->pmdh + MDDI_INT, v, v & bit, 20, 100000);
	writel(bit, h->pmdh + MDDI_INT);
	if (ret && h->link_timeouts++ < 8)
		drm_warn(&h->drm, "MDDI host cmd 0x%04x: no INT 0x%x in 100 ms (INT 0x%08x STAT 0x%08x)\n",
			 cmd, bit, v, readl(h->pmdh + MDDI_STAT));
	return ret;
}

/* vendor mddi_init_registers + mddi_init_rev_encap, MSM_MDP_MDDI_TYPE_I, then mddi_resume's link start */
static int hero_host_init(struct hero_mddi *h)
{
	u32 v;
	int ret;

	writel(0x0000, h->pmdh + MDDI_VERSION);
	writel(0x3c00, h->pmdh + MDDI_BPS);		/* MDDI_HOST_BYTES_PER_SUBFRAME */
	writel(0x0003, h->pmdh + MDDI_SPM);
	writel(0x0005, h->pmdh + MDDI_TA1_LEN);
	writel(0x000c, h->pmdh + MDDI_TA2_LEN);		/* MDDI_HOST_TA2_LEN (7x00) */
	writel(0x003c, h->pmdh + MDDI_DISP_WAKE);
	writel(0x0002, h->pmdh + MDDI_REV_RATE_DIV);	/* MDDI_HOST_REV_RATE_DIV (7x00) */
	writel(MDDI_REV_BUFFER_SIZE, h->pmdh + MDDI_REV_SIZE);
	writel(MDDI_MAX_REV_PKT_SIZE, h->pmdh + MDDI_REV_ENCAP_SZ);
	hero_host_cmd(h, MDDI_CMD_PERIODIC_REV_ENCAP, MDDI_INT_NO_CMD_PKTS_PEND);
	if (readl(h->pmdh + MDDI_PAD_CTL) == 0) {
		writel(0x08000, h->pmdh + MDDI_PAD_CTL);	/* band gap first, 5 us */
		udelay(5);
	}
	writel(0xa850f, h->pmdh + MDDI_PAD_CTL);
	writel(0x0096, h->pmdh + MDDI_DRIVE_HI);
	writel(0x0050, h->pmdh + MDDI_DRIVE_LO);
	writel(0x60006, h->pmdh + MDDI_DRIVER_START_CNT);
	/* mddi_set_auto_hibernate(0) */
	hero_host_cmd(h, MDDI_CMD_POWERDOWN, MDDI_INT_IN_HIBERNATION);
	hero_host_cmd(h, MDDI_CMD_HIBERNATE | 0, MDDI_INT_NO_CMD_PKTS_PEND);
	hero_host_cmd(h, MDDI_CMD_DISP_IGNORE, MDDI_INT_NO_CMD_PKTS_PEND);
	/* mddi_init_rev_encap: our own reverse buffer (HBOOT's REV_PTR points into memory Linux owns) */
	memset32(h->ll + HERO_REV_OFF / 4, 0xeeeeeeee, MDDI_REV_BUFFER_SIZE / 4);
	writel(h->ll_dma + HERO_REV_OFF, h->pmdh + MDDI_REV_PTR);
	hero_host_cmd(h, MDDI_CMD_FORCE_NEW_REV_PTR, MDDI_INT_NO_CMD_PKTS_PEND);
	/* mddi_resume: link active, round-trip delay (type I) */
	writel(MDDI_CMD_LINK_ACTIVE, h->pmdh + MDDI_CMD);
	hero_host_cmd(h, MDDI_CMD_SEND_RTD, MDDI_INT_NO_CMD_PKTS_PEND);
	ret = readl_poll_timeout(h->pmdh + MDDI_STAT, v, v & MDDI_STAT_LINK_ACTIVE, 50, 100000);
	if (ret)
		drm_warn(&h->drm, "MDDI link not active 100 ms after LINK_ACTIVE (STAT 0x%08x INT 0x%08x)\n",
			 v, readl(h->pmdh + MDDI_INT));
	return ret;
}

/*
 * MDP + PMDH clocks off/on. The PCOM clocks switch in prepare/unprepare (clk-pcom has no enable/disable ops:
 * proc_comm sleeps), so the C8 clk_disable(pmdh) alone only dropped the enable count and both clocks kept
 * running while the panel was cut; MDP was never released at all (INT base-load hunt). The vendor gates
 * both whenever the display is idle (msm_fb mdp clock, mddi_suspend). Off only while powered_off, when no
 * MDP or PMDH register is touched (hero_link_ok refuses every push); on again before the host init.
 */
static void hero_clocks_set(struct hero_mddi *h, bool off)
{
	int ret;

	if (off == h->clks_off)
		return;
	if (off) {
		clk_disable_unprepare(h->pmdh_clk);
		clk_disable_unprepare(h->mdp_clk);
	} else {
		ret = clk_prepare_enable(h->mdp_clk);
		if (ret)
			drm_warn(&h->drm, "mdp clock enable failed (%d)\n", ret);
		ret = clk_prepare_enable(h->pmdh_clk);
		if (ret)
			drm_warn(&h->drm, "pmdh clock enable failed (%d)\n", ret);
	}
	h->clks_off = off;
}

/* after the panel sleep: rails off, host link reset, MDP + PMDH clocks off (vendor mddi_suspend) */
static void hero_power_cut(struct hero_mddi *h)
{
	hero_eid_power(h, 0);
	hero_host_cmd(h, MDDI_CMD_RESET, MDDI_INT_NO_CMD_PKTS_PEND);
	h->powered_off = true;
	if (cut_clocks)
		hero_clocks_set(h, true);
	h->power_offs++;
}

/* before the panel init: vendor mddi_resume (client power, clock, host registers, link) */
static void hero_power_restore(struct hero_mddi *h)
{
	hero_eid_power(h, 1);
	hero_clocks_set(h, false);
	h->powered_off = false;
	hero_host_init(h);
	h->power_ons++;
}

/* vendor mddi_eid_cabc.c __set_brightness (dimming = bit 3 for changes while on) */
static void hero_set_brightness(struct hero_mddi *h, int br, u8 dimming)
{
	u8 p[4] = { };

	p[0] = BC_MANUAL;	hero_mddi_write(h, BCMODE, p, 4);
	p[0] = br;		hero_mddi_write(h, WRDISBV, p, 4);
	p[0] = CABC_OFF;	hero_mddi_write(h, WRCABC, p, 4);
	p[0] = 0x24 | dimming;	hero_mddi_write(h, WRCTRLD, p, 4);
	p[0] = 0x07;		hero_mddi_write(h, DCON, p, 4);
}

/* vendor __turn_on_backlight: change_cabcmode(CABC_OFF, 0x25), then the brightness without dimming */
static void hero_backlight_on(struct hero_mddi *h)
{
	EID(h, MIECTL1, 0x5a, 0x5a, 0x30, 0x00);
	EID(h, MIECTL2, 0xe0, 0x07, 0x7c, 0x01, 0x3f, 0x00, 0x00, 0x00);
	EID(h, MIECTL3, 0x7f, 0x25, 0x00, 0x00);
	EID(h, WRCABC, CABC_OFF, 0x00, 0x00, 0x00);
	EID(h, DCON, 0x07, 0x00, 0x00, 0x00);
	hero_set_brightness(h, backlight_get_brightness(h->bl), 0);
	h->bl_set = true;
}

static void hero_panel_wake(struct hero_mddi *h)
{
	unsigned int w0 = h->writes, t0 = h->wr_timeouts, l0 = h->link_timeouts;
	bool cold = h->powered_off;

	if (cold)
		hero_power_restore(h);
	hero_panel_init(h);		/* includes TEON */
	h->panel_on = true;
	h->te_on = !!h->te;
	drm_info(&h->drm, "panel on (%s vendor EID init): %u writes, %u timeouts, %u host timeouts, STAT 0x%08x\n",
		 cold ? "power on, host init," : "", h->writes - w0, h->wr_timeouts - t0, h->link_timeouts - l0,
		 readl(h->pmdh + MDDI_STAT));
}

static bool hero_link_ok(struct hero_mddi *h)
{
	if (h->powered_off)		/* PMDH clock off: no register access */
		return false;
	if (readl(h->pmdh + MDDI_STAT) & MDDI_STAT_LINK_ACTIVE)
		return true;
	if (!h->refused++)
		drm_warn(&h->drm, "MDDI link not active (STAT 0x%08x): update skipped\n", readl(h->pmdh + MDDI_STAT));
	return false;
}

/* DMA2 setup for one full frame (the EID panel takes no partial windows) */
static void hero_dma_program(struct hero_mddi *h, dma_addr_t addr, u32 pitch)
{
	writel(HERO_H << 16 | HERO_W, h->mdp + MDP_DMA2_SIZE);
	writel(addr, h->mdp + MDP_DMA2_IBUF);
	writel(pitch, h->mdp + MDP_DMA2_STRIDE);
	writel(0, h->mdp + MDP_DMA2_XY);
	writel(0, h->mdp + MDP_DMA2_LD);
	writel(HERO_DMA2_PKT, h->mdp + MDP_DMA2_PKT);
	writel(HERO_DMA2_CFG, h->mdp + MDP_DMA2_CFG);
	writel(DL0_DMA2_TERM_DONE, h->mdp + MDP_INTR_CLEAR);
	wmb();		/* framebuffer writes (write-combined) and the setup before the start */
}

/* push_lock held. Is DMA2 idle? Retires a finished transfer; one still running after 100 ms is given up. */
static bool hero_dma_idle_locked(struct hero_mddi *h)
{
	bool done;

	if (!h->busy)
		return true;
	done = readl(h->mdp + MDP_INTR_STATUS) & DL0_DMA2_TERM_DONE;
	if (!done && ktime_ms_delta(ktime_get(), h->dma_at) < 100)
		return false;
	writel(DL0_DMA2_TERM_DONE, h->mdp + MDP_INTR_CLEAR);
	h->busy = false;
	if (!done && !h->timeouts++)
		drm_warn(&h->drm, "DMA2 not done after 100 ms (INTR_STATUS 0x%08x)\n",
			 readl(h->mdp + MDP_INTR_STATUS));
	wake_up_all(&h->push_wq);
	return true;
}

static bool hero_dma_idle(struct hero_mddi *h)
{
	unsigned long f;
	bool idle;

	spin_lock_irqsave(&h->push_lock, f);
	idle = hero_dma_idle_locked(h);
	spin_unlock_irqrestore(&h->push_lock, f);
	return idle;
}

/* sleep until DMA2 is idle (bounded: hero_dma_idle_locked gives a transfer up after 100 ms) */
static void hero_wait_dma_idle(struct hero_mddi *h)
{
	while (!wait_event_timeout(h->push_wq, hero_dma_idle(h), 1))
		;
}

/* push_lock held: the armed frame's event (if any) goes out now, and its vblank reference is dropped */
static void hero_retire_event_locked(struct hero_mddi *h)
{
	struct drm_crtc *crtc = &h->pipe.crtc;

	if (h->next_event) {
		spin_lock(&h->drm.event_lock);
		drm_crtc_send_vblank_event(crtc, h->next_event);
		spin_unlock(&h->drm.event_lock);
		h->next_event = NULL;
		h->events++;
	}
	if (h->next_vbl) {
		h->next_vbl = false;
		drm_crtc_vblank_put(crtc);
	}
}

/* push_lock held: start the armed frame (at a TE edge, or from the fallback timer) if DMA2 is free */
static bool hero_start_locked(struct hero_mddi *h, bool at_te)
{
	ktime_t now;
	u32 us;

	if (!h->armed || h->hold)
		return false;
	if (!hero_dma_idle_locked(h)) {
		h->busy_skips++;
		return false;
	}
	hero_dma_program(h, h->next_addr, h->next_pitch);
	writel(0, h->mdp + MDP_DMA_START);
	now = ktime_get();
	h->last_addr = h->next_addr;
	h->last_pitch = h->next_pitch;
	h->busy = true;
	h->dma_at = now;
	h->armed = false;
	h->pushes++;
	if (at_te)
		h->te_hits++;
	else
		h->te_miss++;
	us = ktime_us_delta(now, h->armed_at);
	if (us > h->te_wait_max_us)
		h->te_wait_max_us = us;
	/* the new buffer is being scanned out (into the panel's GRAM): the previous one is free */
	hero_retire_event_locked(h);
	wake_up_all(&h->push_wq);
	return true;
}

#define HERO_TE_STALE_US	2000

/* TE rising edge = start of the panel's V-blank. Hard-IRQ context. */
static irqreturn_t hero_te_irq(int irq, void *data)
{
	struct hero_mddi *h = data;
	ktime_t now = ktime_get(), en;
	bool high = gpiod_get_value(h->te) > 0;

	h->te_irqs++;
	spin_lock(&h->te_lock);
	en = h->te_enabled_at;
	spin_unlock(&h->te_lock);
	if (h->async && !high && ktime_us_delta(now, en) < HERO_TE_STALE_US) {
		/* an edge latched while the IRQ was off, replayed by enable_irq: not a V-blank start */
		h->te_stale++;
		return IRQ_HANDLED;
	}
	if (!high)
		h->te_low++;	/* a real edge handled after TE fell again (IRQ latency > the TE pulse) */
	if (h->te_last) {
		u32 p = ktime_us_delta(now, h->te_last);

		h->te_period_us = p;
		if (p < 100000) {	/* ignore gaps (IRQ off, TE off, panel asleep) in the min/max */
			if (!h->te_period_min || p < h->te_period_min)
				h->te_period_min = p;
			if (p > h->te_period_max)
				h->te_period_max = p;
		}
	}
	h->te_last = now;
	if (!h->async)
		return IRQ_HANDLED;
	drm_crtc_handle_vblank(&h->pipe.crtc);
	spin_lock(&h->push_lock);
	if (hero_start_locked(h, true))
		hrtimer_try_to_cancel(&h->fallback);
	spin_unlock(&h->push_lock);
	return IRQ_HANDLED;
}

static ktime_t hero_fallback_delay(void);

/*
 * TE watchdog, running while DRM has the vblank on or a frame is armed. TE silent for vsync_timeout_ms
 * (TEOFF, a TE fault): a vblank is synthesised (a vblank waiter such as the fbdev damage worker, which
 * waits for one before each blit, must not time out) and an armed frame starts anyway (vsync_miss).
 * With TE alive it only looks again one timeout after the last edge.
 */
static enum hrtimer_restart hero_fallback(struct hrtimer *t)
{
	struct hero_mddi *h = container_of(t, struct hero_mddi, fallback);
	ktime_t now = ktime_get(), tmo = hero_fallback_delay();
	bool started = true, vbl, armed;
	unsigned long f;

	spin_lock_irqsave(&h->te_lock, f);
	vbl = h->te_enabled;
	spin_unlock_irqrestore(&h->te_lock, f);
	if (h->te_last && ktime_before(now, ktime_add(h->te_last, tmo))) {
		hrtimer_set_expires(t, ktime_add(h->te_last, tmo));
	} else {
		if (vbl) {
			h->te_synth++;
			drm_crtc_handle_vblank(&h->pipe.crtc);
		}
		spin_lock_irqsave(&h->push_lock, f);
		if (h->armed)
			started = hero_start_locked(h, false);
		spin_unlock_irqrestore(&h->push_lock, f);
		/* held for a panel command, or DMA2 still busy: look again on the next tick */
		hrtimer_forward_now(t, started ? tmo : ms_to_ktime(1));
	}
	armed = READ_ONCE(h->armed);
	return vbl || armed ? HRTIMER_RESTART : HRTIMER_NORESTART;
}

static ktime_t hero_fallback_delay(void)
{
	s64 ns = (s64)clamp(vsync_timeout_ms, 1, 1000) * NSEC_PER_MSEC;

	/* without high-res timers an hrtimer expires on the first tick after its time: one tick early
	 * keeps the fallback within vsync_timeout_ms */
	if (!IS_ENABLED(CONFIG_HIGH_RES_TIMERS) && ns > 2 * TICK_NSEC)
		ns -= TICK_NSEC;
	return ns_to_ktime(ns);
}

/*
 * Arm one frame for the next TE edge. @ev (may be NULL) is sent when its DMA starts; @vbl: the caller took a
 * vblank reference (TE IRQ on), dropped then.
 */
static void hero_push_arm(struct hero_mddi *h, dma_addr_t addr, u32 pitch,
			  struct drm_pending_vblank_event *ev, bool vbl)
{
	unsigned long f;

	spin_lock_irqsave(&h->push_lock, f);
	if (h->armed) {		/* not expected: DRM waits for a commit's flip before the next one's update */
		h->superseded++;
		hero_retire_event_locked(h);
	}
	h->next_addr = addr;
	h->next_pitch = pitch;
	h->next_event = ev;
	h->next_vbl = vbl;
	h->armed = true;
	h->armed_at = ktime_get();
	h->te_waits++;
	/* the watchdog never looks more than one timeout ahead: an armed frame waits at most that long */
	if (!hrtimer_active(&h->fallback))
		hrtimer_start(&h->fallback, hero_fallback_delay(), HRTIMER_MODE_REL);
	spin_unlock_irqrestore(&h->push_lock, f);
}

/*
 * Before panel commands (MDDI register writes share the link with DMA2): no new starts, and wait for a
 * running transfer. An armed frame stays armed and starts at the first edge after hero_push_release().
 * Caller holds h->lock.
 */
static void hero_push_hold(struct hero_mddi *h)
{
	unsigned long f;

	if (!h->async)
		return;
	spin_lock_irqsave(&h->push_lock, f);
	h->hold = true;
	spin_unlock_irqrestore(&h->push_lock, f);
	hero_wait_dma_idle(h);
}

static void hero_push_release(struct hero_mddi *h)
{
	unsigned long f;

	if (!h->async)
		return;
	spin_lock_irqsave(&h->push_lock, f);
	h->hold = false;
	spin_unlock_irqrestore(&h->push_lock, f);
}

/* drop an armed frame (CRTC off, shutdown); its event goes out now. Caller holds h->lock and the hold. */
static void hero_push_cancel(struct hero_mddi *h)
{
	unsigned long f;

	if (!h->async)
		return;
	spin_lock_irqsave(&h->push_lock, f);
	if (h->armed) {
		h->armed = false;
		h->cancelled++;
		hero_retire_event_locked(h);
	}
	spin_unlock_irqrestore(&h->push_lock, f);
	hrtimer_cancel(&h->fallback);
}

/*
 * One frame now, returning when it is on the panel: panel wake, and every update in unpaced mode
 * (hero_mddi.vsync=0 or no TE: stage 2). Caller holds h->lock.
 */
static void hero_push_sync(struct hero_mddi *h, struct drm_framebuffer *fb, struct drm_plane_state *st)
{
	dma_addr_t addr = drm_fb_dma_get_gem_addr(fb, st, 0);
	u32 v;
	int ret;

	if (!hero_link_ok(h))
		return;
	if (h->async) {
		bool vbl = !drm_crtc_vblank_get(&h->pipe.crtc);

		hero_push_arm(h, addr, fb->pitches[0], NULL, vbl);
		wait_event_timeout(h->push_wq, !READ_ONCE(h->armed), msecs_to_jiffies(200));
		hero_wait_dma_idle(h);
		return;
	}
	hero_dma_program(h, addr, fb->pitches[0]);
	writel(0, h->mdp + MDP_DMA_START);
	/* one 320x480x18 bpp frame takes 19.4 ms over the MDDI link (A4b t10) */
	ret = readl_poll_timeout(h->mdp + MDP_INTR_STATUS, v, v & DL0_DMA2_TERM_DONE, 500, 100000);
	writel(DL0_DMA2_TERM_DONE, h->mdp + MDP_INTR_CLEAR);
	h->pushes++;
	if (ret && !h->timeouts++)
		drm_warn(&h->drm, "DMA2 not done after 100 ms (INTR_STATUS 0x%08x)\n", v);
}

static void hero_send_event(struct drm_crtc *crtc)
{
	unsigned long f;

	spin_lock_irqsave(&crtc->dev->event_lock, f);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, f);
}

static void hero_mddi_enable(struct drm_simple_display_pipe *pipe, struct drm_crtc_state *crtc_state,
			     struct drm_plane_state *plane_state)
{
	struct hero_mddi *h = container_of(pipe, struct hero_mddi, pipe);
	int idx;

	if (h->async)
		drm_crtc_vblank_on(&pipe->crtc);
	if (!drm_dev_enter(&h->drm, &idx))
		goto out;
	mutex_lock(&h->lock);
	if (h->sleep_pending) {		/* off and on again within HERO_SLEEP_DELAY_MS: the panel stayed awake */
		h->sleep_pending = false;
		h->sleeps_skipped++;
		cancel_delayed_work(&h->sleep_work);
	}
	if (!h->panel_on) {
		hero_push_hold(h);
		hero_panel_wake(h);
		hero_push_release(h);
		if (plane_state->fb)
			hero_push_sync(h, plane_state->fb, plane_state);
		msleep(40);			/* vendor samsung_unblank */
		hero_push_hold(h);
		hero_backlight_on(h);
		hero_push_release(h);
		drm_info(&h->drm, "backlight on, brightness %d\n", backlight_get_brightness(h->bl));
	} else if (plane_state->fb) {
		hero_push_sync(h, plane_state->fb, plane_state);
	}
	mutex_unlock(&h->lock);
	drm_dev_exit(idx);
out:
	if (h->async)
		hero_send_event(&pipe->crtc);
}

#define HERO_SLEEP_DELAY_MS	300

/* CRTC off and not on again within HERO_SLEEP_DELAY_MS: backlight off, panel to sleep */
static void hero_sleep_work(struct work_struct *w)
{
	struct hero_mddi *h = container_of(to_delayed_work(w), struct hero_mddi, sleep_work);
	unsigned int w0, t0;
	int idx;

	if (!drm_dev_enter(&h->drm, &idx))
		return;
	mutex_lock(&h->lock);
	if (h->sleep_pending && h->panel_on && !h->shutting_down) {
		h->sleep_pending = false;
		w0 = h->writes;
		t0 = h->wr_timeouts;
		bool cut = panel_power_off && h->power_ok;

		hero_push_hold(h);
		hero_set_brightness(h, 0, 0);
		hero_panel_sleep(h, cut);
		h->panel_on = false;
		if (cut)
			hero_power_cut(h);
		hero_push_release(h);
		drm_info(&h->drm, "panel off (sleep in%s): %u writes, %u timeouts\n",
			 cut ? ", power cut" : "", h->writes - w0, h->wr_timeouts - t0);
	}
	mutex_unlock(&h->lock);
	drm_dev_exit(idx);
}

static void hero_mddi_disable(struct drm_simple_display_pipe *pipe)
{
	struct hero_mddi *h = container_of(pipe, struct hero_mddi, pipe);
	int idx;

	if (h->shutting_down || !drm_dev_enter(&h->drm, &idx))
		goto out;
	mutex_lock(&h->lock);
	hero_push_hold(h);
	hero_push_cancel(h);
	if (h->async)
		drm_crtc_vblank_off(&pipe->crtc);
	hero_push_release(h);
	if (h->panel_on) {
		h->sleep_pending = true;
		schedule_delayed_work(&h->sleep_work, msecs_to_jiffies(HERO_SLEEP_DELAY_MS));
	}
	mutex_unlock(&h->lock);
	drm_dev_exit(idx);
out:
	if (h->async)
		hero_send_event(&pipe->crtc);
}

static void hero_mddi_update(struct drm_simple_display_pipe *pipe, struct drm_plane_state *old_state)
{
	struct hero_mddi *h = container_of(pipe, struct hero_mddi, pipe);
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_plane_state *st = pipe->plane.state;
	struct drm_pending_vblank_event *ev = NULL;
	struct drm_rect rect;
	int idx;

	if (h->async) {		/* the event goes with the frame, or out now if there is no frame */
		spin_lock_irq(&crtc->dev->event_lock);
		ev = crtc->state->event;
		crtc->state->event = NULL;
		spin_unlock_irq(&crtc->dev->event_lock);
	}
	if (!crtc->state->active || !st->fb || h->shutting_down)
		goto out;
	if (!drm_atomic_helper_damage_merged(old_state, st, &rect))
		goto out;
	if (!drm_dev_enter(&h->drm, &idx))
		goto out;
	mutex_lock(&h->lock);
	if (!h->panel_on || drm_atomic_crtc_needs_modeset(crtc->state)) {
		/* the CRTC is (re)enabled in this commit: hero_mddi_enable pushes the frame */
	} else if (!h->async) {
		hero_push_sync(h, st->fb, st);
	} else if (hero_link_ok(h) && !drm_crtc_vblank_get(crtc)) {
		hero_push_arm(h, drm_fb_dma_get_gem_addr(st->fb, st, 0), st->fb->pitches[0], ev, true);
		ev = NULL;
	}
	mutex_unlock(&h->lock);
	drm_dev_exit(idx);
out:
	if (ev) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, ev);
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static int hero_mddi_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct hero_mddi *h = container_of(pipe, struct hero_mddi, pipe);
	unsigned long f;

	spin_lock_irqsave(&h->te_lock, f);
	h->te_enabled_at = ktime_get();
	h->te_enabled = true;
	h->te_enables++;
	spin_unlock_irqrestore(&h->te_lock, f);
	enable_irq(h->te_irq);
	if (!hrtimer_active(&h->fallback))
		hrtimer_start(&h->fallback, hero_fallback_delay(), HRTIMER_MODE_REL);
	return 0;
}

/* the watchdog stops by itself once nothing is armed */
static void hero_mddi_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct hero_mddi *h = container_of(pipe, struct hero_mddi, pipe);
	unsigned long f;

	disable_irq_nosync(h->te_irq);
	spin_lock_irqsave(&h->te_lock, f);
	h->te_enabled = false;
	spin_unlock_irqrestore(&h->te_lock, f);
}

static enum drm_mode_status hero_mddi_mode_valid(struct drm_simple_display_pipe *pipe,
						 const struct drm_display_mode *mode)
{
	return mode->hdisplay == HERO_W && mode->vdisplay == HERO_H ? MODE_OK : MODE_BAD;
}

static const struct drm_simple_display_pipe_funcs hero_mddi_pipe_funcs = {
	.mode_valid = hero_mddi_mode_valid,
	.enable = hero_mddi_enable,
	.disable = hero_mddi_disable,
	.update = hero_mddi_update,
	.enable_vblank = hero_mddi_enable_vblank,
	.disable_vblank = hero_mddi_disable_vblank,
};

static int hero_mddi_get_modes(struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &hero_mode);
}

static const struct drm_connector_helper_funcs hero_mddi_connector_hfuncs = {
	.get_modes = hero_mddi_get_modes,
};

static const struct drm_connector_funcs hero_mddi_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/*
 * The default tail, but waiting for the commit's flip (sent when its DMA starts, or right away when there
 * is nothing to push) instead of the next vblank; the fake vblank covers unpaced mode (no vblank).
 */
static void hero_mddi_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;

	drm_atomic_helper_commit_modeset_disables(dev, state);
	drm_atomic_helper_commit_planes(dev, state, 0);
	drm_atomic_helper_commit_modeset_enables(dev, state);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(dev, state);
	drm_atomic_helper_cleanup_planes(dev, state);
}

static const struct drm_mode_config_helper_funcs hero_mddi_mode_config_helpers = {
	.atomic_commit_tail = hero_mddi_commit_tail,
};

/*
 * A blocking commit (fbdev damage, DIRTYFB, SetCrtc) returns once its frame is on the panel, as in stage 3:
 * single-buffered clients (fbcon's shadow blit) write the same buffer again right after it. Page flips
 * (nonblocking) get their event when DMA2 starts, and the next frame can be drawn during the transfer.
 */
static int hero_mddi_atomic_commit(struct drm_device *dev, struct drm_atomic_commit *state, bool nonblock)
{
	struct hero_mddi *h = container_of(dev, struct hero_mddi, drm);
	int ret = drm_atomic_helper_commit(dev, state, nonblock);

	if (!ret && !nonblock && h->async) {
		h->sync_waits++;
		hero_wait_dma_idle(h);
	}
	return ret;
}

static const struct drm_mode_config_funcs hero_mddi_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = hero_mddi_atomic_commit,
};

static int hero_bl_update(struct backlight_device *bd)
{
	struct hero_mddi *h = bl_get_data(bd);
	int br = backlight_get_brightness(bd);

	mutex_lock(&h->lock);
	if (h->panel_on) {		/* vendor: brightness changes only while the panel is on */
		hero_push_hold(h);
		if (h->bl_set)
			hero_set_brightness(h, br, BIT(3));
		else
			hero_backlight_on(h);	/* first change after HBOOT: full CABC setup */
		hero_push_release(h);
	}
	mutex_unlock(&h->lock);
	return 0;
}

static const struct backlight_ops hero_bl_ops = {
	.update_status = hero_bl_update,
};

static const u32 hero_mddi_formats[] = { DRM_FORMAT_RGB565 };

DEFINE_DRM_GEM_DMA_FOPS(hero_mddi_fops);

static const struct drm_driver hero_mddi_driver = {
	.driver_features	= DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops			= &hero_mddi_fops,
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name			= "hero-mddi",
	.desc			= "HTC Hero MDP DMA2 / MDDI / EID panel",
	.major			= 1,
	.minor			= 0,
};

static struct hero_mddi *h_of(struct drm_device *drm)
{
	return container_of(drm, struct hero_mddi, drm);
}

/*
 * The fbdev emulation (shadowed: hero_mddi has damage clips) pushes mmap writes after a deferred-I/O delay
 * the DRM core sets to HZ/20 = 50 ms: at most 20 updates/s for an fbdev client (hero-art D53). fbcon's own
 * drawing does not wait for it. The delay is read each time the work is scheduled, so it can change live.
 */
static void hero_fbdev_delay_apply(struct hero_mddi *h)
{
	struct drm_fb_helper *fbh = h->drm.fb_helper;

	if (fbh && fbh->info && fbh->info->fbdefio)
		fbh->info->fbdefio->delay = max(1UL, msecs_to_jiffies(fbdev_delay_ms));
}

static int hero_fbdev_delay_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);

	if (!ret && hero_g)
		hero_fbdev_delay_apply(hero_g);
	return ret;
}

static const struct kernel_param_ops hero_fbdev_delay_ops = {
	.set = hero_fbdev_delay_set,
	.get = param_get_uint,
};
module_param_cb(fbdev_delay_ms, &hero_fbdev_delay_ops, &fbdev_delay_ms, 0644);
MODULE_PARM_DESC(fbdev_delay_ms, "fbdev deferred-I/O delay for mmap writers, ms (DRM default 50; >= 1 tick)");

/* hero_mddi.te=0/1: TEOFF / TEON to the panel (tests the bounded fallback: no TE -> vsync_miss) */
static int hero_te_set(const char *val, const struct kernel_param *kp)
{
	struct hero_mddi *h = hero_g;
	bool on;
	int ret = kstrtobool(val, &on);

	if (ret)
		return ret;
	if (!h)
		return -ENODEV;
	mutex_lock(&h->lock);
	if (h->panel_on) {
		u8 p[4] = { };

		hero_push_hold(h);
		ret = hero_mddi_write(h, on ? TEON : TEOFF, p, 4);
		hero_push_release(h);
		if (!ret)
			h->te_on = on;
	} else {
		ret = -EAGAIN;
	}
	mutex_unlock(&h->lock);
	return ret;
}

static int hero_te_get(char *buf, const struct kernel_param *kp)
{
	return sprintf(buf, "%d\n", hero_g ? hero_g->te_on : -1);
}

static const struct kernel_param_ops hero_te_ops = { .set = hero_te_set, .get = hero_te_get };
module_param_cb(te, &hero_te_ops, NULL, 0644);
MODULE_PARM_DESC(te, "write 1/0: send TEON/TEOFF to the panel (read: last sent)");

static ssize_t vsync_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_mddi *h = hero_g;

	if (!h)
		return -ENODEV;
	return sysfs_emit(buf, "te_irq %d te_on %d irqs %u waits %u hits %u miss %u period_us %u min %u max %u "
			  "wait_max_us %u timeout_ms %d pushes %u dma_timeouts %u async %d te_enabled %d "
			  "enables %u stale %u low %u synth %u events %u busy_skips %u superseded %u cancelled %u "
			  "sync_waits %u sleeps_skipped %u fbdev_delay_ms %u dma_us %u min %u max %u\n", h->te_irq, h->te_on,
			  h->te_irqs, h->te_waits, h->te_hits, h->te_miss, h->te_period_us, h->te_period_min,
			  h->te_period_max, h->te_wait_max_us, vsync_timeout_ms, h->pushes, h->timeouts,
			  h->async, h->te_enabled, h->te_enables, h->te_stale, h->te_low, h->te_synth, h->events,
			  h->busy_skips, h->superseded, h->cancelled, h->sync_waits, h->sleeps_skipped, fbdev_delay_ms, h->dma_us,
			  h->dma_us_min, h->dma_us_max);
}
/*
 * "dma": time one DMA2 transfer of the frame on the panel, busy-polled (10 us), unpaced. The paced pushes
 * only show whether a transfer is done by the next TE (busy_skips); this gives its length (A4b t6/t8: a
 * transfer takes 19.4 ms, 18.9 ms with EBI1 at 160 MHz: longer than one 16.4 ms panel frame. 3.4 M7 7b's
 * 12.3 ms was a CCNT conversion).
 */
static void hero_dma_measure(struct hero_mddi *h)
{
	ktime_t t0;
	u32 v, us;
	int ret;

	mutex_lock(&h->lock);
	if (h->async && h->panel_on && h->last_addr && hero_link_ok(h)) {
		hero_push_hold(h);
		hero_dma_program(h, h->last_addr, h->last_pitch);
		t0 = ktime_get();
		writel(0, h->mdp + MDP_DMA_START);
		ret = readl_poll_timeout_atomic(h->mdp + MDP_INTR_STATUS, v, v & DL0_DMA2_TERM_DONE, 10, 100000);
		us = ktime_us_delta(ktime_get(), t0);
		writel(DL0_DMA2_TERM_DONE, h->mdp + MDP_INTR_CLEAR);
		h->dma_us = ret ? 0 : us;
		if (!ret && (!h->dma_us_min || us < h->dma_us_min))
			h->dma_us_min = us;
		if (!ret && us > h->dma_us_max)
			h->dma_us_max = us;
		hero_push_release(h);
	}
	mutex_unlock(&h->lock);
}

/* "dma": see hero_dma_measure. Anything else resets the extremes (period min/max, longest wait): boot-time
 * scheduling latency and the TEON transition at probe otherwise dominate them (A4 t1: 120 ms wait, 445 us
 * period, both during boot) */
static ssize_t vsync_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t n)
{
	struct hero_mddi *h = hero_g;

	if (!h)
		return -ENODEV;
	if (sysfs_streq(buf, "dma"))
		hero_dma_measure(h);
	else
		h->te_period_min = h->te_period_max = h->te_wait_max_us = 0;
	return n;
}
static DEVICE_ATTR_RW(vsync);


/* LTS C8: the panel power cut needs GPIO 58 as HBOOT leaves it (output, high = out of reset) */
static void hero_power_setup(struct hero_mddi *h, struct device *dev)
{
	static const u32 regs[8] = { MDDI_BPS, MDDI_SPM, MDDI_TA1_LEN, MDDI_TA2_LEN, MDDI_DISP_WAKE,
				     MDDI_REV_RATE_DIV, MDDI_PAD_CTL, MDDI_DRIVER_START_CNT };
	int i, dir = -1, lvl = -1;

	for (i = 0; i < 8; i++)
		h->hboot_regs[i] = readl(h->pmdh + regs[i]);
	h->rst = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (!IS_ERR_OR_NULL(h->rst)) {
		dir = gpiod_get_direction(h->rst);
		lvl = gpiod_get_raw_value(h->rst);
		/* output and high (deasserted): take it over at the same level, no glitch */
		if (dir == GPIO_LINE_DIRECTION_OUT && lvl == 1 && !gpiod_direction_output(h->rst, 0))
			h->power_ok = true;
	}
	drm_info(&h->drm, "panel power: reset gpio %s (dir %d raw %d): power cut %s (hero_mddi.panel_power_off=%d); "
		 "HBOOT host BPS 0x%x SPM 0x%x TA1 0x%x TA2 0x%x DISP_WAKE 0x%x REV_RATE_DIV 0x%x PAD_CTL 0x%x START_CNT 0x%x\n",
		 IS_ERR_OR_NULL(h->rst) ? "missing" : "found", dir, lvl, h->power_ok ? "available" : "UNAVAILABLE",
		 panel_power_off, h->hboot_regs[0], h->hboot_regs[1], h->hboot_regs[2], h->hboot_regs[3],
		 h->hboot_regs[4], h->hboot_regs[5], h->hboot_regs[6], h->hboot_regs[7]);
}

static ssize_t panel_power_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_mddi *h = hero_g;

	if (!h)
		return -ENODEV;
	return sysfs_emit(buf, "panel_power_off %d power_ok %d panel_on %d powered_off %d clks_off %d offs %u ons %u "
			  "host_timeouts %u writes %u wr_timeouts %u rst %d\n", panel_power_off, h->power_ok,
			  h->panel_on, h->powered_off, h->clks_off, h->power_offs, h->power_ons, h->link_timeouts, h->writes,
			  h->wr_timeouts, IS_ERR_OR_NULL(h->rst) ? -1 : gpiod_get_raw_value(h->rst));
}
static DEVICE_ATTR_RO(panel_power);

static struct attribute *hero_mddi_attrs[] = { &dev_attr_vsync.attr, &dev_attr_panel_power.attr, NULL };
ATTRIBUTE_GROUPS(hero_mddi);

/* count TE edges for 200 ms (probe-time evidence: does HBOOT leave TE on?) */
static unsigned int hero_te_sample(struct hero_mddi *h)
{
	unsigned int n0 = h->te_irqs;

	msleep(200);
	return h->te_irqs - n0;
}

static void hero_te_setup(struct hero_mddi *h, struct device *dev)
{
	u32 pin = 0;
	int irq, ret, rc = 0;
	unsigned int before, after;

	if (!vsync) {
		drm_info(&h->drm, "vsync: off (hero_mddi.vsync=0): pushes unpaced\n");
		return;
	}
	h->te = devm_gpiod_get_optional(dev, "te", GPIOD_IN);
	if (IS_ERR_OR_NULL(h->te)) {
		drm_info(&h->drm, "vsync: no te-gpios (%d): pushes unpaced\n", PTR_ERR_OR_ZERO(h->te));
		h->te = NULL;
		return;
	}
	of_property_read_u32_index(dev->of_node, "te-gpios", 1, &pin);
#if IS_ENABLED(CONFIG_ARCH_MSM7X00)
	/* vendor config_vsync: function 1, input, pull-down, 2 mA (3.4 9a: 0x8611, rc 0) */
	rc = msm_gpio_tlmm_config(PCOM_GPIO_CFG(pin, 1, PCOM_GPIO_INPUT, PCOM_GPIO_PULL_DOWN, PCOM_GPIO_2MA));
#endif
	irq = gpiod_to_irq(h->te);
	if (irq < 0) {
		drm_warn(&h->drm, "vsync: gpio %u has no IRQ (%d): pushes unpaced\n", pin, irq);
		return;
	}
	ret = devm_request_irq(dev, irq, hero_te_irq, IRQF_TRIGGER_RISING, "hero-te", h);
	if (ret) {
		drm_warn(&h->drm, "vsync: request_irq(%d) %d: pushes unpaced\n", irq, ret);
		return;
	}
	h->te_irq = irq;
	before = hero_te_sample(h);
	EID(h, TEON, 0x00, 0x00, 0x00, 0x00);	/* mode 0: V-blank only (vendor eid_client_init) */
	h->te_on = true;
	after = hero_te_sample(h);
	drm_info(&h->drm, "vsync: TE on gpio %u (irq %d, rising, TLMM rc %d, level now %d): %u edges in 200 ms "
		 "as HBOOT left the panel, %u after TEON; fallback %d ms\n", pin, irq, rc,
		 gpiod_get_value(h->te), before, after, vsync_timeout_ms);
}

static int hero_mddi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hero_mddi *h;
	struct drm_device *drm;
	struct clk *clk;
	int ret;

	h = devm_drm_dev_alloc(dev, &hero_mddi_driver, struct hero_mddi, drm);
	if (IS_ERR(h))
		return PTR_ERR(h);
	drm = &h->drm;
	h->mdp = devm_platform_ioremap_resource_byname(pdev, "mdp");
	if (IS_ERR(h->mdp))
		return PTR_ERR(h->mdp);
	h->pmdh = devm_platform_ioremap_resource_byname(pdev, "pmdh");
	if (IS_ERR(h->pmdh))
		return PTR_ERR(h->pmdh);
	/* HBOOT left both on; take a reference so they stay on (PCOM clocks: refcounted by the modem) */
	clk = devm_clk_get_enabled(dev, "mdp");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "mdp clock\n");
	h->mdp_clk = clk;
	clk = devm_clk_get_enabled(dev, "pmdh");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "pmdh clock\n");
	h->pmdh_clk = clk;
	hero_power_setup(h, dev);
	ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	h->ll = dmam_alloc_coherent(dev, PAGE_SIZE, &h->ll_dma, GFP_KERNEL);
	if (!h->ll)
		return -ENOMEM;
	ret = drmm_mutex_init(drm, &h->lock);
	if (ret)
		return ret;
	spin_lock_init(&h->te_lock);
	spin_lock_init(&h->push_lock);
	init_waitqueue_head(&h->push_wq);
	INIT_DELAYED_WORK(&h->sleep_work, hero_sleep_work);
	hrtimer_setup(&h->fallback, hero_fallback, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	h->panel_on = true;		/* HBOOT left it initialised and lit (M7 7a) */
	hero_te_setup(h, dev);
	{
		struct backlight_properties props = {
			.type = BACKLIGHT_RAW,
			.max_brightness = 255,
			.brightness = 255,
		};

		h->bl = devm_backlight_device_register(dev, "lcd-backlight", dev, h, &hero_bl_ops, &props);
		if (IS_ERR(h->bl))
			return dev_err_probe(dev, PTR_ERR(h->bl), "backlight\n");
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.funcs = &hero_mddi_mode_config_funcs;
	drm->mode_config.helper_private = &hero_mddi_mode_config_helpers;
	drm->mode_config.min_width = drm->mode_config.max_width = HERO_W;
	drm->mode_config.min_height = drm->mode_config.max_height = HERO_H;
	drm->mode_config.preferred_depth = 16;

	drm_connector_helper_add(&h->connector, &hero_mddi_connector_hfuncs);
	ret = drm_connector_init(drm, &h->connector, &hero_mddi_connector_funcs, DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	ret = drm_simple_display_pipe_init(drm, &h->pipe, &hero_mddi_pipe_funcs, hero_mddi_formats,
					   ARRAY_SIZE(hero_mddi_formats), NULL, &h->connector);
	if (ret)
		return ret;
	drm_plane_enable_fb_damage_clips(&h->pipe.plane);
	if (h->te_irq) {
		/* stage 4: TE is the vblank; its IRQ is on only while DRM holds a vblank reference */
		ret = drm_vblank_init(drm, 1);
		if (ret)
			return ret;
		disable_irq(h->te_irq);
		h->async = true;
	}
	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, drm);
	hero_g = h;
	drm_info(drm, "320x480 RGB565 over MDP DMA2 / MDDI (link STAT 0x%08x INT 0x%08x INTEN 0x%08x)\n",
		 readl(h->pmdh + MDDI_STAT), readl(h->pmdh + MDDI_INT), readl(h->pmdh + MDDI_INTEN));
	drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565);
	hero_fbdev_delay_apply(h);
	drm_info(drm, "push: %s; fbdev deferred-I/O delay %u ms\n", h->async ?
		 "asynchronous, started by TE (DRM vblank), flip event at DMA start" : "synchronous, unpaced",
		 fbdev_delay_ms);
	return 0;
}

static void hero_mddi_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	hero_g = NULL;
	if (h_of(drm)->powered_off) {
		hero_clocks_set(h_of(drm), false);	/* balance the devm disable_unprepare */
		h_of(drm)->powered_off = false;
	}
	drm_dev_unplug(drm);
	hrtimer_cancel(&h_of(drm)->fallback);
	cancel_delayed_work_sync(&h_of(drm)->sleep_work);
	drm_atomic_helper_shutdown(drm);
}

static void hero_mddi_shutdown(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct hero_mddi *h = container_of(drm, struct hero_mddi, drm);

	/* leave the panel as HBOOT left it: awake and lit */
	mutex_lock(&h->lock);
	h->shutting_down = true;
	h->sleep_pending = false;
	hero_push_hold(h);		/* no more starts: the frame on the panel stays */
	hero_push_cancel(h);
	if (!h->panel_on) {
		hero_panel_wake(h);
		hero_backlight_on(h);
	}
	mutex_unlock(&h->lock);
	drm_atomic_helper_shutdown(drm);
}

static const struct of_device_id hero_mddi_of_match[] = {
	{ .compatible = "htc,hero-mdp-mddi" },
	{ }
};
MODULE_DEVICE_TABLE(of, hero_mddi_of_match);

static struct platform_driver hero_mddi_platform_driver = {
	.driver = {
		.name = "hero-mddi",
		.of_match_table = hero_mddi_of_match,
		.dev_groups = hero_mddi_groups,
	},
	.probe = hero_mddi_probe,
	.remove = hero_mddi_remove,
	.shutdown = hero_mddi_shutdown,
};
module_platform_driver(hero_mddi_platform_driver);

MODULE_DESCRIPTION("HTC Hero MDP DMA2 / MDDI / EID panel DRM driver");
MODULE_LICENSE("GPL");
