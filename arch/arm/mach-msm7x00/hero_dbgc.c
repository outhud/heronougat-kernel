// SPDX-License-Identifier: GPL-2.0
/*
 * Hero DBGC console: the kernel log written into the old-style ram_console in SMI at 0x007a0000
 * (128 KiB: {u32 sig 0x43474244 "DBGC", u32 start, u32 size, data[]}, no ECC).
 *
 * Source: the 2.6.35 ram_console layout and the 3.4 persistent_ram (ECC off) port: port-3.4/0004,
 *         0006 (plain stores, no exclusives on SMI); decoded by the 2.6.35 collector (raw copy,
 *         /proc/last_kmsg_raw) and tools/m4_rc.py, unchanged.
 * Why:    no serial console on the Hero. Registered from the board's .map_io (paging_init), with
 *         CON_PRINTBUFFER, so the whole log from the banner on survives a restart.
 *         start = next write offset, size = bytes valid (= capacity once wrapped).
 */
#include <linux/console.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/hero_crumb.h>

#define DBGC_CAP	(HC_DBGC_SIZE - 12)

static u32 dbgc_start, dbgc_size;
static DEFINE_RAW_SPINLOCK(dbgc_lock);

static void dbgc_write(struct console *con, const char *s, unsigned int n)
{
	void __iomem *b = (void __iomem *)HC_DBGC_VIRT;
	unsigned long flags;

	raw_spin_lock_irqsave(&dbgc_lock, flags);
	while (n--) {
		writeb_relaxed(*s++, b + 12 + dbgc_start);
		if (++dbgc_start >= DBGC_CAP)
			dbgc_start = 0;
		if (dbgc_size < DBGC_CAP)
			dbgc_size++;
	}
	writel_relaxed(dbgc_start, b + 4);
	writel(dbgc_size, b + 8);
	raw_spin_unlock_irqrestore(&dbgc_lock, flags);
}

static struct console hero_dbgc_console = {
	.name	= "dbgc",
	.write	= dbgc_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED | CON_ANYTIME,
	.index	= -1,
};

/* called from the board .map_io right after the static map of the SMI section exists */
void __init hero_dbgc_init(void)
{
	void __iomem *b = (void __iomem *)HC_DBGC_VIRT;
	u32 old_start = readl(b + 4), old_size = readl(b + 8), sig = readl(b);

	/* the collector has copied the previous boot's buffer before we got here: start afresh */
	dbgc_start = dbgc_size = 0;
	writel(0, b + 4);
	writel(0, b + 8);
	writel(HC_DBGC_SIG, b);
	hero_crumb_arg(HC_DBGC, (sig == HC_DBGC_SIG ? 0x80000000 : 0) |
		       ((old_start >> 6) & 0x7fff) | ((old_size >> 6) & 0xffff) << 15);
	register_console(&hero_dbgc_console);
}
