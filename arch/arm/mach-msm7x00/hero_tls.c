// SPDX-License-Identifier: GPL-2.0
/*
 * TLS mirror at 0xffff0ff0 for Android <= 2.x bionic (the stock static adbd 2.1), 6.x version.
 *
 * Source: port-3.4/0011 (asm/tls.h + traps.c: also store the TLS at 0xffff0ff0).
 * Why:    old bionic reads its TLS word at 0xffff0ff0 directly; with only the CP15 register set
 *         it reads 0 (M5 u3). With hardware TLS that word is unused padding in the kuser page. 6.x
 *         maps the vector page read-only (no CPU_USE_DOMAINS) and this D-cache is VIPT aliasing
 *         (dmesg on the Hero), so the word is written through a kernel alias of the vector page
 *         with the same cache colour as 0xffff0000: same cache line, no maintenance. Called from
 *         the thread-switch notifier (next thread) and from set_tls() (asm/tls.h hook).
 */
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/notifier.h>
#include <linux/vmalloc.h>
#include <asm/shmparam.h>
#include <asm/thread_notify.h>
#include <asm/tls.h>

extern void *vectors_page;
static volatile unsigned long *hero_tls_word;

void hero_tls_mirror(unsigned long val)
{
	if (hero_tls_word)
		*hero_tls_word = val;
}

static int hero_tls_notify(struct notifier_block *nb, unsigned long cmd, void *t)
{
	struct thread_info *ti = t;

	if (cmd == THREAD_NOTIFY_SWITCH)
		hero_tls_mirror(ti->tp_value[0]);
	return NOTIFY_DONE;
}

static struct notifier_block hero_tls_nb = { .notifier_call = hero_tls_notify };

static int __init hero_tls_init(void)
{
	struct page *pg[SHMLBA / PAGE_SIZE];
	unsigned long va;
	unsigned int i;
	void *w;

	if (!vectors_page)
		return -ENOMEM;
	/* the same page in every slot of a SHMLBA window: one slot has the colour of 0xffff0000 */
	for (i = 0; i < ARRAY_SIZE(pg); i++)
		pg[i] = virt_to_page(vectors_page);
	w = vmap(pg, ARRAY_SIZE(pg), VM_MAP, PAGE_KERNEL);
	if (!w) {
		pr_err("hero_tls: no alias of the vector page\n");
		return -ENOMEM;
	}
	va = (unsigned long)w;
	va += (0xffff0000UL - va) & (SHMLBA - 1);
	hero_tls_word = (unsigned long *)(va + 0xff0);
	thread_register_notifier(&hero_tls_nb);
	pr_info("hero_tls: TLS mirrored at 0xffff0ff0 via alias %08lx (old bionic)\n", va);
	return 0;
}
early_initcall(hero_tls_init);
