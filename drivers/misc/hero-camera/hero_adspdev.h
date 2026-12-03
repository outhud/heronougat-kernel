/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * drivers/misc/hero-camera/hero_adspdev.h - shared between hero_adspdev.c (the /dev/adsp/<TASK> nodes, ioctl ABI,
 * pmem regions, events) and the per-module command checks: JPEG/LPM (hero_adspdev.c), video decoder
 * (hero_adspdev_vdec.c), video encoder (hero_adspdev_venc.c).
 */
#ifndef _HERO_ADSPDEV_H
#define _HERO_ADSPDEV_H
#include <linux/cdev.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>

#define ADSP_EVENT_MAX_SIZE	496

struct pmem_region {
	struct list_head list;
	unsigned long vaddr, paddr, len;
	void *kvaddr;			/* kernel mapping of the buffer (hero_pmem: write-combined, like the user's) */
	struct file *file;
};

struct adsp_ev {
	struct list_head list;
	uint32_t size;
	uint16_t msg_id, type;
	int is16;
	union {
		uint16_t msg16[ADSP_EVENT_MAX_SIZE / 2];
		uint32_t msg32[ADSP_EVENT_MAX_SIZE / 4];
	} data;
};

struct adspdev;

/* one /dev/adsp node: the ADSP module of the same name and its checks */
struct adspdev_node {
	const char *name;
	/* a command from userspace (queue, data, size): rewrite its buffer addresses (fixup helpers below), 0 = send it,
	 * nonzero = refuse it. Called with a->lock held. */
	int (*verify)(struct adspdev *a, unsigned int queue, void *data, size_t size);
	/* a DSP message before it goes to userspace (type 0 events only), may rewrite physical addresses back
	 * (paddr_fixup); NULL = none. Called with a->lock held. */
	void (*patch_event)(struct adspdev *a, struct adsp_ev *e);
};

struct adspdev {
	const char *name;
	int which;
	const struct adspdev_node *node;
	struct cdev cdev;
	struct device *device;
	/* per open */
	struct mutex lock;
	struct msm7k_adsp_module *module;
	struct list_head regions;
	spinlock_t evlock;
	struct list_head events;
	wait_queue_head_t evwait;
	int abort;
	uint32_t dec_fmt;		/* JPEG: decoder output format of the last DEC_CFG */
	unsigned int cmds, evs, fixups_failed;
};

/* the 32-bit userspace address at *field (len bytes long) -> physical, if it lies in one registered pmem region */
int hero_adspdev_fixup(struct adspdev *a, void *field, unsigned long len);
/* the same for an address split into two 16-bit halves (video commands); *kvaddr (if not NULL) gets the kernel
 * address of the buffer, so a check can read what the command points to */
int hero_adspdev_fixup_hilo(struct adspdev *a, uint16_t *high, uint16_t *low, unsigned long len, void **kvaddr);
/* a physical address in a DSP message -> the process's virtual address */
int hero_adspdev_paddr_fixup(struct adspdev *a, void *field);

extern const struct adspdev_node hero_adspdev_vdec_node;	/* VIDEOTASK, hero_adspdev_vdec.c */
extern const struct adspdev_node hero_adspdev_venc_node;	/* VIDEOENCTASK, hero_adspdev_venc.c */
#endif
