/* SPDX-License-Identifier: GPL-2.0-only */
/* hero_compat.h - what the vendor 2.6.35 msm camera code expects, on Linux 7.3 (hero-art stage 15) */
#ifndef _HERO_CAM_COMPAT_H
#define _HERO_CAM_COMPAT_H
#include <linux/types.h>
#include <linux/time.h>
#include <linux/time32.h>
#include <linux/timekeeping.h>
#include <linux/sizes.h>
#include "hero_pmem.h"

/* Android wakelocks: this kernel does not suspend yet; the camera keeps nothing awake */
struct wake_lock { int unused; };
#define WAKE_LOCK_SUSPEND	0
#define WAKE_LOCK_IDLE		1
static inline void wake_lock_init(struct wake_lock *l, int type, const char *name) { }
static inline void wake_lock_destroy(struct wake_lock *l) { }
static inline void wake_lock(struct wake_lock *l) { }
static inline void wake_lock_timeout(struct wake_lock *l, long timeout) { }
static inline void wake_unlock(struct wake_lock *l) { }

/* 32-bit ARM: the 2.x userspace struct timespec is two 32-bit longs = old_timespec32 */
#define timespec old_timespec32
static inline void hero_ktime_get_ts(struct old_timespec32 *ts)
{
	struct timespec64 t;

	ktime_get_ts64(&t);
	ts->tv_sec = t.tv_sec;
	ts->tv_nsec = t.tv_nsec;
}
#define ktime_get_ts(ts)	hero_ktime_get_ts(ts)

/* the ADSP transport (sound/arm/msm7k/msm7k-adsp.c) under the vendor names */
#include <linux/hero_adsp.h>
#define msm_adsp_module		msm7k_adsp_module
#define msm_adsp_ops		msm7k_adsp_ops
#define msm_adsp_get		msm7k_adsp_get
#define msm_adsp_put		msm7k_adsp_put
#define msm_adsp_enable		msm7k_adsp_enable
#define msm_adsp_disable	msm7k_adsp_disable
#define msm_adsp_write		msm7k_adsp_write

/* pmem (hero_pmem.c): vendor get_pmem_file(fd, &paddr, &kvaddr, &len, &file) with kvaddr an unsigned long */
static inline int get_pmem_file(int fd, unsigned long *paddr, unsigned long *kvaddr, unsigned long *len,
				struct file **filp)
{
	void *kv = NULL;
	int rc = hero_pmem_get_file(fd, paddr, &kv, len, filp);

	if (kvaddr)
		*kvaddr = (unsigned long)kv;
	return rc;
}
#define put_pmem_file(f)	hero_pmem_put_file(f)
#include "hero_board.h"

/* vendor GPIO calls on the sensor's reset / VCM power-down numbers (hero_cam.c owns the descriptors) */
int hero_cam_gpio_set(unsigned int gpio, int value);
#define gpio_request(g, label)		({ (void)(g); (void)(label); 0; })
#define gpio_free(g)			do { (void)(g); } while (0)
#define gpio_direction_output(g, v)	hero_cam_gpio_set((g), (v))

/* proc_comm CLKCTL_RPC_SET_FLAGS (23) on vfe_clk (41): the CAMIF clock source (msm_io7x.c) */
#include <linux/hero_pcom.h>
static inline int hero_vfe_clk_set_flags(unsigned int flags)
{
	unsigned int id = 41;
	int rc = msm_proc_comm(23, &id, &flags);

	/* vendor clock-pcom.c: the modem writes its status back into id (negative = refused) */
	return rc ? rc : (int)id;
}
#endif
