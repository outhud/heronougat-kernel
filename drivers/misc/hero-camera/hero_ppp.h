/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/* hero_ppp.h - /dev/hero_ppp: MDP PPP blits (hero-art stage 15, drivers/misc/hero-camera/hero_ppp.c). Userspace and
 * kernel share this header (32-bit layout). Formats are the vendor <linux/msm_mdp.h> MDP_* values. */
#ifndef _HERO_PPP_H
#define _HERO_PPP_H
#include <linux/types.h>
#include <linux/ioctl.h>

enum {
	MDP_RGB_565, MDP_XRGB_8888, MDP_Y_CBCR_H2V2, MDP_ARGB_8888, MDP_RGB_888, MDP_Y_CRCB_H2V2,
	MDP_YCRYCB_H2V1, MDP_Y_CRCB_H2V1, MDP_Y_CBCR_H2V1, MDP_RGBA_8888, MDP_BGRA_8888, MDP_RGBX_8888,
	MDP_IMGTYPE_LIMIT
};

struct hero_ppp_img {
	__u32 width, height;	/* pixels */
	__u32 format;		/* MDP_* */
	__u32 offset;		/* bytes from the start of the buffer */
	__u32 stride;		/* destination only: bytes per row (source rows are width * bpp) */
	__s32 fd;		/* /dev/pmem_* fd or dma-buf fd */
};

struct hero_ppp_rect {
	__u32 x, y, w, h;
};

#define HERO_PPP_DITHER	0x1

struct hero_ppp_blit {
	struct hero_ppp_img src, dst;
	struct hero_ppp_rect src_rect, dst_rect;	/* scaled 0.25x..4x when the sizes differ */
	__u32 flags;
};

#define HERO_PPP_IOCTL_BLIT	_IOW('P', 1, struct hero_ppp_blit)
#endif
