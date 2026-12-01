/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * MSM7x00 hw3d: register and memory access for the userspace OpenGL ES 1.x driver of the Adreno 130
 * (ATI Imageon) GPU. The interface of the Android 2.x kernels (Google, 2007), unchanged, because the
 * only driver for this GPU is a binary userspace library written against it.
 */
#ifndef _UAPI_LINUX_MSM_HW3D_H
#define _UAPI_LINUX_MSM_HW3D_H

#include <linux/ioctl.h>

struct hw3d_region;

#define HW3D_IOCTL_MAGIC		'h'
#define HW3D_WAIT_FOR_REVOKE		_IO(HW3D_IOCTL_MAGIC, 0x80)
#define HW3D_WAIT_FOR_INTERRUPT		_IO(HW3D_IOCTL_MAGIC, 0x81)
#define HW3D_GET_REGIONS		_IOR(HW3D_IOCTL_MAGIC, 0x82, struct hw3d_region *)
/* gralloc pool (msm_hw3d.pool_kb): a dma-buf of at least size bytes in EBI; offset = GPU address - 0x100000 */
#define HW3D_ALLOC			_IOWR(HW3D_IOCTL_MAGIC, 0x83, struct hw3d_alloc)
/* the EBI offset and size of a pool dma-buf (-EINVAL for any other dma-buf) */
#define HW3D_BUF_INFO			_IOWR(HW3D_IOCTL_MAGIC, 0x84, struct hw3d_buf_info)

/* mmap offset = region id in bits 31..28 */
#define HW3D_REGION_OFFSET(id)		((((__u32)(id)) & 0xf) << 28)
#define HW3D_REGION_ID(addr)		(((__u32)(addr) >> 28) & 0xf)
#define HW3D_OFFSET_IN_REGION(addr)	((__u32)(addr) & ~(0xfUL << 28))

enum {
	HW3D_EBI		= 0,
	HW3D_SMI		= 1,
	HW3D_REGS		= 2,

	HW3D_NUM_REGIONS	= HW3D_REGS + 1,
};

/* 32-bit ARM only: the layout the 2.x userspace library uses */
struct hw3d_region {
	unsigned long		phys;
	unsigned long		map_offset;
	unsigned long		len;
};

#define HW3D_ALLOC_EBI			1

struct hw3d_alloc {
	__u32			size;		/* in: bytes; out: rounded up to pages */
	__u32			flags;		/* in: 0, or HW3D_ALLOC_EBI (never from SMI: scanout) */
	__s32			fd;		/* out: dma-buf, O_CLOEXEC */
	__u32			offset;		/* out: from the start of EBI */
};

struct hw3d_buf_info {
	__s32			fd;		/* in */
	__u32			region;		/* out: HW3D_EBI or HW3D_SMI */
	__u32			offset;		/* out */
	__u32			size;		/* out */
};

#endif /* _UAPI_LINUX_MSM_HW3D_H */
