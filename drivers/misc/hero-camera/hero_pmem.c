// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/media/platform/hero-camera/hero_pmem.c - Android "pmem" compatibility for the Hero camera
 * (hero-art stage 15, K1).
 *
 * HTC's liboemcamera.so (Android 2.1) and its clients take frame buffers from /dev/pmem_adsp (preview) and
 * /dev/pmem_camera (snapshot): open, mmap(size), ioctl(PMEM_GET_PHYS / PMEM_GET_SIZE), then hand the fd to the
 * camera driver (MSM_CAM_IOCTL_REGISTER_PMEM), which looks the buffer up with get_pmem_file(). The vendor kernel
 * carved 8 + 16 MB of SMI/EBI out for them; here every open file gets one physically contiguous buffer from CMA,
 * allocated at the first mmap (or PMEM_ALLOCATE) and freed when the file is released, so the memory is the
 * system's whenever the camera is closed.
 *
 * The mapping is write-combined (uncached) for both devices: the VFE in the ADSP writes the frames, so this
 * keeps CPU and DSP coherent without cache maintenance (the vendor pmem_adsp was uncached too; pmem_camera was
 * cached: snapshot reads are slower here, to revisit with explicit maintenance if it matters).
 *
 * Not supported (the camera does not use them): sub-allocations (PMEM_CONNECT / PMEM_MAP / PMEM_UNMAP), which
 * return -EINVAL. Cache ioctls are accepted and do nothing (nothing is cached).
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/miscdevice.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/mutex.h>
#include "hero_pmem.h"

#define PMEM_IOCTL_MAGIC	'p'
#define PMEM_GET_PHYS		_IOW(PMEM_IOCTL_MAGIC, 1, unsigned int)
#define PMEM_MAP		_IOW(PMEM_IOCTL_MAGIC, 2, unsigned int)
#define PMEM_GET_SIZE		_IOW(PMEM_IOCTL_MAGIC, 3, unsigned int)
#define PMEM_UNMAP		_IOW(PMEM_IOCTL_MAGIC, 4, unsigned int)
#define PMEM_ALLOCATE		_IOW(PMEM_IOCTL_MAGIC, 5, unsigned int)
#define PMEM_CONNECT		_IOW(PMEM_IOCTL_MAGIC, 6, unsigned int)
#define PMEM_GET_TOTAL_SIZE	_IOW(PMEM_IOCTL_MAGIC, 7, unsigned int)
#define PMEM_CACHE_FLUSH	_IOW(PMEM_IOCTL_MAGIC, 8, unsigned int)
#define PMEM_CLEAN_INV_CACHES	_IOW(PMEM_IOCTL_MAGIC, 11, unsigned int)
#define PMEM_CLEAN_CACHES	_IOW(PMEM_IOCTL_MAGIC, 12, unsigned int)
#define PMEM_INV_CACHES		_IOW(PMEM_IOCTL_MAGIC, 13, unsigned int)
#define PMEM_GET_FREE_SPACE	_IOW(PMEM_IOCTL_MAGIC, 14, unsigned int)
#define PMEM_ALLOCATE_ALIGNED	_IOW(PMEM_IOCTL_MAGIC, 15, unsigned int)

struct pmem_region { unsigned long offset; unsigned long len; };
struct pmem_freespace { unsigned long total; unsigned long largest; };
struct pmem_allocation { unsigned long size; unsigned int align; };

struct hero_pmem_dev {
	struct miscdevice misc;
	struct device *dma_dev;		/* the platform device (CMA, DMA ops) */
	unsigned long limit;		/* bytes this device may hold at once (the vendor carve-out size) */
	unsigned long in_use;
	struct mutex lock;
};

struct hero_pmem_buf {
	struct hero_pmem_dev *pd;
	struct mutex lock;
	void *vaddr;
	dma_addr_t phys;
	size_t size;
};

static unsigned int adsp_kb = 8192, camera_kb = 16384;
module_param(adsp_kb, uint, 0444);
MODULE_PARM_DESC(adsp_kb, "most /dev/pmem_adsp may hold at once (KiB, vendor carve-out 8 MiB)");
module_param(camera_kb, uint, 0444);
MODULE_PARM_DESC(camera_kb, "most /dev/pmem_camera may hold at once (KiB, vendor carve-out 16 MiB)");
static unsigned int allocs, alloc_fails;
module_param(allocs, uint, 0444);
module_param(alloc_fails, uint, 0444);

static struct hero_pmem_dev pdevs[2];

static int buf_alloc(struct hero_pmem_buf *b, size_t size)
{
	struct hero_pmem_dev *pd = b->pd;
	int rc = 0;

	size = PAGE_ALIGN(size);
	if (!size)
		return -EINVAL;
	mutex_lock(&pd->lock);
	if (pd->in_use + size > pd->limit) {
		rc = -ENOMEM;
		goto out;
	}
	b->vaddr = dma_alloc_wc(pd->dma_dev, size, &b->phys, GFP_KERNEL | __GFP_NOWARN);
	if (!b->vaddr) {
		alloc_fails++;
		dev_warn(pd->dma_dev, "%s: no contiguous %zu KiB\n", pd->misc.name, size >> 10);
		rc = -ENOMEM;
		goto out;
	}
	b->size = size;
	pd->in_use += size;
	allocs++;
	dev_dbg(pd->dma_dev, "%s: %zu KiB at %pad\n", pd->misc.name, size >> 10, &b->phys);
out:
	mutex_unlock(&pd->lock);
	return rc;
}

static int hero_pmem_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;	/* set by the misc core */
	struct hero_pmem_buf *b = kzalloc(sizeof(*b), GFP_KERNEL);

	if (!b)
		return -ENOMEM;
	b->pd = container_of(misc, struct hero_pmem_dev, misc);
	mutex_init(&b->lock);
	file->private_data = b;
	return 0;
}

static int hero_pmem_release(struct inode *inode, struct file *file)
{
	struct hero_pmem_buf *b = file->private_data;
	struct hero_pmem_dev *pd = b->pd;

	if (b->vaddr) {
		dma_free_wc(pd->dma_dev, b->size, b->vaddr, b->phys);
		mutex_lock(&pd->lock);
		pd->in_use -= b->size;
		mutex_unlock(&pd->lock);
	}
	kfree(b);
	return 0;
}

static int hero_pmem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct hero_pmem_buf *b = file->private_data;
	unsigned long len = vma->vm_end - vma->vm_start;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;
	int rc = 0;

	mutex_lock(&b->lock);
	if (!b->vaddr) {
		if (off) {
			rc = -EINVAL;
			goto out;
		}
		rc = buf_alloc(b, len);
		if (rc)
			goto out;
	}
	if (off > b->size || len > b->size - off) {
		rc = -EINVAL;
		goto out;
	}
	/* dma_mmap_wc maps from vm_pgoff into the buffer */
	rc = dma_mmap_wc(b->pd->dma_dev, vma, b->vaddr, b->phys, b->size);
out:
	mutex_unlock(&b->lock);
	return rc;
}

static long hero_pmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct hero_pmem_buf *b = file->private_data;
	struct hero_pmem_dev *pd = b->pd;
	void __user *up = (void __user *)arg;
	struct pmem_region r;
	long rc = 0;

	switch (cmd) {
	case PMEM_GET_PHYS:
	case PMEM_GET_SIZE:
		mutex_lock(&b->lock);
		r.offset = b->vaddr ? (unsigned long)b->phys : 0;
		r.len = b->vaddr ? b->size : 0;
		mutex_unlock(&b->lock);
		if (copy_to_user(up, &r, sizeof(r)))
			rc = -EFAULT;
		break;
	case PMEM_GET_TOTAL_SIZE:
		r.offset = 0;
		r.len = pd->limit;
		if (copy_to_user(up, &r, sizeof(r)))
			rc = -EFAULT;
		break;
	case PMEM_GET_FREE_SPACE: {
		struct pmem_freespace fs;

		mutex_lock(&pd->lock);
		fs.total = pd->limit - pd->in_use;
		fs.largest = fs.total;
		mutex_unlock(&pd->lock);
		if (copy_to_user(up, &fs, sizeof(fs)))
			rc = -EFAULT;
		break;
	}
	case PMEM_ALLOCATE:
	case PMEM_ALLOCATE_ALIGNED: {
		unsigned long size = arg;

		if (cmd == PMEM_ALLOCATE_ALIGNED) {
			struct pmem_allocation a;

			if (copy_from_user(&a, up, sizeof(a)))
				return -EFAULT;
			size = a.size;
		}
		mutex_lock(&b->lock);
		rc = b->vaddr ? -EINVAL : buf_alloc(b, size);
		mutex_unlock(&b->lock);
		break;
	}
	case PMEM_CACHE_FLUSH:
	case PMEM_CLEAN_INV_CACHES:
	case PMEM_CLEAN_CACHES:
	case PMEM_INV_CACHES:
		break;		/* write-combined: nothing cached */
	case PMEM_MAP:
	case PMEM_UNMAP:
	case PMEM_CONNECT:
	default:
		dev_info_ratelimited(pd->dma_dev, "%s: ioctl %08x not supported\n", pd->misc.name, cmd);
		rc = -EINVAL;
	}
	return rc;
}

static const struct file_operations hero_pmem_fops = {
	.owner = THIS_MODULE,
	.open = hero_pmem_open,
	.release = hero_pmem_release,
	.mmap = hero_pmem_mmap,
	.unlocked_ioctl = hero_pmem_ioctl,
};

/* Kernel side (vendor get_pmem_file/put_pmem_file): the buffer behind a pmem fd, with a file reference */
int hero_pmem_get_file(int fd, unsigned long *phys, void **kvaddr, unsigned long *len, struct file **filp)
{
	struct file *f = fget(fd);
	struct hero_pmem_buf *b;

	if (!f)
		return -EBADF;
	if (f->f_op != &hero_pmem_fops) {
		fput(f);
		return -EINVAL;
	}
	b = f->private_data;
	mutex_lock(&b->lock);
	if (!b->vaddr) {
		mutex_unlock(&b->lock);
		fput(f);
		return -EINVAL;
	}
	*phys = b->phys;
	if (kvaddr)
		*kvaddr = b->vaddr;
	*len = b->size;
	mutex_unlock(&b->lock);
	*filp = f;
	return 0;
}
EXPORT_SYMBOL_GPL(hero_pmem_get_file);

void hero_pmem_put_file(struct file *filp)
{
	fput(filp);
}
EXPORT_SYMBOL_GPL(hero_pmem_put_file);

static int hero_pmem_probe(struct platform_device *pdev)
{
	static const char *const names[2] = { "pmem_adsp", "pmem_camera" };
	int i, rc;

	rc = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (rc)
		return rc;
	for (i = 0; i < 2; i++) {
		struct hero_pmem_dev *pd = &pdevs[i];

		pd->dma_dev = &pdev->dev;
		pd->limit = (unsigned long)(i ? camera_kb : adsp_kb) << 10;
		mutex_init(&pd->lock);
		pd->misc.minor = MISC_DYNAMIC_MINOR;
		pd->misc.name = names[i];
		pd->misc.fops = &hero_pmem_fops;
		pd->misc.mode = 0660;
		rc = misc_register(&pd->misc);
		if (rc) {
			while (--i >= 0)
				misc_deregister(&pdevs[i].misc);
			return rc;
		}
	}
	dev_info(&pdev->dev, "pmem_adsp (up to %u KiB) and pmem_camera (up to %u KiB) from CMA, on demand\n",
		 adsp_kb, camera_kb);
	return 0;
}

static void hero_pmem_remove(struct platform_device *pdev)
{
	misc_deregister(&pdevs[1].misc);
	misc_deregister(&pdevs[0].misc);
}

static const struct of_device_id hero_pmem_of_match[] = {
	{ .compatible = "htc,hero-pmem" },
	{ }
};
MODULE_DEVICE_TABLE(of, hero_pmem_of_match);

static struct platform_driver hero_pmem_driver = {
	.probe = hero_pmem_probe,
	.remove = hero_pmem_remove,
	.driver = {
		.name = "hero_pmem",
		.of_match_table = hero_pmem_of_match,
	},
};
module_platform_driver(hero_pmem_driver);

MODULE_DESCRIPTION("HTC Hero pmem compatibility (CMA-backed /dev/pmem_adsp, /dev/pmem_camera)");
MODULE_LICENSE("GPL");
