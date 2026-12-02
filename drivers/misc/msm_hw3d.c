// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x00 hw3d: register and memory access for the userspace OpenGL ES 1.x driver of the Adreno 130
 * (ATI Imageon) GPU of the MSM7200A (HTC Hero).
 *
 * A port of arch/arm/mach-msm/hw3d.c of the Android 2.6.29-2.6.35 kernels (Copyright (C) 2007 Google,
 * Inc.; Brian Swetland, Dima Zavin), with its userspace interface unchanged: the only driver for this
 * GPU is a binary library of that era (libGLES_qcom.so), which opens /dev/msm_hw3dc, maps the GPU's
 * registers and its two memory regions, and waits for the GPU interrupt through these ioctls.
 *
 * Nodes: /dev/msm_hw3dm (master: maps memory, never waits; gralloc) and /dev/msm_hw3dc (client: one
 * process at a time owns the GPU; a new client revokes the old one, which gets 2 s to let go before it
 * is killed).
 * Changes from the original: misc devices and device tree resources; no early suspend or wakelocks
 * (this kernel has no suspend); the clocks are enabled for as long as the driver is bound (proc_comm
 * clock calls may sleep, and the original enabled them under a spinlock); forked children do not get
 * the mappings: VM_DONTCOPY (the original zapped them in vm_ops->open); the kernel-internal get_msm_hw3d_file() for the MDP blitter is left out.
 */
#include <linux/clk.h>
#include <linux/dma-buf.h>
#include <linux/genalloc.h>
#include <linux/iosys-map.h>
#include <linux/scatterlist.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <uapi/linux/msm_hw3d.h>
#include <asm/cacheflush.h>

/*
 * Gralloc pool (hero-art stage 13h, HWC.md). The GPU addresses memory only through two windows of a 24-bit
 * space, EBI at GPU 0x100000 and SMI after it, so a buffer the GPU samples in place (the library's
 * GL_QUALCOMM_direct_texture) or renders into must lie in one of those regions. The library leaves the
 * first part of EBI to gralloc (its GraphicsOEMConfig reserve, 0x12c000 in the stock copy; the private
 * runtime copy reserves pool_kb). That part is handed out here as dma-bufs: any process can map them
 * (SurfaceFlinger, the apps), hero_mddi can scan them out (PRIME import: contiguous, DMA address =
 * physical address, no IOMMU), and the composer gets each buffer's EBI offset with HW3D_BUF_INFO.
 * pool_kb=0 (the default) leaves the driver exactly as before.
 * CPU mappings are cached by default (pool_cached): the ARM1136's data cache is VIPT aliasing and each
 * process maps a buffer at its own address, so begin/end_cpu_access (DMA_BUF_IOCTL_SYNC, from gralloc
 * lock/unlock) clean and invalidate the whole data cache (16 KB; one CP15 operation). pool_cached=0 maps
 * them write-combined instead (no flushes; slower CPU reads).
 */
static unsigned int pool_kb;
module_param(pool_kb, uint, 0444);
MODULE_PARM_DESC(pool_kb, "KiB at the start of the EBI region exported as dma-bufs for gralloc (0: off)");
static unsigned int pool_smi_kb;
module_param(pool_smi_kb, uint, 0444);
MODULE_PARM_DESC(pool_smi_kb, "KiB at the start of the SMI region added to the pool (needs the library's SMI reserve)");
static bool pool_cached = true;
module_param(pool_cached, bool, 0444);
MODULE_PARM_DESC(pool_cached, "map pool buffers cached (flush on sync) instead of write-combined");

struct mem_region {
	phys_addr_t		pbase;
	unsigned long		size;
	void __iomem		*vbase;
};

struct hw3d_info {
	struct miscdevice	master;
	struct miscdevice	client;
	int			irq;
	struct mem_region	regions[HW3D_NUM_REGIONS];

	wait_queue_head_t	irq_wq;
	bool			irq_pending;
	bool			irq_en;
	bool			revoking;

	struct timer_list	revoke_timer;
	wait_queue_head_t	revoke_wq;
	wait_queue_head_t	revoke_done_wq;
	unsigned int		waiter_cnt;

	spinlock_t		lock;
	struct file		*client_file;
	struct task_struct	*client_task;

	/* the 3D core clock runs while a client owns the GPU (clk-pcom switches HBOOT's unused clocks off at
	 * late_initcall_sync, including grp_3d: enabling it once at probe did not survive that) */
	struct clk		*grp;
	struct mutex		clk_mutex;
	bool			grp_on;

	struct gen_pool		*pool;		/* EBI [0, pool_size): gralloc buffers */
	size_t			pool_size;
	struct gen_pool		*pool_smi;	/* SMI [0, pool_smi_size): more of them (GPU offset after EBI) */
	size_t			pool_smi_size;
	atomic_t		pool_bufs;
	atomic_long_t		pool_used, pool_peak;
	atomic_t		pool_fails;
};
static struct hw3d_info *hw3d_info;

struct hw3d_data {
	struct vm_area_struct	*vmas[HW3D_NUM_REGIONS];
	struct mutex		mutex;
	bool			closing;
	bool			master;
};

#define REGION_PAGE_ID(pgoff)	((((u32)(pgoff)) >> (28 - PAGE_SHIFT)) & 0xf)
#define REGION_PAGE_OFFS(pgoff)	(((u32)(pgoff)) & ~(0xf << (28 - PAGE_SHIFT)))
#define REVOKE_TIMEOUT		(2 * HZ)

static void locked_irq_disable(struct hw3d_info *info)
{
	if (info->irq_en) {
		disable_irq_nosync(info->irq);
		info->irq_en = false;
	}
}

static void locked_irq_enable(struct hw3d_info *info)
{
	if (!info->irq_en) {
		enable_irq(info->irq);
		info->irq_en = true;
	}
}

static irqreturn_t hw3d_irq_handler(int irq, void *dev)
{
	struct hw3d_info *info = dev;
	unsigned long flags;

	/* level interrupt: masked here, the library acks the GPU and asks for the next one */
	spin_lock_irqsave(&info->lock, flags);
	locked_irq_disable(info);
	info->irq_pending = true;
	spin_unlock_irqrestore(&info->lock, flags);
	wake_up(&info->irq_wq);
	return IRQ_HANDLED;
}

static long hw3d_wait_for_interrupt(struct hw3d_info *info, struct hw3d_data *data)
{
	unsigned long flags;
	int ret;

	if (data->master)
		return -EPERM;
	for (;;) {
		spin_lock_irqsave(&info->lock, flags);
		if (info->irq_pending) {
			info->irq_pending = false;
			spin_unlock_irqrestore(&info->lock, flags);
			return 0;
		}
		locked_irq_enable(info);
		spin_unlock_irqrestore(&info->lock, flags);

		ret = wait_event_interruptible(info->irq_wq,
					       info->irq_pending || info->revoking || data->closing);
		if (ret == 0 && !info->irq_pending)
			ret = -EPIPE;
		if (ret < 0) {
			spin_lock_irqsave(&info->lock, flags);
			locked_irq_disable(info);
			spin_unlock_irqrestore(&info->lock, flags);
			return ret;
		}
	}
}

static long hw3d_wait_for_revoke(struct hw3d_info *info, struct hw3d_data *data)
{
	int ret;

	if (data->master)
		return -EPERM;
	ret = wait_event_interruptible(info->revoke_wq, info->revoking || data->closing);
	if (ret == 0 && data->closing)
		ret = -EPIPE;
	return ret < 0 ? ret : 0;
}

static void locked_client_done(struct hw3d_info *info)
{
	info->revoking = false;
	locked_irq_disable(info);
	wake_up(&info->revoke_done_wq);
}

static void hw3d_revoke_timeout(struct timer_list *t)
{
	struct hw3d_info *info = timer_container_of(info, t, revoke_timer);
	unsigned long flags;

	/* the old client had its chance to let go of the GPU */
	spin_lock_irqsave(&info->lock, flags);
	locked_irq_disable(info);
	if (info->client_task) {
		pr_info("hw3d: force revoke from pid %d\n", info->client_task->pid);
		send_sig(SIGKILL, info->client_task, 1);
		put_task_struct(info->client_task);
		info->client_task = NULL;
	}
	locked_client_done(info);
	spin_unlock_irqrestore(&info->lock, flags);
}

static void locked_revoke(struct hw3d_info *info)
{
	info->revoking = true;
	wake_up(&info->revoke_wq);
	mod_timer(&info->revoke_timer, jiffies + REVOKE_TIMEOUT);
}

static bool should_wakeup(struct hw3d_info *info, unsigned int cnt)
{
	unsigned long flags;
	bool ret;

	spin_lock_irqsave(&info->lock, flags);
	ret = cnt != info->waiter_cnt || !info->client_file;
	spin_unlock_irqrestore(&info->lock, flags);
	return ret;
}

static int hw3d_open(struct inode *inode, struct file *file)
{
	struct hw3d_info *info = hw3d_info;
	struct hw3d_data *data;
	unsigned long flags;
	unsigned int my_cnt;
	int ret;

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	mutex_init(&data->mutex);
	data->master = iminor(inode) == info->master.minor;
	file->private_data = data;
	if (data->master)
		return 0;

	spin_lock_irqsave(&info->lock, flags);
	if (info->client_file)
		locked_revoke(info);
	my_cnt = ++info->waiter_cnt;
	wake_up(&info->revoke_done_wq);		/* release earlier waiters */
	spin_unlock_irqrestore(&info->lock, flags);

	ret = wait_event_interruptible(info->revoke_done_wq, should_wakeup(info, my_cnt));

	spin_lock_irqsave(&info->lock, flags);
	if (ret == 0 && (my_cnt != info->waiter_cnt || info->client_file))
		ret = -EBUSY;
	if (ret == 0) {
		info->client_file = file;
		get_task_struct(current->group_leader);
		info->client_task = current->group_leader;
	}
	spin_unlock_irqrestore(&info->lock, flags);
	if (ret) {
		file->private_data = NULL;
		kfree(data);
		return ret;
	}
	mutex_lock(&info->clk_mutex);
	if (!info->grp_on) {
		ret = clk_prepare_enable(info->grp);
		info->grp_on = !ret;
	}
	mutex_unlock(&info->clk_mutex);
	pr_info("hw3d: pid %d got the gpu%s\n", current->group_leader->pid, ret ? " (3D clock failed)" : "");
	return 0;
}

static int hw3d_flush(struct file *file, fl_owner_t id)
{
	struct hw3d_info *info = hw3d_info;
	struct hw3d_data *data = file->private_data;

	if (!data || data->master)
		return 0;
	data->closing = true;		/* releases blocked ioctls */
	wake_up(&info->revoke_wq);
	wake_up(&info->irq_wq);
	return 0;
}

static int hw3d_release(struct inode *inode, struct file *file)
{
	struct hw3d_info *info = hw3d_info;
	struct hw3d_data *data = file->private_data;
	unsigned long flags;
	bool owner = false;

	file->private_data = NULL;
	if (!data->master) {
		spin_lock_irqsave(&info->lock, flags);
		if (info->client_task && info->client_task == current->group_leader) {
			put_task_struct(info->client_task);
			info->client_task = NULL;
		}
		if (info->client_file == file) {
			timer_delete(&info->revoke_timer);
			locked_client_done(info);
			info->client_file = NULL;
			owner = true;
		}
		spin_unlock_irqrestore(&info->lock, flags);
	}
	if (owner) {	/* the GPU is idle without an owner: its clock off (a new owner turns it on in open) */
		mutex_lock(&info->clk_mutex);
		if (info->grp_on && !info->client_file) {
			clk_disable_unprepare(info->grp);
			info->grp_on = false;
		}
		mutex_unlock(&info->clk_mutex);
	}
	kfree(data);
	return 0;
}

static void hw3d_vma_close(struct vm_area_struct *vma)
{
	struct hw3d_data *data = vma->vm_file->private_data;
	int i;

	if (!data)
		return;
	mutex_lock(&data->mutex);
	for (i = 0; i < HW3D_NUM_REGIONS; i++)
		if (data->vmas[i] == vma)
			data->vmas[i] = NULL;
	mutex_unlock(&data->mutex);
}

static const struct vm_operations_struct hw3d_vm_ops = {
	.close	= hw3d_vma_close,
};

static int hw3d_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct hw3d_info *info = hw3d_info;
	struct hw3d_data *data = file->private_data;
	unsigned long size = vma->vm_end - vma->vm_start;
	int region = REGION_PAGE_ID(vma->vm_pgoff);
	int ret = 0;

	if (region >= HW3D_NUM_REGIONS || size > info->regions[region].size ||
	    REGION_PAGE_OFFS(vma->vm_pgoff) != 0 || (size & ~PAGE_MASK))
		return -EINVAL;
	if (!data->master && (current->group_leader != info->client_task || info->revoking))
		return -EPERM;

	mutex_lock(&data->mutex);
	if (data->vmas[region]) {
		ret = -EBUSY;
		goto out;
	}
	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);	/* as the original: never cached */
	vm_flags_set(vma, VM_DONTCOPY);		/* a forked child gets no access: one process owns the GPU */
	ret = io_remap_pfn_range(vma, vma->vm_start, info->regions[region].pbase >> PAGE_SHIFT,
				 size, vma->vm_page_prot);
	if (ret) {
		ret = -EAGAIN;
		goto out;
	}
	/* a new owner never sees the previous owner's data; the gralloc pool is cleared per buffer instead */
	if (region == HW3D_EBI && info->pool)
		memset_io(info->regions[region].vbase + info->pool_size, 0,
			  info->regions[region].size - info->pool_size);
	else if (region == HW3D_SMI && info->pool_smi)
		memset_io(info->regions[region].vbase + info->pool_smi_size, 0,
			  info->regions[region].size - info->pool_smi_size);
	else if (region != HW3D_REGS)
		memset_io(info->regions[region].vbase, 0, info->regions[region].size);
	vma->vm_ops = &hw3d_vm_ops;
	data->vmas[region] = vma;
out:
	mutex_unlock(&data->mutex);
	return ret;
}

struct hw3d_buf {
	struct hw3d_info	*info;
	phys_addr_t		phys;
	size_t			size;
	u32			offset;		/* GPU address - 0x100000 (SMI follows EBI) */
	int			region;		/* HW3D_EBI or HW3D_SMI */
};

static void __iomem *hw3d_buf_vaddr(struct hw3d_buf *b)
{
	struct mem_region *r = &b->info->regions[b->region];

	return r->vbase + (b->phys - r->pbase);
}

static struct sg_table *hw3d_buf_map(struct dma_buf_attachment *a, enum dma_data_direction dir)
{
	struct hw3d_buf *b = a->dmabuf->priv;
	struct sg_table *sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);

	if (!sgt)
		return ERR_PTR(-ENOMEM);
	if (sg_alloc_table(sgt, 1, GFP_KERNEL)) {
		kfree(sgt);
		return ERR_PTR(-ENOMEM);
	}
	/* outside the kernel's RAM, so no struct page: importers here (DRM GEM DMA) use the DMA address,
	 * which is the physical address on this SoC (no IOMMU, no DMA offset) */
	sgt->sgl->length = b->size;
	sg_dma_address(sgt->sgl) = b->phys;
	sg_dma_len(sgt->sgl) = b->size;
	return sgt;
}

static void hw3d_buf_unmap(struct dma_buf_attachment *a, struct sg_table *sgt, enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static int hw3d_buf_mmap(struct dma_buf *db, struct vm_area_struct *vma)
{
	struct hw3d_buf *b = db->priv;
	unsigned long size = vma->vm_end - vma->vm_start;

	if (vma->vm_pgoff + (size >> PAGE_SHIFT) > b->size >> PAGE_SHIFT)
		return -EINVAL;
	if (!pool_cached)
		vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	return remap_pfn_range(vma, vma->vm_start, (b->phys >> PAGE_SHIFT) + vma->vm_pgoff, size,
			       vma->vm_page_prot);
}

/* every process maps a buffer at its own cache colour: write back and discard all of them */
static int hw3d_buf_cpu_access(struct dma_buf *db, enum dma_data_direction dir)
{
	if (pool_cached)
		flush_cache_all();
	return 0;
}

static int hw3d_buf_vmap(struct dma_buf *db, struct iosys_map *map)
{
	struct hw3d_buf *b = db->priv;

	iosys_map_set_vaddr(map, (void __force *)hw3d_buf_vaddr(b));
	return 0;
}

static void hw3d_buf_free(struct hw3d_buf *b)
{
	struct hw3d_info *info = b->info;

	gen_pool_free(b->region == HW3D_SMI ? info->pool_smi : info->pool, b->phys, b->size);
	atomic_long_sub(b->size, &info->pool_used);
	atomic_dec(&info->pool_bufs);
	kfree(b);
}

static void hw3d_buf_release(struct dma_buf *db)
{
	hw3d_buf_free(db->priv);
}

static const struct dma_buf_ops hw3d_buf_ops = {
	.map_dma_buf		= hw3d_buf_map,
	.unmap_dma_buf		= hw3d_buf_unmap,
	.mmap			= hw3d_buf_mmap,
	.begin_cpu_access	= hw3d_buf_cpu_access,
	.end_cpu_access		= hw3d_buf_cpu_access,
	.vmap			= hw3d_buf_vmap,
	.release		= hw3d_buf_release,
};

static long hw3d_alloc(struct hw3d_info *info, struct hw3d_alloc __user *ua)
{
	DEFINE_DMA_BUF_EXPORT_INFO(exp);
	struct hw3d_alloc a;
	struct hw3d_buf *b;
	struct dma_buf *db;
	long used;
	int fd;

	if (!info->pool)
		return -ENODEV;
	if (copy_from_user(&a, ua, sizeof(a)))
		return -EFAULT;
	if (!a.size || a.flags & ~HW3D_ALLOC_EBI)
		return -EINVAL;
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->info = info;
	b->size = PAGE_ALIGN(a.size);
	b->region = HW3D_EBI;
	b->phys = gen_pool_alloc(info->pool, b->size);
	if (!b->phys && info->pool_smi && !(a.flags & HW3D_ALLOC_EBI)) {
		b->region = HW3D_SMI;
		b->phys = gen_pool_alloc(info->pool_smi, b->size);
	}
	if (!b->phys) {
		atomic_inc(&info->pool_fails);
		kfree(b);
		return -ENOMEM;
	}
	b->offset = b->region == HW3D_EBI ? b->phys - info->regions[HW3D_EBI].pbase :
		    info->regions[HW3D_EBI].size + (b->phys - info->regions[HW3D_SMI].pbase);
	memset_io(hw3d_buf_vaddr(b), 0, b->size);	/* no data from an earlier owner */
	used = atomic_long_add_return(b->size, &info->pool_used);
	if (used > atomic_long_read(&info->pool_peak))
		atomic_long_set(&info->pool_peak, used);
	atomic_inc(&info->pool_bufs);

	exp.ops = &hw3d_buf_ops;
	exp.size = b->size;
	exp.flags = O_RDWR;
	exp.priv = b;
	db = dma_buf_export(&exp);
	if (IS_ERR(db)) {
		hw3d_buf_free(b);
		return PTR_ERR(db);
	}
	fd = dma_buf_fd(db, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(db);
		return fd;
	}
	a.fd = fd;
	a.offset = b->offset;
	a.size = b->size;
	if (copy_to_user(ua, &a, sizeof(a))) {
		/* the fd is installed; the caller can still close it */
		return -EFAULT;
	}
	return 0;
}

static long hw3d_buf_info(struct hw3d_buf_info __user *ui)
{
	struct hw3d_buf_info bi;
	struct dma_buf *db;
	struct hw3d_buf *b;

	if (copy_from_user(&bi, ui, sizeof(bi)))
		return -EFAULT;
	db = dma_buf_get(bi.fd);
	if (IS_ERR(db))
		return PTR_ERR(db);
	if (db->ops != &hw3d_buf_ops) {
		dma_buf_put(db);
		return -EINVAL;
	}
	b = db->priv;
	bi.region = b->region;
	bi.offset = b->offset;
	bi.size = b->size;
	dma_buf_put(db);
	return copy_to_user(ui, &bi, sizeof(bi)) ? -EFAULT : 0;
}

static long hw3d_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct hw3d_info *info = hw3d_info;
	struct hw3d_data *data = file->private_data;
	struct hw3d_region regions[HW3D_NUM_REGIONS];
	int i;

	if (!data)
		return -EINVAL;
	switch (cmd) {
	case HW3D_WAIT_FOR_REVOKE:
		return hw3d_wait_for_revoke(info, data);
	case HW3D_WAIT_FOR_INTERRUPT:
		return hw3d_wait_for_interrupt(info, data);
	case HW3D_GET_REGIONS:
		for (i = 0; i < HW3D_NUM_REGIONS; i++) {
			regions[i].phys = info->regions[i].pbase;
			regions[i].map_offset = HW3D_REGION_OFFSET(i);
			regions[i].len = info->regions[i].size;
		}
		if (copy_to_user((void __user *)arg, regions, sizeof(regions)))
			return -EFAULT;
		return 0;
	case HW3D_ALLOC:
		return hw3d_alloc(info, (struct hw3d_alloc __user *)arg);
	case HW3D_BUF_INFO:
		return hw3d_buf_info((struct hw3d_buf_info __user *)arg);
	default:
		return -EINVAL;
	}
}

static const struct file_operations hw3d_fops = {
	.owner		= THIS_MODULE,
	.open		= hw3d_open,
	.release	= hw3d_release,
	.flush		= hw3d_flush,
	.mmap		= hw3d_mmap,
	.unlocked_ioctl	= hw3d_ioctl,
};

static ssize_t pool_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hw3d_info *info = dev_get_drvdata(dev);

	return sysfs_emit(buf, "size %zu used %ld peak %ld buffers %d failed %d cached %d\n",
			  info->pool_size + info->pool_smi_size,
			  atomic_long_read(&info->pool_used), atomic_long_read(&info->pool_peak),
			  atomic_read(&info->pool_bufs), atomic_read(&info->pool_fails), pool_cached);
}
static DEVICE_ATTR_RO(pool);

static int hw3d_pool_init(struct device *dev, struct hw3d_info *info)
{
	struct mem_region *ebi = &info->regions[HW3D_EBI];
	size_t size = (size_t)pool_kb << 10;
	int ret;

	if (!size)
		return 0;
	if (size > ebi->size || size & ~PAGE_MASK)
		return dev_err_probe(dev, -EINVAL, "pool_kb %u: not page-aligned within EBI\n", pool_kb);
	info->pool = devm_gen_pool_create(dev, PAGE_SHIFT, -1, "hw3d-pool");
	if (IS_ERR(info->pool))
		return PTR_ERR(info->pool);
	gen_pool_set_algo(info->pool, gen_pool_best_fit, NULL);
	ret = gen_pool_add(info->pool, ebi->pbase, size, -1);
	if (ret)
		return ret;
	info->pool_size = size;
	if (pool_smi_kb) {
		struct mem_region *smi = &info->regions[HW3D_SMI];
		size_t ss = (size_t)pool_smi_kb << 10;

		if (ss > smi->size || ss & ~PAGE_MASK)
			return dev_err_probe(dev, -EINVAL, "pool_smi_kb %u: not page-aligned within SMI\n", pool_smi_kb);
		info->pool_smi = devm_gen_pool_create(dev, PAGE_SHIFT, -1, "hw3d-pool-smi");
		if (IS_ERR(info->pool_smi))
			return PTR_ERR(info->pool_smi);
		gen_pool_set_algo(info->pool_smi, gen_pool_best_fit, NULL);
		ret = gen_pool_add(info->pool_smi, smi->pbase, ss, -1);
		if (ret)
			return ret;
		info->pool_smi_size = ss;
		dev_info(dev, "gralloc pool: SMI %pa + %zu KiB (GPU %#lx)\n", &smi->pbase, ss >> 10,
			 0x100000 + info->regions[HW3D_EBI].size);
	}
	ret = device_create_file(dev, &dev_attr_pool);
	if (ret)
		return ret;
	dev_info(dev, "gralloc pool: EBI %pa + %zu KiB (GPU 0x100000), %s CPU mappings\n", &ebi->pbase,
		 size >> 10, pool_cached ? "cached" : "write-combined");
	return 0;
}

static int hw3d_probe(struct platform_device *pdev)
{
	static const char *const names[HW3D_NUM_REGIONS] = {
		[HW3D_EBI] = "ebi", [HW3D_SMI] = "smi", [HW3D_REGS] = "regs" };
	struct device *dev = &pdev->dev;
	struct hw3d_info *info;
	struct clk *clk;
	int i, ret;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;
	for (i = 0; i < HW3D_NUM_REGIONS; i++) {
		struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[i]);

		if (!r)
			return dev_err_probe(dev, -EINVAL, "no %s region\n", names[i]);
		info->regions[i].pbase = r->start;
		info->regions[i].size = resource_size(r);
		/* the memory regions lie outside the kernel's RAM; mapped once to clear them */
		info->regions[i].vbase = devm_ioremap(dev, r->start, resource_size(r));
		if (!info->regions[i].vbase)
			return dev_err_probe(dev, -ENOMEM, "cannot map %s\n", names[i]);
		dev_info(dev, "%s: %pa, %lu KiB\n", names[i], &r->start, info->regions[i].size >> 10);
	}
	info->grp = devm_clk_get(dev, "grp");
	if (IS_ERR(info->grp))
		return dev_err_probe(dev, PTR_ERR(info->grp), "grp clock\n");
	mutex_init(&info->clk_mutex);
	clk = devm_clk_get_enabled(dev, "imem");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "imem clock\n");

	spin_lock_init(&info->lock);
	init_waitqueue_head(&info->irq_wq);
	init_waitqueue_head(&info->revoke_wq);
	init_waitqueue_head(&info->revoke_done_wq);
	timer_setup(&info->revoke_timer, hw3d_revoke_timeout, 0);

	info->irq = platform_get_irq(pdev, 0);
	if (info->irq < 0)
		return info->irq;
	ret = devm_request_irq(dev, info->irq, hw3d_irq_handler, IRQF_NO_AUTOEN, "hw3d", info);
	if (ret)
		return dev_err_probe(dev, ret, "irq %d\n", info->irq);

	platform_set_drvdata(pdev, info);
	ret = hw3d_pool_init(dev, info);
	if (ret)
		return ret;

	hw3d_info = info;
	info->master = (struct miscdevice){ .minor = MISC_DYNAMIC_MINOR, .name = "msm_hw3dm",
					    .fops = &hw3d_fops, .mode = 0666 };
	info->client = (struct miscdevice){ .minor = MISC_DYNAMIC_MINOR, .name = "msm_hw3dc",
					    .fops = &hw3d_fops, .mode = 0666 };
	ret = misc_register(&info->master);
	if (ret)
		return ret;
	ret = misc_register(&info->client);
	if (ret) {
		misc_deregister(&info->master);
		return ret;
	}
	platform_set_drvdata(pdev, info);
	dev_info(dev, "irq %d, /dev/msm_hw3dm and /dev/msm_hw3dc\n", info->irq);
	return 0;
}

static void hw3d_remove(struct platform_device *pdev)
{
	struct hw3d_info *info = platform_get_drvdata(pdev);

	misc_deregister(&info->client);
	misc_deregister(&info->master);
	if (info->pool)
		device_remove_file(&pdev->dev, &dev_attr_pool);
	timer_delete_sync(&info->revoke_timer);
	hw3d_info = NULL;
}

static const struct of_device_id hw3d_of_match[] = {
	{ .compatible = "qcom,msm7x00-hw3d" },
	{ }
};
MODULE_DEVICE_TABLE(of, hw3d_of_match);

static struct platform_driver hw3d_driver = {
	.probe	= hw3d_probe,
	.remove	= hw3d_remove,
	.driver	= { .name = "msm_hw3d", .of_match_table = hw3d_of_match },
};
module_platform_driver(hw3d_driver);

MODULE_DESCRIPTION("MSM7x00 hw3d: userspace access to the Adreno 130 GPU");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
