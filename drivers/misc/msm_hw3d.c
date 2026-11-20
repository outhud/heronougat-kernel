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
	pr_info("hw3d: pid %d got the gpu\n", current->group_leader->pid);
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
		}
		spin_unlock_irqrestore(&info->lock, flags);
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
	/* a new owner never sees the previous owner's data */
	if (region != HW3D_REGS)
		memset_io(info->regions[region].vbase, 0, info->regions[region].size);
	vma->vm_ops = &hw3d_vm_ops;
	data->vmas[region] = vma;
out:
	mutex_unlock(&data->mutex);
	return ret;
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
	clk = devm_clk_get_enabled(dev, "grp");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "grp clock\n");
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
