// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/misc/hero-camera/hero_adspdev.c - /dev/adsp/JPEGTASK, LPMTASK, VIDEOTASK, VIDEOENCTASK (hero-art stage 15;
 * the video nodes for the stock video decoders/encoder, VIDEO-DEC.md / VIDEO-ENC.md)
 *
 * HTC's liboemcamera.so encodes JPEGs on the ADSP's JPEG task ("q5" engine) through the vendor userspace ADSP
 * interface (vendor arch/arm/mach-msm/qdsp5_comp/adsp_driver.c, <linux/msm_adsp.h>): open the module's node,
 * register pmem buffers, ENABLE, WRITE_COMMAND (the kernel rewrites the buffer addresses in the commands from the
 * process's virtual addresses to physical ones, after checking they lie in a registered buffer), GET_EVENT (the
 * reverse for the "output produced" messages). Without it the blob falls back to its software encoder, which is
 * ARMv7 NEON (SIGILL on the ARM1136, s15-c3g).
 *
 * This is a compact re-implementation for the modules HTC's blobs use, on top of the 7.3 ADSP transport
 * (sound/arm/msm7k/msm7k-adsp.c): same ioctl ABI, the vendor's per-module verify (JPEG, LPM; video decoder and
 * encoder in hero_adspdev_vdec.c / hero_adspdev_venc.c) and patch (JPEG) rules (adsp_jpeg_verify_cmd.c,
 * adsp_lpm_verify_cmd.c, adsp_jpeg_patch_event.c, adsp_video_verify_cmd.c, adsp_videoenc_verify_cmd.c), pmem regions
 * per open file (a module can be open only once: msm7k_adsp_get refuses a second client).
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/list.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/hero_adsp.h>
#include "hero_adspdev.h"
#include "hero_pmem.h"
#include "qdsp5jpegcmdi.h"
#include "qdsp5jpegmsg.h"
#include "qdsp5lpmcmdi.h"

/* <linux/msm_adsp.h> (vendor), 32-bit userspace ABI */
#define ADSP_IOCTL_MAGIC 'q'
struct adsp_command_t {
	uint16_t queue;
	uint32_t len;
	uint8_t *data;
};
struct adsp_event_t {
	uint16_t type;
	uint32_t timeout_ms;
	uint16_t msg_id;
	uint16_t flags;
	uint32_t len;
	uint8_t *data;
};
struct adsp_pmem_info {
	int fd;
	void *vaddr;
};
#define ADSP_IOCTL_ENABLE		_IOR(ADSP_IOCTL_MAGIC, 1, unsigned)
#define ADSP_IOCTL_DISABLE		_IOR(ADSP_IOCTL_MAGIC, 2, unsigned)
#define ADSP_IOCTL_DISABLE_ACK		_IOR(ADSP_IOCTL_MAGIC, 3, unsigned)
#define ADSP_IOCTL_WRITE_COMMAND	_IOR(ADSP_IOCTL_MAGIC, 4, struct adsp_command_t *)
#define ADSP_IOCTL_GET_EVENT		_IOWR(ADSP_IOCTL_MAGIC, 5, struct adsp_event_data_t *)
#define ADSP_IOCTL_SET_CLKRATE		_IOR(ADSP_IOCTL_MAGIC, 6, unsigned)
#define ADSP_IOCTL_DISABLE_EVENT_RSP	_IOR(ADSP_IOCTL_MAGIC, 10, unsigned)
#define ADSP_IOCTL_REGISTER_PMEM	_IOW(ADSP_IOCTL_MAGIC, 13, unsigned)
#define ADSP_IOCTL_UNREGISTER_PMEM	_IOW(ADSP_IOCTL_MAGIC, 14, unsigned)
#define ADSP_IOCTL_ABORT_EVENT_READ	_IOW(ADSP_IOCTL_MAGIC, 15, unsigned)

#define QDSP_lpmCommandQueue		0
#define QDSP_uPJpegActionCmdQueue	22
#define QDSP_uPJpegCfgCmdQueue		23
#define EVENT_MSG_ID			(~0u)

static int verify_jpeg(struct adspdev *a, unsigned queue, void *data, size_t size);
static int verify_lpm(struct adspdev *a, unsigned queue, void *data, size_t size);
static void patch_event_jpeg(struct adspdev *a, struct adsp_ev *e);
static const struct adspdev_node jpeg_node = { .name = "JPEGTASK", .verify = verify_jpeg, .patch_event = patch_event_jpeg };
static const struct adspdev_node lpm_node = { .name = "LPMTASK", .verify = verify_lpm };

/* minor numbers; the nodes are created in this order */
static const struct adspdev_node *const nodes[] = { &jpeg_node, &lpm_node, &hero_adspdev_vdec_node, &hero_adspdev_venc_node };
#define NDEV ARRAY_SIZE(nodes)

static struct adspdev devs[NDEV];
static struct class *adsp_class;
static dev_t adsp_devno;

/* ---------------- pmem regions (vendor adsp_pmem_*) ---------------- */
int hero_adspdev_fixup(struct adspdev *a, void *field, unsigned long len)
{
	uint32_t *p = field, v = *p;
	struct pmem_region *r, *hit = NULL;
	int n = 0;

	list_for_each_entry(r, &a->regions, list)
		if (v >= r->vaddr && v < r->vaddr + r->len && v + len <= r->vaddr + r->len) {
			n++;
			if (!hit)
				hit = r;
		}
	if (!hit) {
		a->fixups_failed++;
		pr_err("adsp %s: not patching, vaddr 0x%08x len %lu not in a registered buffer\n", a->name, v, len);
		return -1;
	}
	if (n > 1)
		pr_warn("adsp %s: vaddr 0x%08x in %d buffers\n", a->name, v, n);
	*p = hit->paddr + (v - hit->vaddr);
	return 0;
}

/* the 16-bit high/low address pairs of the video commands (vendor pmem_fixup_high_low + adsp_pmem_fixup_kvaddr) */
int hero_adspdev_fixup_hilo(struct adspdev *a, uint16_t *high, uint16_t *low, unsigned long len, void **kvaddr)
{
	uint32_t v = (uint32_t)*high << 16 | *low;
	struct pmem_region *r;

	list_for_each_entry(r, &a->regions, list)
		if (v >= r->vaddr && v < r->vaddr + r->len && v + len <= r->vaddr + r->len) {
			uint32_t p = r->paddr + (v - r->vaddr);

			*high = p >> 16;
			*low = p & 0xffff;
			if (kvaddr)
				*kvaddr = r->kvaddr + (v - r->vaddr);
			return 0;
		}
	a->fixups_failed++;
	pr_err("adsp %s: not patching, vaddr 0x%08x len %lu not in a registered buffer\n", a->name, v, len);
	return -1;
}

int hero_adspdev_paddr_fixup(struct adspdev *a, void *field)
{
	uint32_t *p = field, v = *p;
	struct pmem_region *r;

	list_for_each_entry(r, &a->regions, list)
		if (v >= r->paddr && v < r->paddr + r->len) {
			*p = r->vaddr + (v - r->paddr);
			return 0;
		}
	pr_err("adsp %s: not patching event, paddr 0x%08x unknown\n", a->name, v);
	return -1;
}

static int region_add(struct adspdev *a, struct adsp_pmem_info *info)
{
	struct pmem_region *r, *e;
	unsigned long paddr, len;
	struct file *f;
	void *kvaddr;

	if (hero_pmem_get_file(info->fd, &paddr, &kvaddr, &len, &f))
		return -EINVAL;
	list_for_each_entry(e, &a->regions, list)
		if ((unsigned long)info->vaddr < e->vaddr + e->len && e->vaddr < (unsigned long)info->vaddr + len) {
			pr_err("adsp %s: region %p+%lu overlaps a registered one\n", a->name, info->vaddr, len);
			hero_pmem_put_file(f);
			return -EINVAL;
		}
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r) {
		hero_pmem_put_file(f);
		return -ENOMEM;
	}
	r->vaddr = (unsigned long)info->vaddr;
	r->paddr = paddr;
	r->kvaddr = kvaddr;
	r->len = len;
	r->file = f;
	list_add_tail(&r->list, &a->regions);
	pr_debug("adsp %s: pmem vaddr 0x%lx paddr 0x%lx len %lu\n", a->name, r->vaddr, r->paddr, r->len);
	return 0;
}

static void regions_free(struct adspdev *a)
{
	struct pmem_region *r, *t;

	list_for_each_entry_safe(r, t, &a->regions, list) {
		list_del(&r->list);
		hero_pmem_put_file(r->file);
		kfree(r);
	}
}

/* ---------------- verify (vendor adsp_jpeg_verify_cmd.c, adsp_lpm_verify_cmd.c) ---------------- */
static int verify_jpeg_enc_cfg(struct adspdev *a, jpeg_cmd_enc_cfg *cmd, size_t size)
{
	uint32_t fmt, lw, lh, luma, chroma;
	int i, frags;

	if (size != sizeof(*cmd))
		return -1;
	fmt = cmd->process_cfg & JPEG_CMD_ENC_PROCESS_CFG_IP_DATA_FORMAT_M;
	lw = (cmd->ip_size_cfg & JPEG_CMD_IP_SIZE_CFG_LUMA_WIDTH_M) >> 16;
	lh = cmd->frag_cfg & JPEG_CMD_FRAG_SIZE_LUMA_HEIGHT_M;
	luma = lw * lh;
	chroma = fmt == JPEG_CMD_ENC_PROCESS_CFG_IP_DATA_FORMAT_H2V2 ? luma / 2 : luma;
	frags = (cmd->process_cfg >> 10) & 0xf;
	frags = frags == 1 ? frags : frags * 2;
	if (frags > 16)
		return -1;
	for (i = 0; i < frags; i += 2)
		if (hero_adspdev_fixup(a, &cmd->frag_cfg_part[i], luma) || hero_adspdev_fixup(a, &cmd->frag_cfg_part[i + 1], chroma))
			return -1;
	if (hero_adspdev_fixup(a, &cmd->op_buf_0_cfg_part1, cmd->op_buf_0_cfg_part2) ||
	    hero_adspdev_fixup(a, &cmd->op_buf_1_cfg_part1, cmd->op_buf_1_cfg_part2))
		return -1;
	return 0;
}

static int verify_jpeg_dec_cfg(struct adspdev *a, jpeg_cmd_dec_cfg *cmd, size_t size)
{
	uint32_t div;

	if (size != sizeof(*cmd))
		return -1;
	if (hero_adspdev_fixup(a, &cmd->ip_stream_buf_cfg_part1, cmd->ip_stream_buf_cfg_part2) ||
	    hero_adspdev_fixup(a, &cmd->op_stream_buf_0_cfg_part1, cmd->op_stream_buf_0_cfg_part2) ||
	    hero_adspdev_fixup(a, &cmd->op_stream_buf_1_cfg_part1, cmd->op_stream_buf_1_cfg_part2))
		return -1;
	a->dec_fmt = cmd->op_data_format & JPEG_CMD_DEC_OP_DATA_FORMAT_M;
	div = a->dec_fmt == JPEG_CMD_DEC_OP_DATA_FORMAT_H2V2 ? 2 : 1;
	if (hero_adspdev_fixup(a, &cmd->op_stream_buf_0_cfg_part3, cmd->op_stream_buf_0_cfg_part2 / div) ||
	    hero_adspdev_fixup(a, &cmd->op_stream_buf_1_cfg_part3, cmd->op_stream_buf_1_cfg_part2 / div))
		return -1;
	return 0;
}

static int verify_jpeg(struct adspdev *a, unsigned queue, void *data, size_t size)
{
	uint32_t id = *(uint32_t *)data;

	if (queue == QDSP_uPJpegCfgCmdQueue) {
		if (id == JPEG_CMD_ENC_CFG)
			return verify_jpeg_enc_cfg(a, data, size);
		if (id == JPEG_CMD_DEC_CFG)
			return verify_jpeg_dec_cfg(a, data, size);
		return id > 1 ? -1 : 0;
	}
	if (queue == QDSP_uPJpegActionCmdQueue) {
		switch (id) {
		case JPEG_CMD_ENC_OP_CONSUMED: {
			jpeg_cmd_enc_op_consumed *c = data;

			if (size != sizeof(*c))
				return -1;
			return hero_adspdev_fixup(a, &c->op_buf_addr, c->op_buf_size);
		}
		case JPEG_CMD_DEC_OP_CONSUMED: {
			jpeg_cmd_dec_op_consumed *c = data;
			uint32_t div = a->dec_fmt == JPEG_CMD_DEC_OP_DATA_FORMAT_H2V2 ? 2 : 1;

			if (size != sizeof(*c))
				return -1;
			return hero_adspdev_fixup(a, &c->luma_op_buf_addr, c->luma_op_buf_size) ||
			       hero_adspdev_fixup(a, &c->chroma_op_buf_addr, c->luma_op_buf_size / div) ? -1 : 0;
		}
		case JPEG_CMD_DEC_IP: {
			jpeg_cmd_dec_ip *c = data;

			if (size != sizeof(*c))
				return -1;
			return hero_adspdev_fixup(a, &c->ip_buf_addr, c->ip_buf_size);
		}
		default:
			return id > 7 ? -1 : 0;
		}
	}
	return -1;
}

static int verify_lpm(struct adspdev *a, unsigned queue, void *data, size_t size)
{
	lpm_cmd_start *c = data;
	uint32_t m = 0x0fff, col, in, out;

	if (queue != QDSP_lpmCommandQueue)
		return -1;
	if (c->cmd_id == LPM_CMD_START) {
		if (size != sizeof(*c))
			return -1;
		col = c->ip_data_cfg_part1 & m;
		in = c->ip_data_cfg_part2 & m;
		out = c->op_data_cfg_part1 & m;
		if ((c->ip_data_cfg_part4 && hero_adspdev_fixup(a, &c->ip_data_cfg_part4, col * in)) ||
		    (c->op_data_cfg_part3 && hero_adspdev_fixup(a, &c->op_data_cfg_part3, col * out)))
			return -1;
		return 0;
	}
	return c->cmd_id > 1 ? -1 : 0;
}

static void patch_event_jpeg(struct adspdev *a, struct adsp_ev *e)
{
	if (e->msg_id == JPEG_MSG_ENC_OP_PRODUCED) {
		jpeg_msg_enc_op_produced *m = (void *)e->data.msg16;

		hero_adspdev_paddr_fixup(a, &m->op_buf_addr);
	} else if (e->msg_id == JPEG_MSG_DEC_OP_PRODUCED) {
		jpeg_msg_dec_op_produced *m = (void *)e->data.msg16;

		hero_adspdev_paddr_fixup(a, &m->luma_op_buf_addr);
		hero_adspdev_paddr_fixup(a, &m->chroma_op_buf_addr);
	}
}

/* ---------------- events (any context: DSP messages in hard IRQ, RTOS events from the RPC thread) ---------------- */
static void on_event(void *data, unsigned id, size_t len, void (*getevent)(void *ptr, size_t len))
{
	struct adspdev *a = data;
	struct adsp_ev *e;
	unsigned long flags;

	if (len > ADSP_EVENT_MAX_SIZE) {
		pr_err("adsp %s: event too large (%zu bytes)\n", a->name, len);
		return;
	}
	e = kzalloc(sizeof(*e), GFP_ATOMIC);
	if (!e)
		return;
	e->msg_id = id;
	e->size = len;
	if (id != EVENT_MSG_ID) {
		e->type = 0;
		e->is16 = 0;
		getevent(e->data.msg16, len);
	} else {
		e->type = 1;
		e->is16 = 1;
		getevent(e->data.msg32, len);
	}
	spin_lock_irqsave(&a->evlock, flags);
	list_add_tail(&e->list, &a->events);
	a->evs++;
	spin_unlock_irqrestore(&a->evlock, flags);
	wake_up(&a->evwait);
}

static struct msm7k_adsp_ops adsp_ops = { .event = on_event };

static int events_pending(struct adspdev *a)
{
	unsigned long flags;
	int yes;

	spin_lock_irqsave(&a->evlock, flags);
	yes = !list_empty(&a->events);
	spin_unlock_irqrestore(&a->evlock, flags);
	return yes || a->abort;
}

static long get_event(struct adspdev *a, void __user *arg)
{
	struct adsp_event_t evt;
	struct adsp_ev *e = NULL;
	unsigned long flags;
	long rc;
	int timeout;

	if (copy_from_user(&evt, arg, sizeof(evt)))
		return -EFAULT;
	timeout = (int)evt.timeout_ms;
	if (timeout > 0) {
		rc = wait_event_interruptible_timeout(a->evwait, events_pending(a), msecs_to_jiffies(timeout));
		if (rc == 0)
			return -ETIMEDOUT;
	} else {
		rc = wait_event_interruptible(a->evwait, events_pending(a));
	}
	if (rc < 0)
		return rc;
	if (a->abort)
		return -ENODEV;
	spin_lock_irqsave(&a->evlock, flags);
	if (!list_empty(&a->events)) {
		e = list_first_entry(&a->events, struct adsp_ev, list);
		list_del(&e->list);
	}
	spin_unlock_irqrestore(&a->evlock, flags);
	if (!e)
		return -EAGAIN;
	if (e->type == 0) {
		if (a->node->patch_event) {
			mutex_lock(&a->lock);
			a->node->patch_event(a, e);
			mutex_unlock(&a->lock);
		}
	}
	rc = 0;
	if (evt.len < e->size) {
		rc = -ETOOSMALL;
		goto out;
	}
	if (copy_to_user(evt.data, e->type ? (void *)e->data.msg32 : (void *)e->data.msg16, e->size)) {
		rc = -EFAULT;
		goto out;
	}
	evt.type = e->type;
	evt.msg_id = e->msg_id;
	evt.flags = e->is16;
	evt.len = e->size;
	if (copy_to_user(arg, &evt, sizeof(evt)))
		rc = -EFAULT;
out:
	kfree(e);
	return rc;
}

static long write_cmd(struct adspdev *a, void __user *arg)
{
	struct adsp_command_t cmd;
	u8 buf[256] = { 0 }, *data = buf;
	long rc;

	if (copy_from_user(&cmd, arg, sizeof(cmd)))
		return -EFAULT;
	/* the video tasks' 16-bit commands can be a single halfword (VIDENC_CMD_ACTIVE/IDLE/STATUS_QUERY); the copy is
	 * zero-padded to 4 bytes, so checks that read a 32-bit id never see stale bytes */
	if (cmd.len > 4096 || cmd.len < 2)
		return -EINVAL;
	if (cmd.len > sizeof(buf)) {
		data = kzalloc(cmd.len, GFP_KERNEL);
		if (!data)
			return -ENOMEM;
	}
	if (copy_from_user(data, (void __user *)cmd.data, cmd.len)) {
		rc = -EFAULT;
		goto out;
	}
	mutex_lock(&a->lock);
	rc = a->node->verify(a, cmd.queue, data, cmd.len);
	if (rc) {
		pr_err("adsp %s: command (queue %u, id %u, %u bytes) refused\n", a->name, cmd.queue,
		       *(uint32_t *)data, cmd.len);
		rc = -EINVAL;
	} else {
		rc = msm7k_adsp_write(a->module, cmd.queue, data, cmd.len);
		a->cmds++;
	}
	mutex_unlock(&a->lock);
out:
	if (data != buf)
		kfree(data);
	return rc;
}

static long adsp_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct adspdev *a = f->private_data;

	switch (cmd) {
	case ADSP_IOCTL_ENABLE:
		return msm7k_adsp_enable(a->module);
	case ADSP_IOCTL_DISABLE:
		return msm7k_adsp_disable(a->module);
	case ADSP_IOCTL_DISABLE_EVENT_RSP:
	case ADSP_IOCTL_DISABLE_ACK:
		return 0;
	case ADSP_IOCTL_WRITE_COMMAND:
		return write_cmd(a, (void __user *)arg);
	case ADSP_IOCTL_GET_EVENT:
		return get_event(a, (void __user *)arg);
	case ADSP_IOCTL_SET_CLKRATE: {
		unsigned long rate;

		if (copy_from_user(&rate, (void __user *)arg, sizeof(rate)))
			return -EFAULT;
		return msm7k_adsp_set_clkrate(a->module, rate);
	}
	case ADSP_IOCTL_REGISTER_PMEM: {
		struct adsp_pmem_info info;
		long rc;

		if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
			return -EFAULT;
		mutex_lock(&a->lock);
		rc = region_add(a, &info);
		mutex_unlock(&a->lock);
		return rc;
	}
	case ADSP_IOCTL_UNREGISTER_PMEM:
		mutex_lock(&a->lock);
		regions_free(a);
		mutex_unlock(&a->lock);
		return 0;
	case ADSP_IOCTL_ABORT_EVENT_READ:
		a->abort = 1;
		wake_up(&a->evwait);
		return 0;
	}
	return -EINVAL;
}

static int adsp_open(struct inode *inode, struct file *f)
{
	unsigned int n = iminor(inode);
	struct adspdev *a;
	int rc;

	if (n >= NDEV)
		return -ENODEV;
	a = &devs[n];
	rc = msm7k_adsp_get(a->name, &a->module, &adsp_ops, a);
	if (rc)
		return rc;
	a->abort = 0;
	a->cmds = a->evs = a->fixups_failed = 0;
	f->private_data = a;
	pr_info("adsp %s: opened\n", a->name);
	return nonseekable_open(inode, f);
}

static int adsp_release(struct inode *inode, struct file *f)
{
	struct adspdev *a = f->private_data;
	struct adsp_ev *e, *t;
	unsigned long flags;

	msm7k_adsp_put(a->module);
	a->module = NULL;
	mutex_lock(&a->lock);
	regions_free(a);
	mutex_unlock(&a->lock);
	spin_lock_irqsave(&a->evlock, flags);
	list_for_each_entry_safe(e, t, &a->events, list) {
		list_del(&e->list);
		kfree(e);
	}
	spin_unlock_irqrestore(&a->evlock, flags);
	pr_info("adsp %s: closed (%u commands, %u events, %u address fixups refused)\n", a->name, a->cmds, a->evs,
		a->fixups_failed);
	return 0;
}

static const struct file_operations adsp_fops = {
	.owner = THIS_MODULE,
	.open = adsp_open,
	.release = adsp_release,
	.unlocked_ioctl = adsp_ioctl,
};

static int __init hero_adspdev_init(void)
{
	int i, rc;

	adsp_class = class_create("adsp");
	if (IS_ERR(adsp_class))
		return PTR_ERR(adsp_class);
	rc = alloc_chrdev_region(&adsp_devno, 0, NDEV, "adsp");
	if (rc) {
		class_destroy(adsp_class);
		return rc;
	}
	for (i = 0; i < NDEV; i++) {
		struct adspdev *a = &devs[i];

		a->node = nodes[i];
		a->name = nodes[i]->name;
		a->which = i;
		mutex_init(&a->lock);
		INIT_LIST_HEAD(&a->regions);
		INIT_LIST_HEAD(&a->events);
		spin_lock_init(&a->evlock);
		init_waitqueue_head(&a->evwait);
		cdev_init(&a->cdev, &adsp_fops);
		a->cdev.owner = THIS_MODULE;
		rc = cdev_add(&a->cdev, MKDEV(MAJOR(adsp_devno), i), 1);
		if (rc)
			continue;
		a->device = device_create(adsp_class, NULL, MKDEV(MAJOR(adsp_devno), i), NULL, "%s", a->name);
	}
	pr_info("hero_adspdev: /dev/adsp/JPEGTASK, LPMTASK, VIDEOTASK, VIDEOENCTASK\n");
	return 0;
}
late_initcall(hero_adspdev_init);

MODULE_DESCRIPTION("HTC Hero userspace ADSP nodes: the camera's JPEG and LPM tasks, the video decoder and encoder");
MODULE_LICENSE("GPL");
