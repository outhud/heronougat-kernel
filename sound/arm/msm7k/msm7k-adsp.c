// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-adsp.c - MSM7x00A ADSP RTOS transport (audio modules), AMSS 6355
 *
 * From the vendor 2.6.35 arch/arm/mach-msm/qdsp5_comp/adsp.c + adsp_info.c (Qualcomm/Google/HTC),
 * which is what the stock Hero kernels run (module ids, RPC order and messages are identical to
 * the stock 2.6.29 dmesg, docs/m12-evidence/12-0).
 *
 * How the ADSP is reached:
 *  - Control: ONCRPC. apps -> modem "ADSP RTOS ATOM" (0x3000000a) REGISTER_APP / ENABLE / DISABLE
 *    / GET_INIT_INFO per module; modem -> apps "MTOA" (0x3000000b, our server) answers with module
 *    state events (READY, DISABLED, ...) and, once, the INIT_INFO tables (queue offsets per DSP
 *    image, task -> module map, list of valid modules).  The tables travel inside that RPC call;
 *    they are not read from SMEM.
 *  - Data: the AD5 window (phys 0xAC000000): write/read control words at +0x400034/+0x400038, a
 *    doorbell at +0xC00200, command/message queues inside DSP RAM (16-bit below +0x400000).
 *  - Messages from the DSP raise INT_ADSP_A9_A11 (rising edge).
 *
 * Changes against the vendor code (all deliberate, see port-3.4/m12/4001 header):
 *  - only the four audio modules (no VFE/JPEG/video verify/patch code, no pmem fixups);
 *  - AD5 is ioremapped here (reg of the DT sound node) and accessed with readw/writew;
 *  - INIT_INFO is bounds-checked against the received RPC length and the table sizes;
 *  - read_event_32 copied twice the length (len /= 2); fixed;
 *  - ops->event is not called on a module without ops (vendor NULL dereference);
 *  - writes are refused until a module has reported READY (vendor indexed image -1);
 *  - no wakelocks (no suspend on this kernel yet).
 *  - camera (hero-art stage 15): VFETASK (holds vfe_clk while open, as the vendor did) and QCAMTASK, for
 *    the in-kernel camera driver only (no /dev/adsp, so no verify/patch code).

 *  - video (hero-art VIDEO-DEC.md / VIDEO-ENC.md): VIDEOTASK and VIDEOENCTASK, for HTC's OMX components through
 *    /dev/adsp (drivers/misc/hero-camera/hero_adspdev*.c, which has the verify code).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/sched.h>
#include <linux/device.h>
#include <linux/clk.h>
#include "msm7k.h"

/* ---------------- RTOS protocol (vendor adsp.h) ---------------- */
#define RPC_ADSP_RTOS_APP_TO_MODEM_PROC	2
#define RPC_ADSP_RTOS_MODEM_TO_APP_PROC	2
#define RPC_ADSP_RTOS_MTOA_NULL_PROC	0

enum { RPC_ADSP_RTOS_PROC_NONE, RPC_ADSP_RTOS_PROC_MODEM, RPC_ADSP_RTOS_PROC_APPS };
enum {
	RPC_ADSP_RTOS_CMD_REGISTER_APP, RPC_ADSP_RTOS_CMD_ENABLE, RPC_ADSP_RTOS_CMD_DISABLE,
	RPC_ADSP_RTOS_CMD_KERNEL_COMMAND, RPC_ADSP_RTOS_CMD_16_COMMAND, RPC_ADSP_RTOS_CMD_32_COMMAND,
	RPC_ADSP_RTOS_CMD_DISABLE_EVENT_RSP, RPC_ADSP_RTOS_CMD_REMOTE_EVENT, RPC_ADSP_RTOS_CMD_SET_STATE,
	RPC_ADSP_RTOS_CMD_REMOTE_INIT_INFO_EVENT, RPC_ADSP_RTOS_CMD_GET_INIT_INFO,
};
enum {
	RPC_ADSP_RTOS_MOD_READY, RPC_ADSP_RTOS_MOD_DISABLE, RPC_ADSP_RTOS_SERVICE_RESET,
	RPC_ADSP_RTOS_CMD_FAIL, RPC_ADSP_RTOS_CMD_SUCCESS, RPC_ADSP_RTOS_INIT_INFO,
	RPC_ADSP_RTOS_DISABLE_FAIL,
};

struct rpc_adsp_rtos_app_to_modem_args_t {
	struct rpc_request_hdr hdr;
	u32 gotit;
	u32 cmd;
	u32 proc_id;
	u32 module;
};

#define IMG_MAX		8
#define ENTRIES_MAX	64

struct queue_to_offset_type { u32 queue; u32 offset; };

/* wire layout (big endian, fixed-size XDR arrays) */
struct adsp_mtoa_init_info_wire {
	u32 image_count;
	u32 num_queue_offsets;
	struct queue_to_offset_type queue_offsets_tbl[IMG_MAX][ENTRIES_MAX];
	u32 num_task_module_entries;
	u32 task_to_module_tbl[IMG_MAX][ENTRIES_MAX];
	u32 module_table_size;
	u32 module_entries[ENTRIES_MAX];
};

struct adsp_mtoa_type { u32 module; u32 image; u32 apps_okts; };

struct rpc_adsp_rtos_modem_to_app_args_t {
	struct rpc_request_hdr hdr;
	u32 gotit;
	u32 event;
	u32 proc_id;
	u32 desc_field;
	union {
		struct adsp_mtoa_init_info_wire init;
		struct adsp_mtoa_type pkt;
	} u;
};

/* host copy of the tables */
struct adsp_init_info {
	u32 image_count;
	u32 num_queue_offsets;
	u32 task_to_module[IMG_MAX][ENTRIES_MAX];
	u32 module_table_size;
	u32 module_entries[ENTRIES_MAX];
	u32 queue_offsets[IMG_MAX][ENTRIES_MAX];
};

/* control word bits */
#define WR_MUTEX_M		0x80000000U
#define WR_MUTEX_NAVAIL_V	0x80000000U
#define WR_CMD_M		0x70000000U
#define WR_CMD_WRITE_DONE_V	0x10000000U
#define WR_STATUS_M		0x0E000000U
#define WR_DSP_ADDR_M		0x00FFFFFFU
#define WR_READY_M		0xF0000000U
#define WR_READY_V		0x70000000U
#define RD_FLAG_M		0x80000000U
#define RD_FLAG_UP_CONT_V	0x80000000U
#define RD_READY_M		0xE0000000U
#define RD_READY_V		0xA0000000U
#define RD_CONT_V		0xC0000000U
#define RD_CMD_TYPE_M		0x03000000U
#define RD_CMD_TASK_TO_H_V	0x00000000U
#define RD_DSP_ADDR_M		0x00FFFFFFU
#define RD_MSG_ID_M		0x000000FFU
#define RD_TASK_ID_M		0x0000FF00U
#define QDSP_RAMC_OFFSET	0x400000

#define AD5_SEND_IRQ	0x00c00200
#define AD5_READ_CTRL	0x00400038
#define AD5_WRITE_CTRL	0x00400034
#define MAX_TASK_ID	30

enum { ST_DISABLED, ST_ENABLING, ST_ENABLED, ST_DISABLING };

struct msm7k_adsp_module {
	struct mutex lock;
	const char *name;
	u32 id;
	struct msm_rpc_endpoint *rpc_client;
	struct msm7k_adsp_ops *ops;
	void *data;
	wait_queue_head_t state_wait;
	int state;
	int open_count;
	unsigned num_commands, num_events, num_enables;
	const char *clk_name;		/* held while the module is open (vendor adsp_info) */
	unsigned long clk_rate;		/* set before enabling the clock (vendor adsp_info), 0 = leave */
	bool rpc_events;		/* also pass RTOS state events to ops->event (id ~0, vendor) */
	struct clk *clk;
};

static struct msm7k_adsp_module modules[] = {
	{ .name = "AUDPLAY0TASK",	.id = QDSP_MODULE_AUDPLAY0TASK },
	{ .name = "AUDPPTASK",		.id = QDSP_MODULE_AUDPPTASK },
	{ .name = "AUDRECTASK",		.id = QDSP_MODULE_AUDRECTASK },
	{ .name = "AUDPREPROCTASK",	.id = QDSP_MODULE_AUDPREPROCTASK },
	{ .name = "VFETASK",		.id = QDSP_MODULE_VFETASK, .clk_name = "vfe_clk", .rpc_events = true },
	{ .name = "QCAMTASK",		.id = QDSP_MODULE_QCAMTASK, .rpc_events = true },
	{ .name = "JPEGTASK",		.id = QDSP_MODULE_JPEGTASK, .clk_name = "vdc_clk", .clk_rate = 96000000,
	  .rpc_events = true },
	{ .name = "LPMTASK",		.id = QDSP_MODULE_LPMTASK, .rpc_events = true },
	/* video decoder and encoder (hero-art VIDEO-DEC.md / VIDEO-ENC.md; /dev/adsp nodes in hero_adspdev): vdc_clk at
	 * 96 MHz as in the vendor adsp_info.c */
	{ .name = "VIDEOTASK",		.id = QDSP_MODULE_VIDEOTASK, .clk_name = "vdc_clk", .clk_rate = 96000000,
	  .rpc_events = true },
	{ .name = "VIDEOENCTASK",	.id = QDSP_MODULE_VIDEOENCTASK, .clk_name = "vdc_clk", .clk_rate = 96000000,
	  .rpc_events = true },
};

static struct {
	void __iomem *base;
	unsigned long base_phys, size;
	void __iomem *send_irq, *read_ctrl, *write_ctrl;
	int irq;
	int irq_enabled;
	struct adsp_init_info *ii;
	int init_info_ok;
	wait_queue_head_t init_wait;
	struct msm_rpc_endpoint *server;	/* MTOA */
	struct task_struct *thread;
	u32 current_image;
	/* stats */
	unsigned events, backlog_max, irq_count, write_timeouts, write_retries, bogus, rpc_events;
} adsp = { .current_image = ~0u };

static DEFINE_MUTEX(adsp_open_lock);
static int adsp_open_count;
static DEFINE_SPINLOCK(adsp_cmd_lock);
static DEFINE_SPINLOCK(adsp_write_lock);

static struct msm7k_adsp_module *module_by_id(u32 id)
{
	int i;
	for (i = 0; i < ARRAY_SIZE(modules); i++)
		if (modules[i].id == id)
			return &modules[i];
	return NULL;
}

static int module_valid(u32 id)
{
	u32 i;
	for (i = 0; i < adsp.ii->module_table_size; i++)
		if (adsp.ii->module_entries[i] == id)
			return 1;
	return 0;
}

static int rtos_app_to_modem(struct msm_rpc_endpoint *ept, u32 cmd, u32 module)
{
	struct rpc_adsp_rtos_app_to_modem_args_t req;
	struct rpc_reply_hdr rsp;
	int rc;

	req.gotit = cpu_to_be32(1);
	req.cmd = cpu_to_be32(cmd);
	req.proc_id = cpu_to_be32(RPC_ADSP_RTOS_PROC_APPS);
	req.module = cpu_to_be32(module);
	rc = msm_rpc_call_reply(ept, RPC_ADSP_RTOS_APP_TO_MODEM_PROC, &req, sizeof(req),
				&rsp, sizeof(rsp), 5 * HZ);
	if (rc < 0) {
		pr_err("msm7k-adsp: RTOS cmd %u module %08x: rpc error %d\n", cmd, module, rc);
		return rc;
	}
	if (be32_to_cpu(rsp.reply_stat) != RPCMSG_REPLYSTAT_ACCEPTED ||
	    be32_to_cpu(rsp.data.acc_hdr.accept_stat) != RPC_ACCEPTSTAT_SUCCESS) {
		pr_err("msm7k-adsp: RTOS cmd %u module %08x: rejected\n", cmd, module);
		return -EINVAL;
	}
	return 0;
}

static struct msm_rpc_endpoint *atom_connect(void)
{
	return msm_rpc_connect(MSM7K_ADSP_ATOM_PROG, MSM7K_ADSP_ATOM_VERS,
			       MSM_RPC_UNINTERRUPTIBLE | MSM_RPC_ENABLE_RECEIVE);
}

static int get_init_info(void)
{
	struct msm_rpc_endpoint *ept;
	int rc;

	ept = atom_connect();
	if (IS_ERR(ept)) {
		pr_err("msm7k-adsp: GET_INIT_INFO: connect failed %ld\n", PTR_ERR(ept));
		return PTR_ERR(ept);
	}
	rc = rtos_app_to_modem(ept, RPC_ADSP_RTOS_CMD_GET_INIT_INFO, 0);
	if (!rc && !wait_event_timeout(adsp.init_wait, adsp.init_info_ok, 5 * HZ)) {
		pr_err("msm7k-adsp: INIT_INFO event did not arrive in 5 s\n");
		rc = -ETIMEDOUT;
	}
	msm_rpc_close(ept);
	return rc;
}

int msm7k_adsp_get(const char *name, struct msm7k_adsp_module **out,
		   struct msm7k_adsp_ops *ops, void *data)
{
	struct msm7k_adsp_module *m = NULL;
	int i, rc;

	for (i = 0; i < ARRAY_SIZE(modules); i++)
		if (!strcmp(modules[i].name, name))
			m = &modules[i];
	if (!m)
		return -ENODEV;
	if (!adsp.server)
		return -ENODEV;

	mutex_lock(&adsp_open_lock);
	if (!adsp.init_info_ok) {
		rc = get_init_info();
		if (rc) {
			mutex_unlock(&adsp_open_lock);
			return rc;
		}
	}
	mutex_unlock(&adsp_open_lock);

	mutex_lock(&m->lock);
	pr_info("msm7k-adsp: opening module %s\n", m->name);
	if (m->ops) {
		rc = -EBUSY;
		goto out;
	}
	if (!module_valid(m->id)) {
		pr_err("msm7k-adsp: module %s (%08x) not in the AMSS module table\n", m->name, m->id);
		rc = -ENXIO;
		goto out;
	}
	m->rpc_client = atom_connect();
	if (IS_ERR(m->rpc_client)) {
		rc = PTR_ERR(m->rpc_client);
		m->rpc_client = NULL;
		goto out;
	}
	rc = rtos_app_to_modem(m->rpc_client, RPC_ADSP_RTOS_CMD_REGISTER_APP, m->id);
	if (rc) {
		msm_rpc_close(m->rpc_client);
		m->rpc_client = NULL;
		goto out;
	}
	if (m->clk_name) {
		m->clk = clk_get(NULL, m->clk_name);
		if (IS_ERR(m->clk)) {
			pr_err("msm7k-adsp: %s: clock %s: %ld\n", m->name, m->clk_name, PTR_ERR(m->clk));
			m->clk = NULL;
		}
		if (m->clk && m->clk_rate && clk_set_rate(m->clk, m->clk_rate))
			pr_warn("msm7k-adsp: %s: %s at %lu Hz refused\n", m->name, m->clk_name, m->clk_rate);
		if (m->clk && clk_prepare_enable(m->clk)) {
			clk_put(m->clk);
			m->clk = NULL;
		}
	}
	spin_lock_irq(&adsp_cmd_lock);
	m->ops = ops;
	m->data = data;
	spin_unlock_irq(&adsp_cmd_lock);
	m->open_count++;
	*out = m;
	mutex_lock(&adsp_open_lock);
	if (adsp_open_count++ == 0 && !adsp.irq_enabled) {
		enable_irq(adsp.irq);
		adsp.irq_enabled = 1;
	}
	mutex_unlock(&adsp_open_lock);
	pr_info("msm7k-adsp: module %s has been registered\n", m->name);
out:
	mutex_unlock(&m->lock);
	return rc;
}
EXPORT_SYMBOL_GPL(msm7k_adsp_get);

static int disable_locked(struct msm7k_adsp_module *m)
{
	int rc = 0;
	if (m->state == ST_ENABLING || m->state == ST_ENABLED) {
		rc = rtos_app_to_modem(m->rpc_client, RPC_ADSP_RTOS_CMD_DISABLE, m->id);
		m->state = ST_DISABLED;
	}
	return rc;
}

void msm7k_adsp_put(struct msm7k_adsp_module *m)
{
	unsigned long flags;

	mutex_lock(&m->lock);
	if (!m->ops) {
		mutex_unlock(&m->lock);
		return;
	}
	pr_info("msm7k-adsp: closing module %s\n", m->name);
	if (m->state != ST_DISABLED)
		disable_locked(m);
	spin_lock_irqsave(&adsp_cmd_lock, flags);
	m->ops = NULL;
	m->data = NULL;
	spin_unlock_irqrestore(&adsp_cmd_lock, flags);
	msm_rpc_close(m->rpc_client);
	m->rpc_client = NULL;
	m->open_count--;
	if (m->clk) {
		clk_disable_unprepare(m->clk);
		clk_put(m->clk);
		m->clk = NULL;
	}
	mutex_lock(&adsp_open_lock);
	if (--adsp_open_count == 0 && adsp.irq_enabled) {
		disable_irq(adsp.irq);
		adsp.irq_enabled = 0;
		pr_info("msm7k-adsp: disable interrupt\n");
	}
	mutex_unlock(&adsp_open_lock);
	mutex_unlock(&m->lock);
}
EXPORT_SYMBOL_GPL(msm7k_adsp_put);

int msm7k_adsp_enable(struct msm7k_adsp_module *m)
{
	int rc = 0;

	pr_info("msm7k-adsp: enable '%s' state %d id %08x\n", m->name, m->state, m->id);
	mutex_lock(&m->lock);
	if (m->state == ST_DISABLED) {
		rc = rtos_app_to_modem(m->rpc_client, RPC_ADSP_RTOS_CMD_ENABLE, m->id);
		if (!rc) {
			m->state = ST_ENABLING;
			mutex_unlock(&m->lock);
			wait_event_timeout(m->state_wait, m->state != ST_ENABLING, 5 * HZ);
			mutex_lock(&m->lock);
			if (m->state == ST_ENABLED) {
				m->num_enables++;
			} else {
				pr_err("msm7k-adsp: module '%s' enable timed out\n", m->name);
				rc = -ETIMEDOUT;
			}
		}
	} else if (m->state == ST_DISABLING) {
		rc = -EBUSY;
	}
	mutex_unlock(&m->lock);
	return rc;
}
EXPORT_SYMBOL_GPL(msm7k_adsp_enable);

int msm7k_adsp_disable(struct msm7k_adsp_module *m)
{
	int rc;
	pr_info("msm7k-adsp: disable '%s'\n", m->name);
	mutex_lock(&m->lock);
	rc = disable_locked(m);
	mutex_unlock(&m->lock);
	return rc;
}
EXPORT_SYMBOL_GPL(msm7k_adsp_disable);

/* vendor ADSP_IOCTL_SET_CLKRATE: the module's clock (JPEGTASK: vdc_clk) */
int msm7k_adsp_set_clkrate(struct msm7k_adsp_module *m, unsigned long rate)
{
	if (!m->clk)
		return -EINVAL;
	return clk_set_rate(m->clk, rate);
}
EXPORT_SYMBOL_GPL(msm7k_adsp_set_clkrate);

/* ---------------- command path (any context) ---------------- */
static int __adsp_write(struct msm7k_adsp_module *m, unsigned queue, void *cmd, size_t len)
{
	u32 ctrl, q_addr, dsp_addr;
	unsigned long flags;
	int cnt = 0, rc = 0;

	spin_lock_irqsave(&adsp_write_lock, flags);
	if (m->state != ST_ENABLED) {
		rc = -ENODEV;
		goto out;
	}
	if (queue >= QDSP_MAX_NUM_QUEUES || adsp.current_image >= IMG_MAX || !module_valid(m->id)) {
		rc = -ENXIO;
		goto out;
	}
	q_addr = adsp.ii->queue_offsets[adsp.current_image][queue] & WR_DSP_ADDR_M;

	/* wait (<= 100 us) until the DSP takes a command */
	while (((ctrl = readl(adsp.write_ctrl)) & WR_READY_M) != WR_READY_V) {
		if (cnt++ > 10) {
			adsp.write_timeouts++;
			pr_err("msm7k-adsp: timeout waiting for DSP write ready\n");
			rc = -EIO;
			goto out;
		}
		udelay(10);
	}
	ctrl = (ctrl & ~(WR_MUTEX_M | WR_CMD_M | WR_DSP_ADDR_M)) | WR_MUTEX_NAVAIL_V | q_addr;
	writel(ctrl, adsp.write_ctrl);
	writel(1, adsp.send_irq);

	/* the DSP releases the mutex bit within ~5 ms (no interrupt) */
	cnt = 0;
	while ((readl(adsp.write_ctrl) & WR_MUTEX_M) == WR_MUTEX_NAVAIL_V) {
		if (cnt++ > 5) {
			adsp.write_timeouts++;
			pr_err("msm7k-adsp: timeout waiting for adsp ack\n");
			rc = -EIO;
			goto out;
		}
		mdelay(1);
	}
	ctrl = readl(adsp.write_ctrl);
	if (ctrl & WR_STATUS_M) {
		rc = -EAGAIN;	/* no free buffer: retry */
		goto out;
	}
	dsp_addr = ctrl & WR_DSP_ADDR_M;
	if (dsp_addr + len > adsp.size) {
		adsp.bogus++;
		rc = -EIO;
		goto out;
	}
	if (dsp_addr < QDSP_RAMC_OFFSET) {
		u16 *src = cmd;
		void __iomem *dst = adsp.base + dsp_addr;
		size_t n = len / 2;
		while (n--) {
			__raw_writew(*src++, dst);
			dst += 2;
		}
	} else {
		u32 *src = cmd;
		void __iomem *dst = adsp.base + dsp_addr;
		size_t n = len / 4;
		while (n--) {
			__raw_writel(*src++, dst);
			dst += 4;
		}
	}
	wmb();
	ctrl = (ctrl & ~(WR_MUTEX_M | WR_CMD_M | WR_DSP_ADDR_M)) |
		WR_MUTEX_NAVAIL_V | WR_CMD_WRITE_DONE_V | q_addr;
	writel(ctrl, adsp.write_ctrl);
	writel(1, adsp.send_irq);
	m->num_commands++;
out:
	spin_unlock_irqrestore(&adsp_write_lock, flags);
	return rc;
}

int msm7k_adsp_write(struct msm7k_adsp_module *m, unsigned queue, void *cmd, size_t len)
{
	int rc, retries = 0;
	do {
		rc = __adsp_write(m, queue, cmd, len);
		if (rc == -EAGAIN)
			udelay(10);
	} while (rc == -EAGAIN && retries++ < 300);
	if (retries)
		adsp.write_retries += retries;
	if (rc)
		MDBG("msm7k-adsp: write %s q%u len %zu: %d (retries %d)\n", m->name, queue, len, rc, retries);
	return rc;
}
EXPORT_SYMBOL_GPL(msm7k_adsp_write);

/* ---------------- message path (hard IRQ) ---------------- */
static void __iomem *ev_addr;
static size_t ev_size;	/* in units of the access width */

static void read_event_16(void *buf, size_t len)
{
	u16 *dst = buf;
	void __iomem *src = ev_addr;
	len /= 2;
	if (len > ev_size)
		len = ev_size;
	while (len--) {
		*dst++ = __raw_readw(src);
		src += 2;
	}
}

static void read_event_32(void *buf, size_t len)
{
	u32 *dst = buf;
	void __iomem *src = ev_addr;
	len /= 4;	/* vendor: len /= 2 (copied twice the message) */
	if (len > ev_size)
		len = ev_size;
	while (len--) {
		*dst++ = __raw_readl(src);
		src += 4;
	}
}

static void dispatch_dsp_msg(u32 dsp_off)
{
	struct msm7k_adsp_module *m;
	unsigned task, msg_id, msg_len;
	void (*func)(void *, size_t);
	void __iomem *p = adsp.base + dsp_off;

	if (dsp_off >= QDSP_RAMC_OFFSET) {
		u32 tmp = __raw_readl(p);
		task = (tmp & RD_TASK_ID_M) >> 8;
		msg_id = tmp & RD_MSG_ID_M;
		ev_size = tmp >> 16;
		ev_addr = p + 4;
		msg_len = ev_size * 4;
		func = read_event_32;
	} else {
		u16 tmp = __raw_readw(p);
		task = (tmp & RD_TASK_ID_M) >> 8;
		msg_id = tmp & RD_MSG_ID_M;
		ev_size = __raw_readw(p + 2);
		ev_addr = p + 4;
		msg_len = ev_size * 2;
		func = read_event_16;
	}
	if (task > MAX_TASK_ID || adsp.current_image >= IMG_MAX) {
		adsp.bogus++;
		return;
	}
	m = module_by_id(adsp.ii->task_to_module[adsp.current_image][task]);
	if (!m) {
		adsp.bogus++;
		return;
	}
	m->num_events++;
	if (m->ops)
		m->ops->event(m->data, msg_id, msg_len, func);
}

static int adsp_get_event(void)
{
	u32 ctrl, ready, type;
	int cnt, rc = 0;
	unsigned long flags;

	spin_lock_irqsave(&adsp_cmd_lock, flags);
	for (cnt = 0; cnt < 10; cnt++) {
		ctrl = readl(adsp.read_ctrl);
		if ((ctrl & RD_FLAG_M) == RD_FLAG_UP_CONT_V)
			goto ready;
		udelay(10);
	}
	rc = -EBUSY;
	goto done;
ready:
	ready = ctrl & RD_READY_M;
	if (ready != RD_READY_V && ready != RD_CONT_V) {
		rc = -EAGAIN;
		goto done;
	}
	type = ctrl & RD_CMD_TYPE_M;
	if (type != RD_CMD_TASK_TO_H_V) {
		adsp.bogus++;
		rc = -EIO;
		goto done;
	}
	if ((ctrl & RD_DSP_ADDR_M) + 4 <= adsp.size)
		dispatch_dsp_msg(ctrl & RD_DSP_ADDR_M);
	else
		adsp.bogus++;
	ctrl = readl(adsp.read_ctrl) & ~RD_READY_M;
	writel(ctrl, adsp.read_ctrl);
	writel(1, adsp.send_irq);
done:
	spin_unlock_irqrestore(&adsp_cmd_lock, flags);
	return rc;
}

static irqreturn_t adsp_irq_handler(int irq, void *data)
{
	int cnt;
	adsp.irq_count++;
	for (cnt = 0; cnt < 15; cnt++)
		if (adsp_get_event() < 0)
			break;
	if (cnt > adsp.backlog_max)
		adsp.backlog_max = cnt;
	adsp.events += cnt;
	return IRQ_HANDLED;
}

/* ---------------- MTOA server (RPC thread) ---------------- */
static void send_void_reply(u32 xid, u32 accept)
{
	struct rpc_reply_hdr r;
	r.xid = cpu_to_be32(xid);
	r.type = cpu_to_be32(1);
	r.reply_stat = cpu_to_be32(RPCMSG_REPLYSTAT_ACCEPTED);
	r.data.acc_hdr.accept_stat = cpu_to_be32(accept);
	r.data.acc_hdr.verf_flavor = 0;
	r.data.acc_hdr.verf_length = 0;
	if (msm_rpc_write(adsp.server, &r, sizeof(r)) < 0)
		pr_err("msm7k-adsp: could not write RPC reply\n");
}

#define M7_OFFSETOFEND(T, m) (offsetof(T, m) + sizeof(((T *)0)->m))
#define IIW_END(field) (offsetof(struct rpc_adsp_rtos_modem_to_app_args_t, u.init) + \
			M7_OFFSETOFEND(struct adsp_mtoa_init_info_wire, field))

static int parse_init_info(struct rpc_adsp_rtos_modem_to_app_args_t *a, int len)
{
	struct adsp_mtoa_init_info_wire *w = &a->u.init;
	struct adsp_init_info *ii = adsp.ii;
	struct queue_to_offset_type *q;
	u32 img, e, nq, nt, per, nm;

	if (len < IIW_END(module_entries) - sizeof(w->module_entries)) {
		pr_err("msm7k-adsp: INIT_INFO too short (%d)\n", len);
		return -EINVAL;
	}
	img = be32_to_cpu(w->image_count);
	nq = be32_to_cpu(w->num_queue_offsets);
	nt = be32_to_cpu(w->num_task_module_entries);
	nm = be32_to_cpu(w->module_table_size);
	if (!img || img > IMG_MAX || nq > ENTRIES_MAX || img * nq > IMG_MAX * ENTRIES_MAX ||
	    nt / img > ENTRIES_MAX || nm > ENTRIES_MAX ||
	    len < (int)(IIW_END(module_entries) - sizeof(w->module_entries) + nm * 4)) {
		pr_err("msm7k-adsp: INIT_INFO bad sizes img %u nq %u nt %u nm %u len %d\n",
		       img, nq, nt, nm, len);
		return -EINVAL;
	}
	memset(ii, 0, sizeof(*ii));
	ii->image_count = img;
	ii->num_queue_offsets = nq;
	q = &w->queue_offsets_tbl[0][0];	/* packed: image after image */
	for (e = 0; e < img * nq; e++, q++) {
		u32 queue = be32_to_cpu(q->queue);
		if (queue < ENTRIES_MAX)
			ii->queue_offsets[e / nq][queue] = be32_to_cpu(q->offset);
	}
	per = nt / img;
	for (e = 0; e < img * per; e++)
		ii->task_to_module[e / per][e % per] = be32_to_cpu((&w->task_to_module_tbl[0][0])[e]);
	ii->module_table_size = nm;
	for (e = 0; e < nm; e++)
		ii->module_entries[e] = be32_to_cpu(w->module_entries[e]);

	pr_info("msm7k-adsp: INIT_INFO images %u queues/img %u tasks %u modules %u\n", img, nq, nt, nm);
	for (e = 0; e < img; e++)
		pr_info("msm7k-adsp:  img %u: AudPP q1/q2/q3 %06x %06x %06x AudRec %06x PreProc %06x\n", e,
			ii->queue_offsets[e][QDSP_uPAudPPCmd1Queue], ii->queue_offsets[e][QDSP_uPAudPPCmd2Queue],
			ii->queue_offsets[e][QDSP_uPAudPPCmd3Queue], ii->queue_offsets[e][QDSP_uPAudRecCmdQueue],
			ii->queue_offsets[e][QDSP_uPAudPreProcCmdQueue]);
	for (e = 0; e < nm; e += 8)
		pr_info("msm7k-adsp:  modules[%02u] %08x %08x %08x %08x %08x %08x %08x %08x\n", e,
			ii->module_entries[e], ii->module_entries[e + 1], ii->module_entries[e + 2],
			ii->module_entries[e + 3], ii->module_entries[e + 4], ii->module_entries[e + 5],
			ii->module_entries[e + 6], ii->module_entries[e + 7]);
	return 0;
}

/* vendor read_event for RTOS events: event, module, image (the RPC thread is the only writer) */
static u32 rpc_evt[3];

static void read_rpc_event(void *buf, size_t len)
{
	memcpy(buf, rpc_evt, min(len, sizeof(rpc_evt)));
}

static void handle_mtoa(struct rpc_request_hdr *req, int len)
{
	struct rpc_adsp_rtos_modem_to_app_args_t *a = (void *)req;
	struct msm7k_adsp_module *m;
	u32 event, proc_id, desc, module, image;

	if (len < (int)offsetof(struct rpc_adsp_rtos_modem_to_app_args_t, u)) {
		send_void_reply(req->xid, RPC_ACCEPTSTAT_GARBAGE_ARGS);
		return;
	}
	event = be32_to_cpu(a->event);
	proc_id = be32_to_cpu(a->proc_id);
	desc = be32_to_cpu(a->desc_field);
	adsp.rpc_events++;

	if (desc == RPC_ADSP_RTOS_INIT_INFO) {
		int ok = parse_init_info(a, len) == 0;
		send_void_reply(req->xid, ok ? RPC_ACCEPTSTAT_SUCCESS : RPC_ACCEPTSTAT_GARBAGE_ARGS);
		if (ok) {
			adsp.init_info_ok = 1;
			wake_up(&adsp.init_wait);
		}
		return;
	}
	if (len < (int)(offsetof(struct rpc_adsp_rtos_modem_to_app_args_t, u) + sizeof(a->u.pkt))) {
		send_void_reply(req->xid, RPC_ACCEPTSTAT_GARBAGE_ARGS);
		return;
	}
	module = be32_to_cpu(a->u.pkt.module);
	image = be32_to_cpu(a->u.pkt.image);
	pr_info("msm7k-adsp: rpc event=%u proc_id=%u module=%08x image=%u\n", event, proc_id, module, image);
	m = module_by_id(module);
	if (!m) {
		pr_err("msm7k-adsp: event for unsupported module %08x\n", module);
		send_void_reply(req->xid, RPC_ACCEPTSTAT_GARBAGE_ARGS);
		return;
	}
	mutex_lock(&m->lock);
	switch (event) {
	case RPC_ADSP_RTOS_MOD_READY:
		pr_info("msm7k-adsp: module %s: READY\n", m->name);
		m->state = ST_ENABLED;
		if (image < IMG_MAX)
			adsp.current_image = image;
		wake_up(&m->state_wait);
		break;
	case RPC_ADSP_RTOS_MOD_DISABLE:
	case RPC_ADSP_RTOS_SERVICE_RESET:
		pr_info("msm7k-adsp: module %s: %s\n", m->name,
			event == RPC_ADSP_RTOS_MOD_DISABLE ? "DISABLED" : "SERVICE_RESET");
		m->state = ST_DISABLED;
		wake_up(&m->state_wait);
		break;
	case RPC_ADSP_RTOS_CMD_SUCCESS:
	case RPC_ADSP_RTOS_CMD_FAIL:
	case RPC_ADSP_RTOS_DISABLE_FAIL:
		pr_info("msm7k-adsp: module %s: event %u\n", m->name, event);
		break;
	default:
		pr_info("msm7k-adsp: unknown event %u\n", event);
		send_void_reply(req->xid, RPC_ACCEPTSTAT_GARBAGE_ARGS);
		mutex_unlock(&m->lock);
		return;
	}
	send_void_reply(req->xid, RPC_ACCEPTSTAT_SUCCESS);
	if (m->ops && m->ops->modem_event)
		m->ops->modem_event(m->data, image);
	/* the camera's VFE glue (msm_vfe7x.c) queues these for liboemcamera's config thread, as the vendor
	 * adsp.c did for every module (EVENT_MSG_ID ~0, EVENT_LEN 12); audio modules keep the old behaviour */
	if (m->ops && m->rpc_events) {
		rpc_evt[0] = event;
		rpc_evt[1] = module;
		rpc_evt[2] = image;
		m->ops->event(m->data, ~0u, sizeof(rpc_evt), read_rpc_event);
	}
	mutex_unlock(&m->lock);
}

static int adsp_rpc_thread(void *unused)
{
	void *buf;
	struct rpc_request_hdr *req;
	int rc;

	for (;;) {
		rc = msm_rpc_read(adsp.server, &buf, -1, -1);
		if (rc < 0) {
			pr_err("msm7k-adsp: rpc read failed %d; server thread exits\n", rc);
			break;
		}
		req = buf;
		if (rc < (int)sizeof(*req))
			goto bad;
		req->type = be32_to_cpu(req->type);
		req->xid = be32_to_cpu(req->xid);
		req->rpc_vers = be32_to_cpu(req->rpc_vers);
		req->prog = be32_to_cpu(req->prog);
		req->vers = be32_to_cpu(req->vers);
		req->procedure = be32_to_cpu(req->procedure);
		if (req->type != 0 || req->rpc_vers != 2 || req->prog != MSM7K_ADSP_MTOA_PROG)
			goto bad;
		/* the modem may use any 1.x minor of the MTOA program; the vendor compared exactly */
		if ((req->vers & 0xffff0000) != (MSM7K_ADSP_MTOA_VERS & 0xffff0000))
			goto bad;
		if (req->procedure == RPC_ADSP_RTOS_MTOA_NULL_PROC)
			send_void_reply(req->xid, RPC_ACCEPTSTAT_SUCCESS);
		else if (req->procedure == RPC_ADSP_RTOS_MODEM_TO_APP_PROC)
			handle_mtoa(req, rc);
		else
			send_void_reply(req->xid, RPC_ACCEPTSTAT_PROC_UNAVAIL);
		kfree(buf);
		continue;
bad:
		adsp.bogus++;
		pr_err("msm7k-adsp: bogus rpc from modem (len %d)\n", rc);
		kfree(buf);
	}
	return 0;
}

int msm7k_adsp_stats(char *b, size_t n)
{
	int i, o;
	o = scnprintf(b, n, "init_info %d image %d irqs %u events %u backlog_max %u rpc_events %u "
		      "write_timeouts %u write_retries %u bogus %u\n", adsp.init_info_ok,
		      (int)adsp.current_image, adsp.irq_count, adsp.events, adsp.backlog_max,
		      adsp.rpc_events, adsp.write_timeouts, adsp.write_retries, adsp.bogus);
	for (i = 0; i < ARRAY_SIZE(modules); i++)
		o += scnprintf(b + o, n - o, "%-15s state %d open %d enables %u cmds %u events %u\n",
			       modules[i].name, modules[i].state, modules[i].open_count,
			       modules[i].num_enables, modules[i].num_commands, modules[i].num_events);
	return o;
}

int msm7k_adsp_init(struct device *dev, const struct msm7k_audio_platform_data *pd)
{
	int i, rc;

	for (i = 0; i < ARRAY_SIZE(modules); i++) {
		mutex_init(&modules[i].lock);
		init_waitqueue_head(&modules[i].state_wait);
	}
	init_waitqueue_head(&adsp.init_wait);
	adsp.ii = kzalloc(sizeof(*adsp.ii), GFP_KERNEL);
	if (!adsp.ii)
		return -ENOMEM;
	adsp.base_phys = pd->ad5_phys;
	adsp.size = pd->ad5_size;
	adsp.base = ioremap(pd->ad5_phys, pd->ad5_size);
	if (!adsp.base) {
		rc = -ENOMEM;
		goto fail_map;
	}
	adsp.send_irq = adsp.base + AD5_SEND_IRQ;
	adsp.read_ctrl = adsp.base + AD5_READ_CTRL;
	adsp.write_ctrl = adsp.base + AD5_WRITE_CTRL;
	adsp.irq = pd->irq;
	rc = request_irq(adsp.irq, adsp_irq_handler, IRQF_TRIGGER_RISING, "adsp", NULL);
	if (rc)
		goto fail_irq;
	disable_irq(adsp.irq);

	adsp.server = msm_rpc_open();
	if (IS_ERR(adsp.server)) {
		rc = PTR_ERR(adsp.server);
		goto fail_open;
	}
	rc = msm_rpc_register_server(adsp.server, MSM7K_ADSP_MTOA_PROG, MSM7K_ADSP_MTOA_VERS);
	if (rc) {
		pr_err("msm7k-adsp: could not register MTOA server: %d\n", rc);
		goto fail_reg;
	}
	adsp.thread = kthread_run(adsp_rpc_thread, NULL, "kadspd");
	if (IS_ERR(adsp.thread)) {
		rc = PTR_ERR(adsp.thread);
		goto fail_reg;	/* server stays registered: the router has no clean unregister path here */
	}
	pr_info("msm7k-adsp: AD5 %08lx+%lx at %p, irq %d, MTOA server %08x:%08x up\n",
		adsp.base_phys, adsp.size, adsp.base, adsp.irq, MSM7K_ADSP_MTOA_PROG, MSM7K_ADSP_MTOA_VERS);
	return 0;
fail_reg:
	msm_rpc_close(adsp.server);
fail_open:
	adsp.server = NULL;
	enable_irq(adsp.irq);
	free_irq(adsp.irq, NULL);
fail_irq:
	iounmap(adsp.base);
fail_map:
	kfree(adsp.ii);
	return rc;
}
