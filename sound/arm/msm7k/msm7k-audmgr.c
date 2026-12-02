// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-audmgr.c - AUDMGR RPC client (prog 0x30000013 vers 0x00010002, AMSS 6355)
 *
 * From vendor 2.6.35 qdsp5_comp/audmgr.c. One endpoint + reader thread per stream (the modem
 * answers ENABLE_CLIENT with callbacks READY(handle) then CODEC_CONFIG(volume) on the same
 * endpoint; stock runs playback and capture sessions side by side with handles 1 and 2).
 * Changes: the vendor BUG()s when the ARM9 does not answer within 2 s / 15 s; here that is an
 * error return plus a counter (the card stops the stream). Endpoint is opened with
 * MSM_RPC_ENABLE_RECEIVE (not UNINTERRUPTIBLE: the reader idles for minutes) and only ever written + read by the thread (msm_rpc_call_reply would
 * clear ENABLE_RECEIVE and drop the callbacks).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include "msm7k.h"

#define AUDMGR_ENABLE_CLIENT		2
#define AUDMGR_DISABLE_CLIENT		3
#define AUDMGR_CB_FUNC_PTR		1

enum { ST_READY, ST_CODEC_CONFIG, ST_PENDING, ST_SUSPEND, ST_FAILURE, ST_VOLUME_CHANGE,
       ST_DISABLED, ST_ERROR };

struct rpc_audmgr_enable_client_args {
	u32 set_to_one, tx_sample_rate, rx_sample_rate, def_method, codec_type, snd_method,
	    cb_func, client_data;
};

struct rpc_audmgr_cb_func_ptr {
	u32 cb_id;
	u32 status;
	u32 set_to_one;
	u32 disc;
	u32 data;	/* vendor union u: handle (READY) / volume (CODEC_CONFIG) */
};

static void rpc_ack(struct msm_rpc_endpoint *ept, u32 xid)
{
	u32 rep[6];
	rep[0] = cpu_to_be32(xid);
	rep[1] = cpu_to_be32(1);
	rep[2] = cpu_to_be32(RPCMSG_REPLYSTAT_ACCEPTED);
	rep[3] = cpu_to_be32(RPC_ACCEPTSTAT_SUCCESS);
	rep[4] = 0;
	rep[5] = 0;
	msm_rpc_write(ept, rep, sizeof(rep));
}

static void process_callback(struct msm7k_audmgr *am, struct rpc_audmgr_cb_func_ptr *a, int len)
{
	if (len < 12)
		return;
	if (len == 12) {	/* vendor: a bare 3-word callback means "disabling" (image swap) */
		pr_info("msm7k-audmgr[%s]: short callback (DISABLING)\n", am->name);
		am->state = AUDMGR_STATE_DISABLING;
		wake_up(&am->wait);
		if (am->cb)
			am->cb(am->cb_data);
		return;
	}
	if (be32_to_cpu(a->set_to_one) != 1)
		return;
	switch (be32_to_cpu(a->status)) {
	case ST_READY:
		if (len < 20)
			break;
		am->handle = be32_to_cpu(a->data);
		pr_info("msm7k-audmgr[%s]: READY handle=0x%08x\n", am->name, am->handle);
		break;
	case ST_CODEC_CONFIG:
		if (len < 20)
			break;
		am->volume = be32_to_cpu(a->data);
		pr_info("msm7k-audmgr[%s]: CODEC_CONFIG volume=0x%08x\n", am->name, am->volume);
		am->state = AUDMGR_STATE_ENABLED;
		wake_up(&am->wait);
		if (am->cb)
			am->cb(am->cb_data);
		break;
	case ST_DISABLED:
		pr_info("msm7k-audmgr[%s]: DISABLED\n", am->name);
		am->state = AUDMGR_STATE_DISABLED;
		wake_up(&am->wait);
		if (am->cb)
			am->cb(am->cb_data);
		break;
	case ST_FAILURE:
	case ST_ERROR:
		am->errors++;
		pr_err("msm7k-audmgr[%s]: status %u (FAILURE/ERROR)\n", am->name, be32_to_cpu(a->status));
		break;
	default:
		pr_info("msm7k-audmgr[%s]: status %u\n", am->name, be32_to_cpu(a->status));
		break;
	}
}

static int audmgr_thread(void *data)
{
	struct msm7k_audmgr *am = data;
	struct rpc_request_hdr *hdr = NULL;
	int len;

	while (!kthread_should_stop()) {
		kfree(hdr);
		hdr = NULL;
		/* interruptible wait (S state), see msm7k-snd.c snd_thread (LTS A1 t3 hung-task panic) */
		len = msm_rpc_read(am->ept, (void **)&hdr, -1, -1);
		if (len == -ERESTARTSYS || len == -EINTR)
			continue;
		if (len < 0) {
			pr_err("msm7k-audmgr[%s]: rpc read failed (%d)\n", am->name, len);
			break;
		}
		if (len < 8)
			continue;
		if (be32_to_cpu(hdr->type) == 1) {	/* reply to ENABLE/DISABLE_CLIENT */
			struct rpc_reply_hdr *rep = (void *)hdr;
			if (len >= 12 && be32_to_cpu(rep->reply_stat) == RPCMSG_REPLYSTAT_ACCEPTED)
				MDBG("msm7k-audmgr[%s]: rpc_reply status %u\n", am->name,
				     be32_to_cpu(rep->data.acc_hdr.accept_stat));
			else
				pr_err("msm7k-audmgr[%s]: rpc_reply denied\n", am->name);
			continue;
		}
		if (len < (int)sizeof(*hdr))
			continue;
		if (be32_to_cpu(hdr->procedure) == AUDMGR_CB_FUNC_PTR)
			process_callback(am, (void *)(hdr + 1), len - sizeof(*hdr));
		else
			pr_err("msm7k-audmgr[%s]: unknown rpc proc %u\n", am->name, be32_to_cpu(hdr->procedure));
		rpc_ack(am->ept, be32_to_cpu(hdr->xid));
	}
	kfree(hdr);
	am->task = NULL;
	return 0;
}

int msm7k_audmgr_open(struct msm7k_audmgr *am, const char *name)
{
	if (am->state != AUDMGR_STATE_CLOSED)
		return 0;
	am->name = name;
	init_waitqueue_head(&am->wait);
	am->ept = msm_rpc_connect(MSM7K_AUDMGR_PROG, MSM7K_AUDMGR_VERS,
				  MSM_RPC_ENABLE_RECEIVE /* not UNINTERRUPTIBLE: see the reader thread */);
	if (IS_ERR(am->ept)) {
		int rc = PTR_ERR(am->ept);
		am->ept = NULL;
		pr_err("msm7k-audmgr[%s]: connect failed %d\n", name, rc);
		return rc;
	}
	am->task = kthread_run(audmgr_thread, am, "audmgr_%s", name);
	if (IS_ERR(am->task)) {
		int rc = PTR_ERR(am->task);
		am->task = NULL;
		msm_rpc_close(am->ept);
		am->ept = NULL;
		return rc;
	}
	am->handle = 0xffff;
	am->state = AUDMGR_STATE_DISABLED;
	return 0;
}

void msm7k_audmgr_close(struct msm7k_audmgr *am)
{
	/* Endpoints stay open for the life of the card (the vendor never closes them either:
	 * audmgr_close() returns -EBUSY). Nothing to do. */
}

int msm7k_audmgr_enable(struct msm7k_audmgr *am, struct msm7k_audmgr_config *cfg)
{
	struct {
		struct rpc_request_hdr hdr;
		struct rpc_audmgr_enable_client_args args;
	} msg;
	int rc;

	if (am->state == AUDMGR_STATE_ENABLED)
		return 0;
	if (am->state == AUDMGR_STATE_CLOSED)
		return -ENODEV;
	am->state = AUDMGR_STATE_ENABLING;
	msg.args.set_to_one = cpu_to_be32(1);
	msg.args.tx_sample_rate = cpu_to_be32(cfg->tx_rate);
	msg.args.rx_sample_rate = cpu_to_be32(cfg->rx_rate);
	msg.args.def_method = cpu_to_be32(cfg->def_method);
	msg.args.codec_type = cpu_to_be32(cfg->codec);
	msg.args.snd_method = cpu_to_be32(cfg->snd_method);
	msg.args.cb_func = cpu_to_be32(0x11111111);
	msg.args.client_data = cpu_to_be32(0x11223344);
	msm_rpc_setup_req(&msg.hdr, MSM7K_AUDMGR_PROG, MSM7K_AUDMGR_VERS, AUDMGR_ENABLE_CLIENT);
	rc = msm_rpc_write(am->ept, &msg, sizeof(msg));
	if (rc < 0) {
		am->state = AUDMGR_STATE_DISABLED;
		return rc;
	}
	if (!wait_event_timeout(am->wait, am->state != AUDMGR_STATE_ENABLING, 2 * HZ)) {
		am->errors++;
		pr_err("msm7k-audmgr[%s]: ARM9 did not answer ENABLE in 2 s (vendor: BUG)\n", am->name);
		/* leave ENABLING: a late CODEC_CONFIG moves it on; disable() handles both */
		return -ETIMEDOUT;
	}
	return am->state == AUDMGR_STATE_ENABLED ? 0 : -ENODEV;
}

int msm7k_audmgr_disable(struct msm7k_audmgr *am)
{
	struct {
		struct rpc_request_hdr hdr;
		u32 handle;
	} msg;
	int rc;

	if (am->handle == 0xffff)	/* never got READY: nothing to disable */
		return 0;
	if (am->state == AUDMGR_STATE_DISABLED || am->state == AUDMGR_STATE_CLOSED)
		return 0;
	msm_rpc_setup_req(&msg.hdr, MSM7K_AUDMGR_PROG, MSM7K_AUDMGR_VERS, AUDMGR_DISABLE_CLIENT);
	msg.handle = cpu_to_be32(am->handle);
	am->state = AUDMGR_STATE_DISABLING;
	rc = msm_rpc_write(am->ept, &msg, sizeof(msg));
	if (rc < 0)
		return rc;
	if (!wait_event_timeout(am->wait, am->state != AUDMGR_STATE_DISABLING, 15 * HZ)) {
		am->errors++;
		pr_err("msm7k-audmgr[%s]: ARM9 did not answer DISABLE in 15 s (vendor: BUG)\n", am->name);
		am->state = AUDMGR_STATE_DISABLED;
		return -ETIMEDOUT;
	}
	return am->state == AUDMGR_STATE_DISABLED ? 0 : -ENODEV;
}
