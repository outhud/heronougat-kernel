// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-snd.c - SND RPC client (prog 0x30000002 vers 0x00010001, AMSS 6355)
 *
 * From vendor 2.6.35 qdsp5_comp/snd.c (the /dev/msm_snd ioctls SND_SET_DEVICE/SND_SET_VOLUME).
 * The modem owns the analog path on the 7201A: codec, speaker amplifier and mic bias are switched
 * by SND_SET_DEVICE; there is no apps-side amp GPIO on the Hero (12-0). Device ids are AMSS ids
 * from the board's endpoint table (stock `snd` tool: HANDSET 0, SPEAKER 1, HEADSET 2, BT 3, ...).
 * Changes: calls wait (5 s, bounded) for the modem's reply and return its status (the vendor
 * wrote and forgot); the modem's SND callbacks (SND_CB_FUNC_PTR) are acked as before. The
 * VOC_PCM callbacks (in-call PCM injection, vocpcm.c) are not supported and are acked.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include "msm7k.h"

#define SND_CB_FUNC_PTR_TYPE_PROC	1
#define SND_SET_DEVICE_PROC		2
#define SND_SET_VOLUME_PROC		3

struct rpc_snd_set_device_args { u32 device, ear_mute, mic_mute, cb_func, client_data; };
struct rpc_snd_set_volume_args { u32 device, method, volume, cb_func, client_data; };

static struct {
	struct msm_rpc_endpoint *ept;
	struct task_struct *task;
	struct mutex lock;	/* one call in flight */
	wait_queue_head_t wait;
	u32 xid;		/* xid of the call in flight, 0 = none */
	int status;		/* its accept_stat, or -1 while waiting */
	unsigned errors, calls, callbacks;
} snd;

static void rpc_ack(u32 xid)
{
	u32 rep[6] = { cpu_to_be32(xid), cpu_to_be32(1), cpu_to_be32(RPCMSG_REPLYSTAT_ACCEPTED),
		       cpu_to_be32(RPC_ACCEPTSTAT_SUCCESS), 0, 0 };
	msm_rpc_write(snd.ept, rep, sizeof(rep));
}

static int snd_thread(void *unused)
{
	struct rpc_request_hdr *hdr = NULL;
	int len;

	while (!kthread_should_stop()) {
		kfree(hdr);
		hdr = NULL;
		/* Interruptible wait (S state): this thread idles here for as long as no route/volume
		 * change happens; with MSM_RPC_UNINTERRUPTIBLE it sat in D state and the hung-task
		 * detector panicked the boot after 61 s idle (LTS A1 t3). Kthreads get no signals. */
		len = msm_rpc_read(snd.ept, (void **)&hdr, -1, -1);
		if (len == -ERESTARTSYS || len == -EINTR)
			continue;
		if (len < 0) {
			pr_err("msm7k-snd: rpc read failed (%d)\n", len);
			break;
		}
		if (len < 8)
			continue;
		if (be32_to_cpu(hdr->type) == 1) {
			struct rpc_reply_hdr *rep = (void *)hdr;
			int st = -EIO;
			if (len >= 16 && be32_to_cpu(rep->reply_stat) == RPCMSG_REPLYSTAT_ACCEPTED)
				st = be32_to_cpu(rep->data.acc_hdr.accept_stat);
			if (snd.xid && be32_to_cpu(rep->xid) == snd.xid) {
				snd.status = st;
				wake_up(&snd.wait);
			}
			continue;
		}
		if (len < (int)sizeof(*hdr))
			continue;
		snd.callbacks++;
		if (be32_to_cpu(hdr->procedure) != SND_CB_FUNC_PTR_TYPE_PROC)
			pr_info("msm7k-snd: callback proc %u acked\n", be32_to_cpu(hdr->procedure));
		rpc_ack(be32_to_cpu(hdr->xid));
	}
	kfree(hdr);
	snd.task = NULL;
	return 0;
}

static int snd_call(void *msg, int len, u32 proc)
{
	struct rpc_request_hdr *hdr = msg;
	int rc;

	if (!snd.ept)
		return -ENODEV;
	mutex_lock(&snd.lock);
	msm_rpc_setup_req(hdr, MSM7K_SND_PROG, MSM7K_SND_VERS, proc);
	snd.xid = be32_to_cpu(hdr->xid);
	snd.status = -1;
	snd.calls++;
	rc = msm_rpc_write(snd.ept, msg, len);
	if (rc >= 0) {
		if (!wait_event_timeout(snd.wait, snd.status != -1, 5 * HZ)) {
			rc = -ETIMEDOUT;
		} else {
			rc = snd.status ? -EIO : 0;
		}
	}
	snd.xid = 0;
	if (rc)
		snd.errors++;
	mutex_unlock(&snd.lock);
	return rc;
}

int msm7k_snd_set_device(u32 device, u32 ear_mute, u32 mic_mute)
{
	struct { struct rpc_request_hdr hdr; struct rpc_snd_set_device_args args; } m;
	int rc;

	m.args.device = cpu_to_be32(device);
	m.args.ear_mute = cpu_to_be32(ear_mute);
	m.args.mic_mute = cpu_to_be32(mic_mute);
	m.args.cb_func = cpu_to_be32(0x11111111);
	m.args.client_data = cpu_to_be32(0x11223344);
	rc = snd_call(&m, sizeof(m), SND_SET_DEVICE_PROC);
	pr_info("msm7k-snd: set_device %u ear_mute %u mic_mute %u: %d\n", device, ear_mute, mic_mute, rc);
	return rc;
}

int msm7k_snd_set_volume(u32 device, u32 method, u32 volume)
{
	struct { struct rpc_request_hdr hdr; struct rpc_snd_set_volume_args args; } m;
	int rc;

	m.args.device = cpu_to_be32(device);
	m.args.method = cpu_to_be32(method);
	m.args.volume = cpu_to_be32(volume);
	m.args.cb_func = cpu_to_be32(0x11111111);
	m.args.client_data = cpu_to_be32(0x11223344);
	rc = snd_call(&m, sizeof(m), SND_SET_VOLUME_PROC);
	pr_info("msm7k-snd: set_volume dev %u method %u vol %u: %d\n", device, method, volume, rc);
	return rc;
}

unsigned msm7k_snd_errors(void)
{
	return snd.errors;
}

int msm7k_snd_init(void)
{
	mutex_init(&snd.lock);
	init_waitqueue_head(&snd.wait);
	snd.ept = msm_rpc_connect(MSM7K_SND_PROG, MSM7K_SND_VERS,
				  MSM_RPC_ENABLE_RECEIVE /* not UNINTERRUPTIBLE: see the reader thread */);
	if (IS_ERR(snd.ept)) {
		int rc = PTR_ERR(snd.ept);
		snd.ept = NULL;
		pr_err("msm7k-snd: connect failed %d\n", rc);
		return rc;
	}
	snd.task = kthread_run(snd_thread, NULL, "snd_rpc");
	if (IS_ERR(snd.task)) {
		int rc = PTR_ERR(snd.task);
		snd.task = NULL;
		msm_rpc_close(snd.ept);
		snd.ept = NULL;
		return rc;
	}
	return 0;
}

void msm7k_snd_exit(void)
{
}
