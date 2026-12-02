// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-audpp.c - AUDPPTASK (audio post-processor) client multiplexer
 *
 * From vendor 2.6.35 qdsp5_comp/audpp.c. AUDPPTASK is shared by up to 5 decoder channels and the
 * host-PCM path (client id -1 -> slot 5); it is enabled with the first client and put to sleep
 * with the last. On the DSP's CFG ENABLE message the vendor driver (re)sends the common-object
 * equalizer and RX IIR commands with their "disabled" flags; that is kept so the DSP sees the
 * same command sequence as under stock. ADRC/MBADRC/EQ tuning, avsync and the evlog are dropped
 * (no userspace interface for them here).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include "msm7k.h"
#include "qdsp5/qdsp5audppcmdi.h"
#include "qdsp5/qdsp5audppmsg.h"

#define AUDPP_CLNT_MAX_COUNT	6
#define AUDPP_CMD_CFG_OBJ_UPDATE 0x8000
#define AUDPP_CMD_IIR_TUNING_FILTER 1
#define AUDPP_CMD_EQUALIZER	2
#define AUDPP_CMD_VOLUME_PAN	0

struct audpp_cmd_cfg_object_params_eq {
	audpp_cmd_cfg_object_params_common common;
	u16 eq_flag;
	u16 num_bands;
	u16 eq_params[132];
} __attribute__((packed));

struct audpp_cmd_cfg_object_params_rx_iir {
	audpp_cmd_cfg_object_params_common common;
	u16 active_flag;
	u16 num_bands;
	u16 iir_params[48];
} __attribute__((packed));

static DEFINE_MUTEX(audpp_lock);
static DEFINE_SPINLOCK(audpp_cb_lock);

static struct {
	struct msm7k_adsp_module *mod;
	msm7k_audpp_event_func func[AUDPP_CLNT_MAX_COUNT];
	void *priv[AUDPP_CLNT_MAX_COUNT];
	unsigned open_count;
	int enabled;
} audpp;

int msm7k_audpp_send_queue1(void *cmd, unsigned len)
{
	return msm7k_adsp_write(audpp.mod, QDSP_uPAudPPCmd1Queue, cmd, len);
}
int msm7k_audpp_send_queue2(void *cmd, unsigned len)
{
	return msm7k_adsp_write(audpp.mod, QDSP_uPAudPPCmd2Queue, cmd, len);
}
int msm7k_audpp_send_queue3(void *cmd, unsigned len)
{
	return msm7k_adsp_write(audpp.mod, QDSP_uPAudPPCmd3Queue, cmd, len);
}

int msm7k_audpp_is_enabled(void)
{
	return audpp.enabled;
}

static int audpp_dsp_config(int enable)
{
	audpp_cmd_cfg cmd;
	cmd.cmd_id = AUDPP_CMD_CFG;
	cmd.cfg = enable ? AUDPP_CMD_CFG_ENABLE : AUDPP_CMD_CFG_SLEEP;
	return msm7k_audpp_send_queue1(&cmd, sizeof(cmd));
}

static void audpp_dsp_eq_iir_off(void)
{
	struct audpp_cmd_cfg_object_params_eq eq;
	struct audpp_cmd_cfg_object_params_rx_iir iir;

	memset(&eq, 0, sizeof(eq));
	eq.common.comman_cfg = AUDPP_CMD_CFG_OBJ_UPDATE;
	eq.common.command_type = AUDPP_CMD_EQUALIZER;
	msm7k_audpp_send_queue3(&eq, sizeof(eq));
	memset(&iir, 0, sizeof(iir));
	iir.common.comman_cfg = AUDPP_CMD_CFG_OBJ_UPDATE;
	iir.common.command_type = AUDPP_CMD_IIR_TUNING_FILTER;
	msm7k_audpp_send_queue3(&iir, sizeof(iir));
}

static void broadcast(unsigned id, u16 *msg)
{
	unsigned n;
	for (n = 0; n < AUDPP_CLNT_MAX_COUNT; n++)
		if (audpp.func[n])
			audpp.func[n](audpp.priv[n], id, msg);
}

/* hard-IRQ context (DSP messages) or the RPC thread (id ADSP_MESSAGE_ID) */
static void audpp_dsp_event(void *data, unsigned id, size_t len,
			    void (*getevent)(void *ptr, size_t len))
{
	u16 msg[8];
	unsigned long flags;

	if (id == ADSP_MESSAGE_ID)
		return;
	if (id == AUDPP_MSG_AVSYNC_MSG) {	/* avsync not used: drain and ignore */
		u16 tmp[36];
		getevent(tmp, sizeof(tmp));
		return;
	}
	memset(msg, 0, sizeof(msg));
	getevent(msg, sizeof(msg));
	spin_lock_irqsave(&audpp_cb_lock, flags);
	switch (id) {
	case AUDPP_MSG_STATUS_MSG:
		MDBG("msm7k-audpp: status %u %u %u\n", msg[0], msg[1], msg[2]);
		if (msg[0] < 5 && audpp.func[msg[0]])
			audpp.func[msg[0]](audpp.priv[msg[0]], id, msg);
		break;
	case AUDPP_MSG_HOST_PCM_INTF_MSG:
		if (audpp.func[5])
			audpp.func[5](audpp.priv[5], id, msg);
		break;
	case AUDPP_MSG_PCMDMAMISSED:
		pr_info("msm7k-audpp: DMA missed (%04x)\n", msg[0]);
		broadcast(id, msg);
		break;
	case AUDPP_MSG_CFG_MSG:
		if (msg[0] == AUDPP_MSG_ENA_ENA) {
			pr_info("msm7k-audpp: ENABLE\n");
			audpp.enabled = 1;
			audpp_dsp_eq_iir_off();
			broadcast(id, msg);
		} else if (msg[0] == AUDPP_MSG_ENA_DIS) {
			pr_info("msm7k-audpp: DISABLE\n");
			audpp.enabled = 0;
			broadcast(id, msg);
		} else {
			pr_err("msm7k-audpp: invalid config msg %u\n", msg[0]);
		}
		break;
	default:
		pr_info("msm7k-audpp: unhandled msg id %x\n", id);
	}
	spin_unlock_irqrestore(&audpp_cb_lock, flags);
}

static void audpp_modem_event(void *data, u32 image)
{
	/* DSP image swap (e.g. a voice call takes the DSP): not handled yet; only logged.
	 * The voice-call milestone needs the vendor's image-swap dance (audio_out.c work_func). */
	pr_info("msm7k-audpp: modem event, image %u\n", image);
}

static struct msm7k_adsp_ops audpp_ops = {
	.event = audpp_dsp_event,
	.modem_event = audpp_modem_event,
};

int msm7k_audpp_enable(int id, msm7k_audpp_event_func func, void *priv)
{
	unsigned long flags;
	int rc = 0;

	if (id < -1 || id > 4)
		return -EINVAL;
	if (id == -1)
		id = 5;
	mutex_lock(&audpp_lock);
	if (audpp.func[id]) {
		rc = -EBUSY;
		goto out;
	}
	spin_lock_irqsave(&audpp_cb_lock, flags);
	audpp.func[id] = func;
	audpp.priv[id] = priv;
	spin_unlock_irqrestore(&audpp_cb_lock, flags);
	if (audpp.open_count++ == 0) {
		pr_info("msm7k-audpp: enable\n");
		rc = msm7k_adsp_get("AUDPPTASK", &audpp.mod, &audpp_ops, NULL);
		if (rc < 0)
			goto undo;
		rc = msm7k_adsp_enable(audpp.mod);
		if (rc < 0) {
			msm7k_adsp_put(audpp.mod);
			audpp.mod = NULL;
			goto undo;
		}
		rc = audpp_dsp_config(1);
		if (rc < 0) {
			msm7k_adsp_disable(audpp.mod);
			msm7k_adsp_put(audpp.mod);
			audpp.mod = NULL;
			goto undo;
		}
	} else if (audpp.enabled) {
		u16 msg[1] = { AUDPP_MSG_ENA_ENA };	/* late joiner: fake the CFG ENABLE */
		spin_lock_irqsave(&audpp_cb_lock, flags);
		func(priv, AUDPP_MSG_CFG_MSG, msg);
		spin_unlock_irqrestore(&audpp_cb_lock, flags);
	}
	goto out;
undo:
	pr_err("msm7k-audpp: cannot enable AUDPPTASK (%d)\n", rc);
	audpp.open_count = 0;
	spin_lock_irqsave(&audpp_cb_lock, flags);
	audpp.func[id] = NULL;
	audpp.priv[id] = NULL;
	spin_unlock_irqrestore(&audpp_cb_lock, flags);
out:
	mutex_unlock(&audpp_lock);
	return rc;
}

void msm7k_audpp_disable(int id, void *priv)
{
	unsigned long flags;
	u16 msg[1] = { AUDPP_MSG_ENA_DIS };

	if (id < -1 || id > 4)
		return;
	if (id == -1)
		id = 5;
	mutex_lock(&audpp_lock);
	if (!audpp.func[id] || audpp.priv[id] != priv)
		goto out;
	spin_lock_irqsave(&audpp_cb_lock, flags);
	audpp.func[id](priv, AUDPP_MSG_CFG_MSG, msg);
	audpp.func[id] = NULL;
	audpp.priv[id] = NULL;
	spin_unlock_irqrestore(&audpp_cb_lock, flags);
	if (--audpp.open_count == 0) {
		pr_info("msm7k-audpp: disable\n");
		audpp_dsp_config(0);
		msm7k_adsp_disable(audpp.mod);
		msm7k_adsp_put(audpp.mod);
		audpp.mod = NULL;
		audpp.enabled = 0;
	}
out:
	mutex_unlock(&audpp_lock);
}

int msm7k_audpp_set_volume_and_pan(unsigned id, unsigned volume, int pan)
{
	u16 cmd[11];	/* cmd, obj_cfg[7], cmd_type, volume, pan */
	if (id > 6 || !audpp.mod)
		return -EINVAL;
	memset(cmd, 0, sizeof(cmd));
	cmd[0] = AUDPP_CMD_CFG_OBJECT_PARAMS;
	cmd[1 + id] = AUDPP_CMD_CFG_OBJ_UPDATE;
	cmd[8] = AUDPP_CMD_VOLUME_PAN;
	cmd[9] = volume;
	cmd[10] = pan;
	return msm7k_audpp_send_queue3(cmd, sizeof(cmd));
}
