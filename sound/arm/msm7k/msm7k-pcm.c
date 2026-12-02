// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-pcm.c - ALSA PCM ops for the MSM7x00A ADSP (AMSS 6355)
 *
 * Playback = AUDPP "host PCM" ARM->RX path (vendor qdsp5_comp/audio_out.c):
 *   The DSP knows exactly two DMA buffers ("slots"), given once in the PCM_INTF config command;
 *   afterwards each HOST_PCM_INTF_MSG(idx) says slot idx was consumed and the ARM hands it back
 *   with PCM_INTF send_buffer(idx, len). The vendor exposed those two 4800-byte slots directly to
 *   write(). Here the ALSA ring buffer (normal memory, N periods) is decoupled from the slots: on
 *   each slot-consumed message hw_ptr advances one period, and the freed slot is refilled with the
 *   next period the app has WRITTEN and handed back: at once if it is there (N >= 3), else from
 *   ack() when the app writes it (N = 2, tinyplay's default: before A2 the slot was refilled at
 *   once with the period the app had not rewritten yet, so the first 2 periods played twice and
 *   everything after ran a buffer late). That gives ALSA-style buffering (up to 64 KiB, i.e.
 *   ~370 ms at 44.1 kHz stereo) instead of 2 x 25 ms.
 *   Starting takes AUDMGR + ADSP RPCs (~100 ms) before the first period completes, beyond ALSA's
 *   default 100 ms write wait (A2: -EIO at the first write, intermittently): wait_time is 2 s.
 * Capture = AUDPREPROC + AUDREC "ext packet" path (vendor audio_in.c): the DSP writes 8 frames
 *   (4-halfword header + 1024 samples/channel) round-robin into one DMA buffer and announces each
 *   with PACKET_READY; the frame is copied into the ALSA ring and acked with PACKET_EXT_PTR.
 *
 * Starting and stopping talks RPC to the modem (AUDMGR enable waits for callbacks, ADSP enable
 * waits for READY), which sleeps, while ALSA's trigger() is atomic: trigger only flips flags and
 * queues work on an ordered workqueue; the DSP's own CFG messages then start the data flow.
 * All DSP buffers come from dma_alloc_coherent() (vendor: dma_alloc_coherent too; pmem_adsp was
 * only used by the userspace codecs, which this driver does not offer).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/dma-mapping.h>
#include <linux/workqueue.h>
#include <linux/delay.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include "msm7k.h"
#include "msm7k-pcm.h"
#include "qdsp5/qdsp5audppcmdi.h"
#include "qdsp5/qdsp5audppmsg.h"
#include "qdsp5/qdsp5audreccmdi.h"
#include "qdsp5/qdsp5audrecmsg.h"
#include "qdsp5/qdsp5audpreproccmdi.h"
#include "qdsp5/qdsp5audpreprocmsg.h"

#define PB_SLOT_BYTES	4800		/* vendor BUFSZ (960 * 5) */
#define PB_BUF_MAX	(64 * 1024)
#define CAP_FRAMES	8		/* vendor FRAME_NUM (power of two) */
#define CAP_FRAME_HDR	8		/* 4 halfwords */
#define CAP_MONO_BYTES	2048		/* 1024 samples */
#define CAP_STEREO_BYTES 4096
#define CAP_DMA_BYTES	(CAP_FRAMES * (CAP_FRAME_HDR + CAP_STEREO_BYTES))
#define CAP_BUF_MAX	(64 * 1024)

static struct workqueue_struct *msm7k_wq;

/* ======================= playback ======================= */

static int pb_out_enable(struct msm7k_stream *s, int yes)
{
	audpp_cmd_pcm_intf cmd;
	struct snd_pcm_runtime *rt = s->substream ? s->substream->runtime : NULL;

	memset(&cmd, 0, sizeof(cmd));
	cmd.cmd_id = AUDPP_CMD_PCM_INTF_2;
	cmd.object_num = AUDPP_CMD_PCM_INTF_OBJECT_NUM;
	cmd.config = AUDPP_CMD_PCM_INTF_CONFIG_CMD_V;
	cmd.intf_type = AUDPP_CMD_PCM_INTF_RX_ENA_ARMTODSP_V;
	if (yes && rt) {
		cmd.write_buf1LSW = s->slot_phys[0];
		cmd.write_buf1MSW = s->slot_phys[0] >> 16;
		cmd.write_buf1_len = s->period_bytes;
		cmd.write_buf2LSW = s->slot_phys[1];
		cmd.write_buf2MSW = s->slot_phys[1] >> 16;
		cmd.write_buf2_len = s->period_bytes;
		cmd.arm_to_rx_flag = AUDPP_CMD_PCM_INTF_ENA_V;
		cmd.weight_decoder_to_rx = 100;		/* vendor out_weight */
		cmd.weight_arm_to_rx = 1;
		cmd.partition_number_arm_to_dsp = 0;
		cmd.sample_rate = rt->rate;
		cmd.channel_mode = rt->channels == 1 ? AUDPP_CMD_PCM_INTF_MONO_V
						      : AUDPP_CMD_PCM_INTF_STEREO_V;
	}
	return msm7k_audpp_send_queue2(&cmd, sizeof(cmd));
}

static int pb_send_slot(unsigned idx, unsigned len)
{
	audpp_cmd_pcm_intf_send_buffer cmd;
	cmd.cmd_id = AUDPP_CMD_PCM_INTF_2;
	cmd.host_pcm_object = AUDPP_CMD_PCM_INTF_OBJECT_NUM;
	cmd.config = AUDPP_CMD_PCM_INTF_BUFFER_CMD_V;
	cmd.intf_type = AUDPP_CMD_PCM_INTF_RX_ENA_ARMTODSP_V;
	cmd.dsp_to_arm_buf_id = 0;
	cmd.arm_to_dsp_buf_id = idx + 1;
	cmd.arm_to_dsp_buf_len = len;
	return msm7k_audpp_send_queue2(&cmd, sizeof(cmd));
}

/* copy the period at s->copy_off into slot idx; returns the length */
static unsigned pb_fill_slot(struct msm7k_stream *s, unsigned idx)
{
	struct snd_pcm_runtime *rt = s->substream->runtime;
	memcpy(s->slot[idx], rt->dma_area + s->copy_off, s->period_bytes);
	s->copy_off += s->period_bytes;
	if (s->copy_off >= s->buffer_bytes)
		s->copy_off = 0;
	return s->period_bytes;
}

/* hand freed slots back, oldest first, while the app has written a period we have not sent;
 * s->lock held */
static void pb_refill(struct msm7k_stream *s)
{
	while (s->npend && (int)(s->written - s->sent) >= (int)s->period_bytes) {
		pb_fill_slot(s, s->fill_idx);
		s->sent += s->period_bytes;
		if (pb_send_slot(s->fill_idx, s->period_bytes))
			s->send_errors++;
		s->fill_idx ^= 1;
		s->npend--;
	}
}

/* AUDPP client callback: IRQ context (or under the audpp callback lock) */
static void pb_dsp_event(void *priv, unsigned id, u16 *msg)
{
	struct msm7k_stream *s = priv;
	unsigned idx;
	int elapsed = 0;

	spin_lock(&s->lock);
	switch (id) {
	case AUDPP_MSG_CFG_MSG:
		if (msg[0] == AUDPP_MSG_ENA_ENA) {
			if (!s->started || !s->substream)
				break;
			/* prime both slots with the first two periods written (silence for one the app has
			 * not written yet: it still stands for its ring period), then hand them to the DSP */
			s->copy_off = s->ring_start;
			s->hw_off = s->ring_start;
			for (idx = 0; idx < 2; idx++) {
				if ((int)(s->written - s->sent) >= (int)s->period_bytes) {
					pb_fill_slot(s, idx);
				} else {
					memset(s->slot[idx], 0, s->period_bytes);
					s->copy_off += s->period_bytes;
					if (s->copy_off >= s->buffer_bytes)
						s->copy_off = 0;
					s->zero_fills++;
				}
				s->sent += s->period_bytes;
			}
			s->npend = 0;
			s->fill_idx = 0;
			s->running = 1;
			msm7k_audpp_set_volume_and_pan(5, s->volume, 0);
			pb_out_enable(s, 1);
			pr_info("msm7k-pcm: playback running (%u Hz, %u ch, period %u, buffer %u)\n",
				s->substream->runtime->rate, s->substream->runtime->channels,
				s->period_bytes, s->buffer_bytes);
		} else if (msg[0] == AUDPP_MSG_ENA_DIS) {
			s->running = 0;
		}
		break;
	case AUDPP_MSG_HOST_PCM_INTF_MSG:
		if (msg[2] != AUDPP_MSG_HOSTPCM_ID_ARM_RX || msg[3] < 1 || msg[3] > 2) {
			s->bogus++;
			break;
		}
		idx = msg[3] - 1;
		s->dsp_events++;
		if (!s->running)
			break;
		s->hw_off += s->period_bytes;
		if (s->hw_off >= s->buffer_bytes)
			s->hw_off -= s->buffer_bytes;
		if (!s->npend)
			s->fill_idx = idx;
		if (s->npend < 2)
			s->npend++;
		elapsed = 1;
		break;
	case AUDPP_MSG_PCMDMAMISSED:
		s->dma_missed++;
		break;
	}
	spin_unlock(&s->lock);
	if (elapsed && s->substream) {
		snd_pcm_period_elapsed(s->substream);
		/* refill now if the app is a period ahead (N >= 3), else ack() does it */
		spin_lock(&s->lock);
		if (s->running && s->started) {
			pb_refill(s);
			if (s->npend)
				s->waits++;
		}
		spin_unlock(&s->lock);
	}
}

static void pb_start_work(struct work_struct *w)
{
	struct msm7k_stream *s = container_of(w, struct msm7k_stream, start_work);
	struct msm7k_audmgr_config cfg = {
		.tx_rate = RPC_AUD_DEF_SAMPLE_RATE_NONE,
		.rx_rate = RPC_AUD_DEF_SAMPLE_RATE_48000,	/* codec clock; AUDPP resamples */
		.def_method = RPC_AUD_DEF_METHOD_HOST_PCM,
		.codec = RPC_AUD_DEF_CODEC_PCM,
		.snd_method = RPC_SND_METHOD_MIDI,
	};
	int rc;

	if (!s->started || s->dsp_on)
		return;
	rc = msm7k_audmgr_enable(&s->am, &cfg);
	if (!rc) {
		rc = msm7k_audpp_enable(-1, pb_dsp_event, s);
		if (rc)
			msm7k_audmgr_disable(&s->am);
	}
	if (rc) {
		pr_err("msm7k-pcm: playback start failed %d\n", rc);
		s->start_errors++;
		if (s->substream) {
			unsigned long flags;
			snd_pcm_stream_lock_irqsave(s->substream, flags);
			if (snd_pcm_running(s->substream))
				snd_pcm_stop(s->substream, SNDRV_PCM_STATE_XRUN);
			snd_pcm_stream_unlock_irqrestore(s->substream, flags);
		}
		return;
	}
	s->dsp_on = 1;
	s->starts++;
}

static void pb_stop_work(struct work_struct *w)
{
	struct msm7k_stream *s = container_of(w, struct msm7k_stream, stop_work);

	if (s->started || !s->dsp_on)
		return;
	pb_out_enable(s, 0);
	msm7k_audpp_disable(-1, s);
	msm7k_audmgr_disable(&s->am);
	s->dsp_on = 0;
}

/* ======================= capture ======================= */

static void cap_send_pre(struct msm7k_stream *s, void *cmd, size_t len)
{
	if (msm7k_adsp_write(s->audpre, QDSP_uPAudPreProcCmdQueue, cmd, len))
		s->send_errors++;
}

static void cap_preproc_off(struct msm7k_stream *s)
{
	audpreproc_cmd_cfg_agc_params agc;
	audpreproc_cmd_cfg_ns_params ns;
	struct { u16 cmd_id, active_flag, num_bands, iir_params[48]; } __attribute__((packed)) iir;

	memset(&agc, 0, sizeof(agc));
	agc.cmd_id = AUDPREPROC_CMD_CFG_AGC_PARAMS;
	agc.tx_agc_param_mask = 1 << AUDPREPROC_CMD_TX_AGC_PARAM_MASK_TX_AGC_ENA_FLAG;
	agc.tx_agc_enable_flag = AUDPREPROC_CMD_TX_AGC_ENA_FLAG_DIS;
	cap_send_pre(s, &agc, sizeof(agc));

	memset(&ns, 0, sizeof(ns));
	ns.cmd_id = AUDPREPROC_CMD_CFG_NS_PARAMS;
	ns.ec_mode_new = AUDPREPROC_CMD_EC_MODE_NEW_NLMS_DIS | AUDPREPROC_CMD_EC_MODE_NEW_DES_DIS |
		AUDPREPROC_CMD_EC_MODE_NEW_NS_DIS | AUDPREPROC_CMD_EC_MODE_NEW_CNI_DIS |
		AUDPREPROC_CMD_EC_MODE_NEW_NLES_DIS | AUDPREPROC_CMD_EC_MODE_NEW_HB_DIS |
		AUDPREPROC_CMD_EC_MODE_NEW_VA_DIS | AUDPREPROC_CMD_EC_MODE_NEW_PCD_DIS |
		AUDPREPROC_CMD_EC_MODE_NEW_FEHI_DIS | AUDPREPROC_CMD_EC_MODE_NEW_NEHI_DIS |
		AUDPREPROC_CMD_EC_MODE_NEW_NLPP_DIS | AUDPREPROC_CMD_EC_MODE_NEW_FNE_DIS |
		AUDPREPROC_CMD_EC_MODE_NEW_PRENLMS_DIS;
	cap_send_pre(s, &ns, sizeof(ns));

	memset(&iir, 0, sizeof(iir));
	iir.cmd_id = AUDPREPROC_CMD_CFG_IIR_TUNING_FILTER_PARAMS;
	iir.active_flag = AUDPREPROC_CMD_IIR_ACTIVE_FLAG_DIS;
	cap_send_pre(s, &iir, sizeof(iir));
}

static int cap_rec_cfg(struct msm7k_stream *s, int enable)
{
	audrec_cmd_cfg cmd;
	memset(&cmd, 0, sizeof(cmd));
	cmd.cmd_id = AUDREC_CMD_CFG;
	cmd.type_0 = (enable ? AUDREC_CMD_TYPE_0_ENA : AUDREC_CMD_TYPE_0_DIS) |
		     AUDREC_CMD_TYPE_0_UPDATE | AUDREC_CMD_TYPE_0_INDEX_WAV;
	cmd.type_1 = 0;
	return msm7k_adsp_write(s->audrec, QDSP_uPAudRecCmdQueue, &cmd, sizeof(cmd));
}

static unsigned cap_rate_index(unsigned hz)
{
	switch (hz) {
	case 48000: return AUDREC_CMD_SAMP_RATE_INDX_48000;
	case 44100: return AUDREC_CMD_SAMP_RATE_INDX_44100;
	case 32000: return AUDREC_CMD_SAMP_RATE_INDX_32000;
	case 24000: return AUDREC_CMD_SAMP_RATE_INDX_24000;
	case 22050: return AUDREC_CMD_SAMP_RATE_INDX_22050;
	case 16000: return AUDREC_CMD_SAMP_RATE_INDX_16000;
	case 12000: return AUDREC_CMD_SAMP_RATE_INDX_12000;
	case 11025: return AUDREC_CMD_SAMP_RATE_INDX_11025;
	default:    return AUDREC_CMD_SAMP_RATE_INDX_8000;
	}
}

static unsigned cap_rpc_rate(unsigned hz)
{
	switch (hz) {
	case 48000: return RPC_AUD_DEF_SAMPLE_RATE_48000;
	case 44100: return RPC_AUD_DEF_SAMPLE_RATE_44100;
	case 32000: return RPC_AUD_DEF_SAMPLE_RATE_32000;
	case 24000: return RPC_AUD_DEF_SAMPLE_RATE_24000;
	case 22050: return RPC_AUD_DEF_SAMPLE_RATE_22050;
	case 16000: return RPC_AUD_DEF_SAMPLE_RATE_16000;
	case 12000: return RPC_AUD_DEF_SAMPLE_RATE_12000;
	case 11025: return RPC_AUD_DEF_SAMPLE_RATE_11025;
	default:    return RPC_AUD_DEF_SAMPLE_RATE_8000;
	}
}

static int cap_encoder_cfg(struct msm7k_stream *s)
{
	audrec_cmd_arec0param_cfg cmd;
	struct snd_pcm_runtime *rt = s->substream->runtime;

	s->cap_stereo = rt->channels == 2;
	s->cap_stride = CAP_FRAME_HDR + (s->cap_stereo ? CAP_STEREO_BYTES : CAP_MONO_BYTES);
	memset(&cmd, 0, sizeof(cmd));
	cmd.cmd_id = AUDREC_CMD_AREC0PARAM_CFG;
	cmd.ptr_to_extpkt_buffer_msw = s->cap_phys >> 16;
	cmd.ptr_to_extpkt_buffer_lsw = s->cap_phys;
	cmd.buf_len = CAP_FRAMES;
	cmd.samp_rate_index = cap_rate_index(rt->rate);
	cmd.stereo_mode = s->cap_stereo ? AUDREC_CMD_STEREO_MODE_STEREO : AUDREC_CMD_STEREO_MODE_MONO;
	cmd.rec_quality = 0x1C00;	/* vendor: "fixed as 0x1C00 from sample code" */
	return msm7k_adsp_write(s->audrec, QDSP_uPAudRecCmdQueue, &cmd, sizeof(cmd));
}

static void cap_ack(struct msm7k_stream *s)
{
	audrec_cmd_packet_ext_ptr cmd;
	memset(&cmd, 0, sizeof(cmd));
	cmd.cmd_id = AUDREC_CMD_PACKET_EXT_PTR;
	cmd.type = AUDREC_CMD_TYPE_0;
	cmd.curr_rec_count_msw = s->cap_cnt >> 16;
	cmd.curr_rec_count_lsw = s->cap_cnt;
	s->cap_cnt++;
	if (msm7k_adsp_write(s->audrec, QDSP_uPAudRecBitStreamQueue, &cmd, sizeof(cmd)))
		s->send_errors++;
}

/* copy one DSP frame into the ALSA ring; returns 1 if a period boundary was crossed */
static int cap_take_frame(struct msm7k_stream *s)
{
	u8 *f = s->cap_buf + s->cap_head * s->cap_stride;
	unsigned bytes = ((u16 *)f)[2];	/* header: count_lo, count_hi, bytes, unknown */
	unsigned max = s->cap_stride - CAP_FRAME_HDR, n, first;
	unsigned before, after;
	struct snd_pcm_runtime *rt = s->substream->runtime;

	s->cap_head = (s->cap_head + 1) & (CAP_FRAMES - 1);
	if (bytes > max || (bytes & 1)) {
		s->bogus++;
		bytes = bytes > max ? max : bytes & ~1;
	}
	before = s->hw_off / s->period_bytes;
	n = bytes;
	first = min(n, s->buffer_bytes - s->hw_off);
	memcpy(rt->dma_area + s->hw_off, f + CAP_FRAME_HDR, first);
	if (n > first)
		memcpy(rt->dma_area, f + CAP_FRAME_HDR + first, n - first);
	s->hw_off = (s->hw_off + n) % s->buffer_bytes;
	s->cap_bytes += n;
	after = s->hw_off / s->period_bytes;
	return before != after || n >= s->period_bytes;
}

static void audrec_event(void *data, unsigned id, size_t len,
			 void (*getevent)(void *ptr, size_t len))
{
	struct msm7k_stream *s = data;
	u16 msg[6];
	int elapsed = 0;

	if (id == ADSP_MESSAGE_ID)
		return;
	memset(msg, 0, sizeof(msg));
	getevent(msg, sizeof(msg));
	spin_lock(&s->lock);
	switch (id) {
	case AUDREC_MSG_CMD_CFG_DONE_MSG:
		if ((msg[0] & AUDREC_MSG_CFG_DONE_TYPE_0_UPDATE) &&
		    (msg[0] & AUDREC_MSG_CFG_DONE_TYPE_0_ENA) && s->started) {
			pr_info("msm7k-pcm: audrec CFG ENABLED\n");
			cap_preproc_off(s);
			cap_encoder_cfg(s);
		} else if (msg[0] & AUDREC_MSG_CFG_DONE_TYPE_0_UPDATE) {
			s->running = 0;
		}
		break;
	case AUDREC_MSG_CMD_AREC_PARAM_CFG_DONE_MSG:
		pr_info("msm7k-pcm: audrec PARAM CFG DONE (%u Hz, %u ch)\n",
			s->substream->runtime->rate, s->substream->runtime->channels);
		s->running = 1;
		break;
	case AUDREC_MSG_FATAL_ERR_MSG:
		pr_err("msm7k-pcm: audrec FATAL %04x\n", msg[0]);
		s->bogus++;
		break;
	case AUDREC_MSG_PACKET_READY_MSG:
		s->dsp_events++;
		if (s->running && s->started) {
			elapsed = cap_take_frame(s);
			cap_ack(s);
		}
		break;
	default:
		MDBG("msm7k-pcm: audrec event %u\n", id);
	}
	spin_unlock(&s->lock);
	if (elapsed)
		snd_pcm_period_elapsed(s->substream);
}

static void audpre_event(void *data, unsigned id, size_t len,
			 void (*getevent)(void *ptr, size_t len))
{
	u16 msg[6];
	if (id == ADSP_MESSAGE_ID)
		return;
	getevent(msg, sizeof(msg));
	if (id == AUDPREPROC_MSG_CMD_CFG_DONE_MSG)
		MDBG("msm7k-pcm: audpre CFG DONE %04x\n", msg[0]);
	else if (id == AUDPREPROC_MSG_ERROR_MSG_ID)
		MDBG("msm7k-pcm: audpre err_index %u\n", msg[0]);
	else
		MDBG("msm7k-pcm: audpre event %u\n", id);
}

static struct msm7k_adsp_ops audrec_ops = { .event = audrec_event };
static struct msm7k_adsp_ops audpre_ops = { .event = audpre_event };

static void cap_start_work(struct work_struct *w)
{
	struct msm7k_stream *s = container_of(w, struct msm7k_stream, start_work);
	struct msm7k_audmgr_config cfg;
	int rc;

	if (!s->started || s->dsp_on)
		return;
	/* stock order: get AUDPREPROC, get AUDREC, AUDMGR enable, enable AUDPREPROC, enable AUDREC */
	rc = msm7k_adsp_get("AUDPREPROCTASK", &s->audpre, &audpre_ops, s);
	if (rc)
		goto fail;
	rc = msm7k_adsp_get("AUDRECTASK", &s->audrec, &audrec_ops, s);
	if (rc)
		goto fail_pre;
	cfg.tx_rate = cap_rpc_rate(s->substream->runtime->rate);
	cfg.rx_rate = RPC_AUD_DEF_SAMPLE_RATE_NONE;
	cfg.def_method = RPC_AUD_DEF_METHOD_RECORD;
	cfg.codec = RPC_AUD_DEF_CODEC_PCM;
	cfg.snd_method = RPC_SND_METHOD_MIDI;
	rc = msm7k_audmgr_enable(&s->am, &cfg);
	if (rc)
		goto fail_rec;
	rc = msm7k_adsp_enable(s->audpre);
	if (!rc)
		rc = msm7k_adsp_enable(s->audrec);
	if (rc)
		goto fail_am;
	s->cap_head = 0;
	s->cap_cnt = 0;
	s->hw_off = 0;
	s->dsp_on = 1;
	s->starts++;
	if (cap_rec_cfg(s, 1))
		s->send_errors++;
	return;
fail_am:
	msm7k_adsp_disable(s->audrec);
	msm7k_adsp_disable(s->audpre);
	msm7k_audmgr_disable(&s->am);
fail_rec:
	msm7k_adsp_put(s->audrec);
	s->audrec = NULL;
fail_pre:
	msm7k_adsp_put(s->audpre);
	s->audpre = NULL;
fail:
	pr_err("msm7k-pcm: capture start failed %d\n", rc);
	s->start_errors++;
	if (s->substream) {
		unsigned long flags;
		snd_pcm_stream_lock_irqsave(s->substream, flags);
		if (snd_pcm_running(s->substream))
			snd_pcm_stop(s->substream, SNDRV_PCM_STATE_XRUN);
		snd_pcm_stream_unlock_irqrestore(s->substream, flags);
	}
}

static void cap_stop_work(struct work_struct *w)
{
	struct msm7k_stream *s = container_of(w, struct msm7k_stream, stop_work);

	if (s->started || !s->dsp_on)
		return;
	cap_rec_cfg(s, 0);
	msleep(20);	/* let the CFG_DONE(DIS) arrive before the modules go */
	msm7k_adsp_disable(s->audrec);
	msm7k_adsp_disable(s->audpre);
	msm7k_audmgr_disable(&s->am);
	msm7k_adsp_put(s->audrec);
	msm7k_adsp_put(s->audpre);
	s->audrec = s->audpre = NULL;
	s->dsp_on = 0;
}

/* ======================= ALSA ops ======================= */

static const struct snd_pcm_hardware msm7k_pb_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_8000_48000,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = PB_BUF_MAX,
	.period_bytes_min = 512,
	.period_bytes_max = PB_SLOT_BYTES,
	.periods_min = 2,
	.periods_max = 64,
};

static const struct snd_pcm_hardware msm7k_cap_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 | SNDRV_PCM_RATE_16000 |
		 SNDRV_PCM_RATE_22050 | SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_48000,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = CAP_BUF_MAX,
	.period_bytes_min = 512,
	.period_bytes_max = 16384,
	.periods_min = 2,
	.periods_max = 64,
};

static struct msm7k_stream *ss(struct snd_pcm_substream *sub)
{
	struct msm7k_card *c = snd_pcm_substream_chip(sub);
	return sub->stream == SNDRV_PCM_STREAM_PLAYBACK ? &c->pb : &c->cap;
}

static int msm7k_pcm_open(struct snd_pcm_substream *sub)
{
	struct msm7k_stream *s = ss(sub);
	struct snd_pcm_runtime *rt = sub->runtime;
	int rc;

	rt->hw = sub->stream == SNDRV_PCM_STREAM_PLAYBACK ? msm7k_pb_hw : msm7k_cap_hw;
	rc = snd_pcm_hw_constraint_integer(rt, SNDRV_PCM_HW_PARAM_PERIODS);
	if (rc < 0)
		return rc;
	/* whole frames per period, 4-byte aligned (DSP lengths) */
	snd_pcm_hw_constraint_step(rt, 0, SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 4);
	snd_pcm_hw_constraint_step(rt, 0, SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 4);
	flush_workqueue(msm7k_wq);	/* a previous stop must be finished */
	/* the first period completes ~120 ms after START (AUDMGR + ADSP RPCs), ALSA waits 100 ms */
	sub->wait_time = 2000;
	s->substream = sub;
	s->c->open_count++;
	return 0;
}

static int msm7k_pcm_close(struct snd_pcm_substream *sub)
{
	struct msm7k_stream *s = ss(sub);
	s->started = 0;
	queue_work(msm7k_wq, &s->stop_work);
	flush_workqueue(msm7k_wq);
	s->substream = NULL;
	s->c->open_count--;
	return 0;
}

static int msm7k_pcm_hw_free(struct snd_pcm_substream *sub)
{
	struct msm7k_stream *s = ss(sub);
	s->started = 0;
	queue_work(msm7k_wq, &s->stop_work);
	flush_workqueue(msm7k_wq);
	return 0;	/* the ring is a managed buffer (snd_pcm_set_managed_buffer_all) */
}

static int msm7k_pcm_prepare(struct snd_pcm_substream *sub)
{
	struct msm7k_stream *s = ss(sub);
	struct snd_pcm_runtime *rt = sub->runtime;

	/* a stream restarted after an xrun: make sure the DSP session is down first */
	if (s->dsp_on && !s->started) {
		queue_work(msm7k_wq, &s->stop_work);
		flush_workqueue(msm7k_wq);
	}
	s->period_bytes = frames_to_bytes(rt, rt->period_size);
	s->buffer_bytes = frames_to_bytes(rt, rt->buffer_size);
	/* ALSA keeps hw_ptr across prepare (and sets appl_ptr = hw_ptr after this): the ring
	 * position of both is hw_ptr % buffer_size, not 0, after an xrun restart */
	s->ring_start = sub->stream == SNDRV_PCM_STREAM_PLAYBACK ?
		frames_to_bytes(rt, rt->status->hw_ptr % rt->buffer_size) : 0;
	s->hw_off = s->ring_start;
	s->copy_off = s->ring_start;
	s->appl_last = rt->status->hw_ptr;
	s->written = s->sent = 0;
	s->npend = 0;
	return 0;
}

static int msm7k_pcm_trigger(struct snd_pcm_substream *sub, int cmd)
{
	struct msm7k_stream *s = ss(sub);
	unsigned long flags;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		spin_lock_irqsave(&s->lock, flags);
		s->started = 1;
		spin_unlock_irqrestore(&s->lock, flags);
		queue_work(msm7k_wq, &s->start_work);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		spin_lock_irqsave(&s->lock, flags);
		if (sub->runtime->state == SNDRV_PCM_STATE_XRUN)
			s->xruns++;
		s->started = 0;
		s->running = 0;
		spin_unlock_irqrestore(&s->lock, flags);
		queue_work(msm7k_wq, &s->stop_work);
		return 0;
	}
	return -EINVAL;
}

/* playback: the app moved appl_ptr (write path, under the stream lock): count what it wrote and
 * hand back slots that were waiting for it */
static int msm7k_pcm_ack(struct snd_pcm_substream *sub)
{
	struct msm7k_stream *s = ss(sub);
	struct snd_pcm_runtime *rt = sub->runtime;
	snd_pcm_sframes_t d, half = rt->boundary / 2;
	unsigned long flags;
	unsigned n;

	if (sub->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;
	d = rt->control->appl_ptr - s->appl_last;
	if (d < -half)
		d += rt->boundary;
	else if (d > half)
		d -= rt->boundary;
	spin_lock_irqsave(&s->lock, flags);
	s->appl_last = rt->control->appl_ptr;
	s->written += frames_to_bytes(rt, d);
	if (s->running && s->started && s->npend) {
		n = s->npend;
		pb_refill(s);
		s->ack_fills += n - s->npend;
	}
	spin_unlock_irqrestore(&s->lock, flags);
	return 0;
}

static snd_pcm_uframes_t msm7k_pcm_pointer(struct snd_pcm_substream *sub)
{
	struct msm7k_stream *s = ss(sub);
	return bytes_to_frames(sub->runtime, s->hw_off);
}

static const struct snd_pcm_ops msm7k_pcm_ops = {
	.open = msm7k_pcm_open,
	.close = msm7k_pcm_close,
	.hw_free = msm7k_pcm_hw_free,
	.prepare = msm7k_pcm_prepare,
	.trigger = msm7k_pcm_trigger,
	.pointer = msm7k_pcm_pointer,
	.ack = msm7k_pcm_ack,
};

int msm7k_pcm_new(struct msm7k_card *c)
{
	struct snd_pcm *pcm;
	int rc;

	msm7k_wq = alloc_ordered_workqueue("msm7k_audio", 0);
	if (!msm7k_wq)
		return -ENOMEM;
	c->pb.c = c->cap.c = c;
	spin_lock_init(&c->pb.lock);
	spin_lock_init(&c->cap.lock);
	INIT_WORK(&c->pb.start_work, pb_start_work);
	INIT_WORK(&c->pb.stop_work, pb_stop_work);
	INIT_WORK(&c->cap.start_work, cap_start_work);
	INIT_WORK(&c->cap.stop_work, cap_stop_work);
	c->pb.volume = 0x2000;	/* AUDPP unity gain (vendor default) */

	/* DSP-visible buffers */
	c->pb.slot[0] = dma_alloc_coherent(c->dev, 2 * PB_SLOT_BYTES, &c->pb.slot_phys[0], GFP_KERNEL);
	if (!c->pb.slot[0])
		return -ENOMEM;
	c->pb.slot[1] = c->pb.slot[0] + PB_SLOT_BYTES;
	c->pb.slot_phys[1] = c->pb.slot_phys[0] + PB_SLOT_BYTES;
	c->cap.cap_buf = dma_alloc_coherent(c->dev, CAP_DMA_BYTES, &c->cap.cap_phys, GFP_KERNEL);
	if (!c->cap.cap_buf)
		return -ENOMEM;

	rc = msm7k_audmgr_open(&c->pb.am, "pb");
	if (!rc)
		rc = msm7k_audmgr_open(&c->cap.am, "cap");
	if (rc)
		return rc;

	rc = snd_pcm_new(c->card, "MSM7K ADSP", 0, 1, 1, &pcm);
	if (rc < 0)
		return rc;
	pcm->private_data = c;
	strcpy(pcm->name, "MSM7K ADSP PCM");
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &msm7k_pcm_ops);
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &msm7k_pcm_ops);
	/* the ALSA ring is plain kernel memory (the DSP only sees the slots / capture buffer) */
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_CONTINUOUS, NULL, PB_BUF_MAX, PB_BUF_MAX);
	c->pcm = pcm;
	pr_info("msm7k-pcm: playback slots %pad/%pad, capture buffer %pad (%u bytes)\n",
		&c->pb.slot_phys[0], &c->pb.slot_phys[1], &c->cap.cap_phys, CAP_DMA_BYTES);
	return 0;
}

int msm7k_pcm_stats(struct msm7k_card *c, char *b, size_t n)
{
	struct msm7k_stream *s[2] = { &c->pb, &c->cap };
	int i, o = 0;
	for (i = 0; i < 2; i++)
		o += scnprintf(b + o, n - o, "%s: dsp_on %d running %d starts %u start_errors %u "
			       "dsp_events %u xruns %u dma_missed %u send_errors %u bogus %u "
			       "audmgr_errors %u cap_bytes %u waits %u ack_fills %u zero_fills %u\n",
			       i ? "capture" : "playback",
			       s[i]->dsp_on, s[i]->running, s[i]->starts, s[i]->start_errors,
			       s[i]->dsp_events, s[i]->xruns, s[i]->dma_missed, s[i]->send_errors,
			       s[i]->bogus, s[i]->am.errors, s[i]->cap_bytes,
			       s[i]->waits, s[i]->ack_fills, s[i]->zero_fills);
	return o;
}
