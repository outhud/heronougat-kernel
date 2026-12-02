/* SPDX-License-Identifier: GPL-2.0-only */
/* sound/arm/msm7k/msm7k.h - MSM7x00A ADSP audio (AMSS 6355 / HTC Hero) shared declarations
 *
 * Port of the HTC/Qualcomm vendor 2.6.35 stack (arch/arm/mach-msm/qdsp5_comp: adsp.c, adsp_info.c,
 * audmgr.c, audpp.c, audio_out.c, audio_in.c, snd.c), exposed as a plain ALSA card (no
 * /dev/msm_pcm_*, /dev/msm_snd, /dev/adsp/ or /dev/htc-acoustic interfaces). First on 3.4
 * (port-3.4/m12/4001, M12 PASS), here on 7.x (LTS A1) over the same vendor ONCRPC router
 * (arch/arm/mach-msm7x00/smd, HERO_RPCROUTER); board data from the DT sound node.
 *
 * Copyright (c) 2008 QUALCOMM Incorporated, (C) 2008 Google, Inc., (C) 2008-2010 HTC Corporation.
 * 3.4 and 7.x ports (C) 2026.
 *
 * Layering (each layer only uses the one below it):
 *   msm7k-card.c   ALSA card: PCM devices, mixer controls, module params, DT board data
 *   msm7k-pcm.c    playback (AUDPP host PCM) and capture (AUDREC/AUDPREPROC)
 *   msm7k-audpp.c  AUDPPTASK client multiplexer
 *   msm7k-audmgr.c AUDMGR RPC (prog 0x30000013): codec/clock session per stream
 *   msm7k-snd.c    SND RPC   (prog 0x30000002): device routing + volume per endpoint
 *   msm7k-adsp.c   ADSP RTOS (prog 0x3000000a/0x3000000b + AD5 shared registers + IRQ)
 * All RPC goes through the vendor ONCRPC router (mach-msm7x00/smd), unchanged.
 */
#ifndef _SOUND_ARM_MSM7K_H
#define _SOUND_ARM_MSM7K_H

#include <linux/types.h>
#include <linux/wait.h>
#include <linux/mutex.h>
#include <linux/kthread.h>
#include <linux/completion.h>
#include <linux/device.h>
#include "msm_rpcrouter.h"	/* arch/arm/mach-msm7x00/smd (ccflags -I) */

/* ---- RPC programs and versions measured on the Hero (AMSS 6355, docs/m6-evidence/6a) ----
 * The 3.4 <mach/msm_rpc_version.h> values are for other AMSS releases and are WRONG here. */
#define MSM7K_ADSP_ATOM_PROG	0x3000000a	/* apps -> modem (modem server) */
#define MSM7K_ADSP_ATOM_VERS	0x00010001
#define MSM7K_ADSP_MTOA_PROG	0x3000000b	/* modem -> apps (our server) */
#define MSM7K_ADSP_MTOA_VERS	0x00020001
#define MSM7K_AUDMGR_PROG	0x30000013
#define MSM7K_AUDMGR_VERS	0x00010002
#define MSM7K_SND_PROG		0x30000002
#define MSM7K_SND_VERS		0x00010001

/* ---- ADSP RTOS ---- */
#define QDSP_MODULE_AUDPLAY0TASK	0x0106dd70
#define QDSP_MODULE_AUDPPTASK		0x0106dd72
#define QDSP_MODULE_AUDRECTASK		0x0106dd7b
#define QDSP_MODULE_AUDPREPROCTASK	0x0106dd7c

/* queue ids (vendor msm_adsp.h, 7x00 branch) */
#define QDSP_uPAudPPCmd1Queue		10
#define QDSP_uPAudPPCmd2Queue		11
#define QDSP_uPAudPPCmd3Queue		12
#define QDSP_uPAudPlay0BitStreamCtrlQueue 13
#define QDSP_uPAudPreProcCmdQueue	18
#define QDSP_uPAudRecBitStreamQueue	19
#define QDSP_uPAudRecCmdQueue		20
#define QDSP_MAX_NUM_QUEUES		28

#define ADSP_MESSAGE_ID		0xffff	/* id passed to ops->event for ARM9 (RPC) events */

struct msm7k_adsp_module;

struct msm7k_adsp_ops {
	/* Called in hard-IRQ context for DSP messages (getevent copies the message out; call it
	 * once), and from the RPC thread with id ADSP_MESSAGE_ID for module state events. */
	void (*event)(void *data, unsigned id, size_t len,
		      void (*getevent)(void *ptr, size_t len));
	void (*modem_event)(void *data, u32 image);
};

int msm7k_adsp_get(const char *name, struct msm7k_adsp_module **out,
		   struct msm7k_adsp_ops *ops, void *data);
void msm7k_adsp_put(struct msm7k_adsp_module *m);
int msm7k_adsp_enable(struct msm7k_adsp_module *m);
int msm7k_adsp_disable(struct msm7k_adsp_module *m);
int msm7k_adsp_write(struct msm7k_adsp_module *m, unsigned queue, void *cmd, size_t len);
struct msm7k_audio_platform_data;
int msm7k_adsp_init(struct device *dev, const struct msm7k_audio_platform_data *pd);	/* once */
void msm7k_adsp_exit(void);
int msm7k_adsp_stats(char *buf, size_t len);

/* ---- AUDMGR ---- */
enum { RPC_AUD_DEF_SAMPLE_RATE_NONE, RPC_AUD_DEF_SAMPLE_RATE_8000, RPC_AUD_DEF_SAMPLE_RATE_11025,
       RPC_AUD_DEF_SAMPLE_RATE_12000, RPC_AUD_DEF_SAMPLE_RATE_16000, RPC_AUD_DEF_SAMPLE_RATE_22050,
       RPC_AUD_DEF_SAMPLE_RATE_24000, RPC_AUD_DEF_SAMPLE_RATE_32000, RPC_AUD_DEF_SAMPLE_RATE_44100,
       RPC_AUD_DEF_SAMPLE_RATE_48000 };
#define RPC_AUD_DEF_METHOD_PLAYBACK	2
#define RPC_AUD_DEF_METHOD_RECORD	4
#define RPC_AUD_DEF_METHOD_HOST_PCM	5
#define RPC_AUD_DEF_CODEC_PCM		4
#define RPC_SND_METHOD_VOICE		0
#define RPC_SND_METHOD_MIDI		4

#define AUDMGR_STATE_CLOSED	0
#define AUDMGR_STATE_DISABLED	1
#define AUDMGR_STATE_ENABLING	2
#define AUDMGR_STATE_ENABLED	3
#define AUDMGR_STATE_DISABLING	4

struct msm7k_audmgr {
	const char *name;
	wait_queue_head_t wait;
	u32 handle;
	struct msm_rpc_endpoint *ept;
	struct task_struct *task;
	int state;
	u32 volume;		/* last CODEC_CONFIG volume */
	unsigned errors;	/* FAILURE/ERROR callbacks, timeouts */
	void (*cb)(void *);	/* state change callback (RPC thread) */
	void *cb_data;
};

struct msm7k_audmgr_config {
	u32 tx_rate, rx_rate, def_method, codec, snd_method;
};

int msm7k_audmgr_open(struct msm7k_audmgr *am, const char *name);
void msm7k_audmgr_close(struct msm7k_audmgr *am);
int msm7k_audmgr_enable(struct msm7k_audmgr *am, struct msm7k_audmgr_config *cfg);
int msm7k_audmgr_disable(struct msm7k_audmgr *am);

/* ---- AUDPP ---- */
typedef void (*msm7k_audpp_event_func)(void *priv, unsigned id, u16 *msg);
int msm7k_audpp_enable(int id, msm7k_audpp_event_func func, void *priv);	/* id -1 = host PCM */
void msm7k_audpp_disable(int id, void *priv);
int msm7k_audpp_send_queue1(void *cmd, unsigned len);
int msm7k_audpp_send_queue2(void *cmd, unsigned len);
int msm7k_audpp_send_queue3(void *cmd, unsigned len);
int msm7k_audpp_set_volume_and_pan(unsigned id, unsigned volume, int pan);
int msm7k_audpp_is_enabled(void);

/* ---- SND (routing) ---- */
#define SND_DEVICE_CURRENT	256
int msm7k_snd_init(void);
void msm7k_snd_exit(void);
int msm7k_snd_set_device(u32 device, u32 ear_mute, u32 mic_mute);
int msm7k_snd_set_volume(u32 device, u32 method, u32 volume);
unsigned msm7k_snd_errors(void);

/* ---- HTC acoustic table (codec/mic tuning for AMSS) ---- */
int msm7k_acoustic_load(const u8 *data, size_t len);
int msm7k_acoustic_request(struct device *dev);
int msm7k_acoustic_loaded(void);

/* ---- board data, parsed from the DT sound node (msm7k-card.c) ---- */
struct msm7k_snd_endpoint {
	const char *name;	/* ALSA enum text */
	u32 id;			/* AMSS SND device id */
};

struct msm7k_audio_platform_data {
	struct msm7k_snd_endpoint *endpoints;
	unsigned num_endpoints;
	unsigned default_endpoint;	/* index into endpoints[] */
	int irq;			/* ADSP interrupt (INT_ADSP_A9_A11 = VIC 23 on AMSS 6355) */
	unsigned long ad5_phys;		/* ADSP shared register/RAM window (reg) */
	unsigned long ad5_size;
};

extern int msm7k_audio_debug;
#define MDBG(fmt, ...) do { if (msm7k_audio_debug) pr_info(fmt, ##__VA_ARGS__); } while (0)

#endif
