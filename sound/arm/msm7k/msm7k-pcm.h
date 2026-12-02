/* SPDX-License-Identifier: GPL-2.0-only */
/* sound/arm/msm7k/msm7k-pcm.h - card and stream state */
#ifndef _SOUND_ARM_MSM7K_PCM_H
#define _SOUND_ARM_MSM7K_PCM_H

#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include "msm7k.h"

struct msm7k_card;

struct msm7k_stream {
	struct msm7k_card *c;
	struct snd_pcm_substream *substream;
	spinlock_t lock;
	struct work_struct start_work, stop_work;
	struct msm7k_audmgr am;
	int started;		/* ALSA wants it running (trigger) */
	int dsp_on;		/* AUDMGR + modules enabled (work context) */
	int running;		/* DSP data flow active (IRQ context) */
	unsigned period_bytes, buffer_bytes;
	unsigned hw_off;	/* ring offset the DSP has consumed (pb) / produced (cap) */
	/* playback */
	unsigned copy_off;	/* ring offset of the next period to copy into a slot */
	void *slot[2];
	dma_addr_t slot_phys[2];
	unsigned volume;	/* AUDPP volume, 0x2000 = unity */
	/* A2 refill: a slot the DSP frees waits until the app has written its period (ack) */
	snd_pcm_uframes_t appl_last;	/* appl_ptr at the last ack (prepare: = hw_ptr) */
	unsigned written, sent;		/* bytes written by the app / copied into slots since prepare */
	unsigned ring_start;		/* ring offset of hw_ptr at prepare */
	unsigned npend, fill_idx;	/* freed slots waiting for data, the oldest of them */
	unsigned waits, ack_fills, zero_fills;
	/* capture */
	struct msm7k_adsp_module *audpre, *audrec;
	u8 *cap_buf;
	dma_addr_t cap_phys;
	unsigned cap_head, cap_cnt, cap_stride;
	int cap_stereo;
	/* stats */
	unsigned starts, start_errors, dsp_events, xruns, dma_missed, send_errors, bogus, cap_bytes;
};

struct msm7k_card {
	struct device *dev;
	struct snd_card *card;
	struct snd_pcm *pcm;
	const struct msm7k_audio_platform_data *pd;
	struct msm7k_stream pb, cap;
	int open_count;
	/* mixer state (SND RPC) */
	struct mutex ctl_lock;
	unsigned route;		/* index into pd->endpoints */
	unsigned route_volume;	/* 0..5, SND_SET_VOLUME method VOICE (voice-call level) */
	int rx_mute, tx_mute;
};

int msm7k_pcm_new(struct msm7k_card *c);
int msm7k_pcm_stats(struct msm7k_card *c, char *b, size_t n);

#endif
