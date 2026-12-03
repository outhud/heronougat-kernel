// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/misc/hero-camera/hero_adspdev_venc.c - /dev/adsp/VIDEOENCTASK: the command check for the ADSP video
 * encoder (hero-art VIDEO-ENC.md; HTC's libOmxVidEnc.so through libmm-adspsvc.so).
 *
 * The encoder sends 16-bit commands on QDSP_mpuVEncCmdQueue; the buffers in them are the process's virtual
 * addresses of /dev/pmem_adsp buffers, split into high/low halfwords. As the vendor kernel does
 * (arch/arm/mach-msm/qdsp5_comp/adsp_videoenc_verify_cmd.c): VIDENC_CMD_CFG gives the frame size in macroblocks;
 * VIDENC_CMD_FRAME_START carries six buffers (input luma and chroma, the reference frame, the encoded packet
 * buffer, the unfiltered and filtered reconstructions) and VIDENC_CMD_DIS one (the previous frame's luma); each must
 * lie inside a registered buffer and is rewritten to its physical address. Differences from the vendor: commands
 * shorter than their structure, unknown command ids and other queues are refused (the vendor let unknown ones
 * through), and FRAME_START before any CFG is refused (the sizes would be 0). The encoder's messages carry no
 * addresses, so there is no event patching. One client at a time (msm7k_adsp_get), so the frame size is kept here.
 */
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include "hero_adspdev.h"

#define QDSP_mpuVEncCmdQueue		6

#define VIDENC_CMD_CFG			0x0000
#define VIDENC_CMD_ACTIVE		0x0001
#define VIDENC_CMD_IDLE			0x0002
#define VIDENC_CMD_FRAME_START		0x0003
#define VIDENC_CMD_STATUS_QUERY		0x0004
#define VIDENC_CMD_RC_CFG		0x0005
#define VIDENC_CMD_DIS_CFG		0x0006
#define VIDENC_CMD_DIS			0x0007
#define VIDENC_CMD_INTRA_REFRESH	0x0008
#define VIDENC_CMD_DIGITAL_ZOOM		0x0009

/* vendor qdsp5venccmdi.h (packed, 16-bit fields): only the commands with addresses or the frame size */
struct videnc_cmd_cfg {
	u16 cmd_id, cfg_info_0, cfg_info_1, four_mv_threshold, ise_fse_mv_cost_fac;
	u16 venc_frame_dim;		/* width in macroblocks << 8 | height in macroblocks */
	u16 venc_DM_partition;
} __packed;

struct videnc_cmd_frame_start {
	u16 cmd_id, frame_info, frame_rho_budget_word_high, frame_rho_budget_word_low;
	u16 input_luma_addr_high, input_luma_addr_low;
	u16 input_chroma_addr_high, input_chroma_addr_low;
	u16 ref_vop_buf_ptr_high, ref_vop_buf_ptr_low;
	u16 enc_pkt_buf_ptr_high, enc_pkt_buf_ptr_low;
	u16 enc_pkt_buf_size_high, enc_pkt_buf_size_low;
	u16 unfilt_recon_vop_buf_ptr_high, unfilt_recon_vop_buf_ptr_low;
	u16 filt_recon_vop_buf_ptr_high, filt_recon_vop_buf_ptr_low;
} __packed;

struct videnc_cmd_dis {
	u16 cmd_id, vfe_out_prev_luma_addr_high, vfe_out_prev_luma_addr_low, stabilization_info;
} __packed;

/* the size of each command (vendor *_LEN) */
static const u8 cmd_size[] = {
	[VIDENC_CMD_CFG] = sizeof(struct videnc_cmd_cfg),
	[VIDENC_CMD_ACTIVE] = 2,
	[VIDENC_CMD_IDLE] = 2,
	[VIDENC_CMD_FRAME_START] = sizeof(struct videnc_cmd_frame_start),
	[VIDENC_CMD_STATUS_QUERY] = 2,
	[VIDENC_CMD_RC_CFG] = 6,
	[VIDENC_CMD_DIS_CFG] = 8,
	[VIDENC_CMD_DIS] = sizeof(struct videnc_cmd_dis),
	[VIDENC_CMD_INTRA_REFRESH] = 34,
	[VIDENC_CMD_DIGITAL_ZOOM] = 32,
};

static unsigned int frame_w, frame_h;	/* pixels, from the last VIDENC_CMD_CFG */

/* hero_adspdev_venc.trace=N: log the first N commands and messages after each CFG (bring-up) */
static unsigned int trace = 40, traced;
module_param(trace, uint, 0644);
MODULE_PARM_DESC(trace, "log this many VIDEOENCTASK commands/messages after each CFG");

#define HILO(a, c, f, len) hero_adspdev_fixup_hilo(a, &(c)->f##_high, &(c)->f##_low, len, NULL)

static int verify_frame_start(struct adspdev *a, struct videnc_cmd_frame_start *c)
{
	unsigned long luma = (unsigned long)frame_w * frame_h, chroma = luma / 2, frame = luma + chroma;
	unsigned long pkt = (unsigned long)c->enc_pkt_buf_size_high << 16 | c->enc_pkt_buf_size_low;

	if (!luma) {
		pr_err("adsp %s: FRAME_START before CFG\n", a->name);
		return -1;
	}
	if (HILO(a, c, input_luma_addr, luma) || HILO(a, c, input_chroma_addr, chroma) ||
	    HILO(a, c, ref_vop_buf_ptr, frame) || HILO(a, c, enc_pkt_buf_ptr, pkt) ||
	    HILO(a, c, unfilt_recon_vop_buf_ptr, frame) || HILO(a, c, filt_recon_vop_buf_ptr, frame))
		return -1;
	return 0;
}

static int verify_venc(struct adspdev *a, unsigned int queue, void *data, size_t size)
{
	u16 id = *(u16 *)data;

	if (id == VIDENC_CMD_CFG)
		traced = 0;
	if (traced < trace) {
		traced++;
		pr_info("adsp %s: cmd %u queue %u %zu bytes: %*ph\n", a->name, id, queue, size,
			(int)min_t(size_t, size, 36), data);
	}
	if (queue != QDSP_mpuVEncCmdQueue || id >= ARRAY_SIZE(cmd_size) || size < cmd_size[id]) {
		pr_err_ratelimited("adsp %s: command %u (queue %u, %zu bytes) refused\n", a->name, id, queue, size);
		return -1;
	}
	switch (id) {
	case VIDENC_CMD_CFG: {
		struct videnc_cmd_cfg *c = data;

		frame_w = (c->venc_frame_dim >> 8 & 0xff) * 16;
		frame_h = (c->venc_frame_dim & 0xff) * 16;
		pr_info("adsp %s: encoder configured for %ux%u\n", a->name, frame_w, frame_h);
		return 0;
	}
	case VIDENC_CMD_IDLE:
		frame_w = frame_h = 0;
		return 0;
	case VIDENC_CMD_FRAME_START:
		return verify_frame_start(a, data);
	case VIDENC_CMD_DIS: {
		struct videnc_cmd_dis *c = data;

		if (!frame_w)
			return -1;
		return HILO(a, c, vfe_out_prev_luma_addr, (unsigned long)frame_w * frame_h);
	}
	default:
		return 0;	/* no addresses */
	}
}

static void venc_event(struct adspdev *a, struct adsp_ev *e)
{
	if (traced < trace) {
		traced++;
		pr_info("adsp %s: msg %u type %u %u bytes: %*ph\n", a->name, e->msg_id, e->type, e->size,
			(int)min_t(u32, e->size, 24), e->data.msg16);
	}
}

const struct adspdev_node hero_adspdev_venc_node = { .name = "VIDEOENCTASK", .verify = verify_venc,
						     .patch_event = venc_event };
