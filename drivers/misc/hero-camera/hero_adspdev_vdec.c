// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/misc/hero-camera/hero_adspdev_vdec.c - /dev/adsp/VIDEOTASK: the command check for the ADSP video decoder
 * (hero-art VIDEO-DEC.md). HTC's stock OMX decoders (libOmxH264Dec.so, libOmxMpeg4Dec.so, through libmm-adspsvc.so)
 * send "subframe packets" on the VDec packet queue: the packet's own address and, inside the frame header packet it
 * points to, the reference/output frame buffer addresses, all as 16-bit high/low halves of process virtual
 * addresses in /dev/pmem_adsp buffers. Each is rewritten to its physical address after checking it lies in a
 * registered buffer. From the vendor arch/arm/mach-msm/qdsp5_comp/adsp_video_verify_cmd.c (Copyright (c) 2008
 * QUALCOMM Incorporated, Copyright (C) 2008 Google, Inc.; GPL-2.0), including its per-codec address counts
 * (the H.264 "vld in dsp" layout is the one the vendor uses for both 7200 and 7227), plus bounds checks against the
 * subframe packet's size.
 */
#include <linux/kernel.h>
#include "hero_adspdev.h"

#define QDSP_mpuVDecPktQueue		5
#define VIDDEC_CMD_SUBFRAME_PKT		0x0000

/* vendor <mach/qdsp5/qdsp5vdeccmdi.h> */
struct viddec_cmd_subframe_pkt {
	u16 cmd_id;
	u16 packet_seq_number;
	u16 codec_instance_id;
	u16 subframe_packet_size_high;
	u16 subframe_packet_size_low;
	u16 subframe_packet_high;
	u16 subframe_packet_low;
	u16 subframe_packet_partition;
	u16 statistics_packet_size_high;
	u16 statistics_packet_size_low;
	u16 statistics_packet_high;
	u16 statistics_packet_low;
} __packed;

static int verify_vdec_pkt(struct adspdev *a, void *data, size_t size)
{
	struct viddec_cmd_subframe_pkt *pkt = data;
	unsigned long pkt_size, fb_size;
	u16 *hdr;
	void *kva;
	int i, num_addr, skip = 0, start_pos, last;

	if (pkt->cmd_id != VIDDEC_CMD_SUBFRAME_PKT) {
		pr_info_ratelimited("adsp %s: unknown video packet %u\n", a->name, pkt->cmd_id);
		return 0;
	}
	if (size < sizeof(*pkt))
		return -1;
	pkt_size = (unsigned long)pkt->subframe_packet_size_high << 16 | pkt->subframe_packet_size_low;
	if (hero_adspdev_fixup_hilo(a, &pkt->subframe_packet_high, &pkt->subframe_packet_low, pkt_size, &kva))
		return -1;
	if (pkt_size < 2 * 3)
		return 0;
	/* the frame header packet: its id, x and y dimensions, then the frame buffer addresses */
	hdr = kva;
	switch (hdr[0]) {
	case 0xB201:	/* H.264, VLD in the DSP (the vendor's setting for both 7200 and 7227) */
		num_addr = skip = 8;
		start_pos = 5;
		break;
	case 0x8201:	/* H.264, VLD on the ARM */
		num_addr = skip = 8;
		start_pos = 6;
		break;
	case 0x4D01:	/* MPEG-4 / H.263, VLD on the ARM */
		num_addr = 3;
		start_pos = 5;
		break;
	case 0x9201:	/* RealVideo */
		num_addr = 2;
		start_pos = 5;
		break;
	case 0xBD01:	/* MPEG-4 / H.263, VLD in the DSP */
		num_addr = 3;
		start_pos = 6;
		break;
	case 0x0001:	/* WMV */
		num_addr = 2;
		start_pos = 5;
		break;
	default:
		return 0;	/* a slice packet: no addresses */
	}
	/* the last 16-bit word touched: the output buffer's low half */
	last = start_pos + 2 * (num_addr + skip) + 1;
	if ((unsigned long)(last + 1) * 2 > pkt_size) {
		pr_err("adsp %s: frame header 0x%04x needs %d bytes, packet has %lu\n", a->name, hdr[0], (last + 1) * 2,
		       pkt_size);
		return -1;
	}
	fb_size = (unsigned long)hdr[1] * hdr[2] * 3 / 2;
	for (i = 0; i < num_addr; i++)
		if (hero_adspdev_fixup_hilo(a, &hdr[start_pos + 2 * i], &hdr[start_pos + 2 * i + 1], fb_size, NULL))
			return -1;
	/* the output buffer, after `skip` more address pairs the vendor leaves alone */
	i = start_pos + 2 * (num_addr + skip);
	if (hero_adspdev_fixup_hilo(a, &hdr[i], &hdr[i + 1], fb_size, NULL))
		return -1;
	return 0;
}

static int verify_vdec(struct adspdev *a, unsigned int queue, void *data, size_t size)
{
	if (queue == QDSP_mpuVDecPktQueue)
		return verify_vdec_pkt(a, data, size);
	pr_debug("adsp %s: command on queue %u passed unchecked (as the vendor)\n", a->name, queue);
	return 0;
}

const struct adspdev_node hero_adspdev_vdec_node = { .name = "VIDEOTASK", .verify = verify_vdec };
