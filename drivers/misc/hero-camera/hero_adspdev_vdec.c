// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/misc/hero-camera/hero_adspdev_vdec.c - /dev/adsp/VIDEOTASK: the command check for the ADSP video decoder
 * (hero-art VIDEO-DEC.md; HTC's libOmxH264Dec.so / libOmxMpeg4Dec.so through libmm-adspsvc.so). Placeholder: every
 * command is refused until the vendor's adsp_video_verify_cmd.c rules are ported here.
 */
#include <linux/kernel.h>
#include "hero_adspdev.h"

static int verify_vdec(struct adspdev *a, unsigned int queue, void *data, size_t size)
{
	pr_err_ratelimited("adsp %s: command (queue %u) refused: no decoder checks yet\n", a->name, queue);
	return -1;
}

const struct adspdev_node hero_adspdev_vdec_node = { .name = "VIDEOTASK", .verify = verify_vdec };
