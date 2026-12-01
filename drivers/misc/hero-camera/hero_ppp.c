// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/misc/hero-camera/hero_ppp.c - the MSM7200A MDP's PPP blit engine for the camera preview (hero-art
 * stage 15; CAMERA.md)
 *
 * camera.hero converted each NV21 preview frame to RGB565 on the CPU, reading the frame from write-combined pmem
 * (s15-c7b: 43-109 ms per 640x480 frame, ~11 MB/s uncached reads, about half the CPU at 9 fps). The MDP's PPP
 * ("pixel pipe") reads YCrCb from memory, converts it with its CSC matrix and writes RGB to memory over AXI, with
 * no CPU access to the pixels. This is the 1:1 subset of the vendor 2.6.35 drivers/video/msm/mdp_ppp.c +
 * mdp_ppp22.c (Code Aurora / Google) for MDP22: source YCrCb/YCbCr 4:2:0 or 4:2:2 pseudo-planar or RGB, destination
 * RGB, scaled 0.25x..4x with the vendor's filter tables (no blending or rotation), optional dither.
 *
 * Images are given as file descriptors: a /dev/pmem_adsp|pmem_camera fd (hero_pmem) or a dma-buf (gralloc
 * buffers), resolved to physical addresses for the blit. The MDP itself belongs to the display driver (hero_mddi,
 * DMA2 + MDDI); this uses only the PPP registers, the CSC matrices (loaded before each blit, as the vendor's
 * mdp_hw_init did once) and the DL0_ROI_DONE status bit, which hero_mddi neither enables nor clears. mdp_clk is
 * held during a blit (hero_mddi gates it while the panel is off).
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/miscdevice.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include "hero_pmem.h"
#include "hero_ppp.h"
#include "hero_mdp_hw.h"
#include "hero_mdp_csc.h"
#include "hero_mdp_scale.h"
#include <linux/math64.h>

#define MDP_PHYS	0xaa200000
#define MDP_SIZE	0x60000	/* up to the scaler tables (0x50200-0x5fffc) */
#ifndef MDP_CMD_DEBUG_ACCESS_BASE
#define MDP_CMD_DEBUG_ACCESS_BASE 0x10000
#endif

static uint32_t pack_pattern[] = { PPP_ARRAY0(PACK_PATTERN) };
static uint32_t src_img_cfg[] = { PPP_ARRAY1(CFG, SRC) };
static uint32_t dst_img_cfg[] = { PPP_ARRAY1(CFG, DST) };
static uint32_t dst_op_chroma[] = { PPP_ARRAY1(CHROMA_SAMP, DST) };
static uint32_t src_op_chroma[] = { PPP_ARRAY1(CHROMA_SAMP, SRC) };
static const uint32_t bytes_per_pixel[] = {
	[MDP_RGB_565] = 2, [MDP_RGB_888] = 3, [MDP_XRGB_8888] = 4, [MDP_ARGB_8888] = 4,
	[MDP_RGBA_8888] = 4, [MDP_BGRA_8888] = 4, [MDP_RGBX_8888] = 4,
	[MDP_Y_CBCR_H2V1] = 1, [MDP_Y_CBCR_H2V2] = 1, [MDP_Y_CRCB_H2V1] = 1, [MDP_Y_CRCB_H2V2] = 1,
	[MDP_YCRYCB_H2V1] = 2,
};

struct ppp_regs {
	uint32_t src0, src1, dst0, dst1, src_cfg, dst_cfg, src_pack, dst_pack, src_rect, dst_rect;
	uint32_t src_ystride, dst_ystride, op, edge, src_bpp, dst_bpp;
	uint32_t phasex_init, phasey_init, phasex_step, phasey_step;
};

struct img_ref {
	unsigned long phys, len;
	struct file *pmem;
	struct dma_buf *buf;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
};

static struct {
	struct device *dev;
	void __iomem *mdp;
	struct clk *clk;
	struct mutex lock;
	struct miscdevice misc;
	unsigned int blits, timeouts, errors;
} ppp;

module_param_named(blits, ppp.blits, uint, 0444);
module_param_named(timeouts, ppp.timeouts, uint, 0444);
module_param_named(errors, ppp.errors, uint, 0444);

static inline void w(uint32_t v, uint32_t reg) { writel(v, ppp.mdp + reg); }

/* ---- image lookup: pmem fd or dma-buf fd -> physically contiguous memory ---- */
static int img_get(int fd, struct img_ref *r)
{
	struct scatterlist *sg;
	unsigned long expect;
	int i;

	memset(r, 0, sizeof(*r));
	if (!hero_pmem_get_file(fd, &r->phys, NULL, &r->len, &r->pmem))
		return 0;
	r->buf = dma_buf_get(fd);
	if (IS_ERR(r->buf)) {
		r->buf = NULL;
		return -EBADF;
	}
	r->att = dma_buf_attach(r->buf, ppp.dev);
	if (IS_ERR(r->att))
		goto fail_put;
	r->sgt = dma_buf_map_attachment_unlocked(r->att, DMA_BIDIRECTIONAL);
	if (IS_ERR(r->sgt))
		goto fail_detach;
	r->phys = sg_dma_address(r->sgt->sgl);
	expect = r->phys;
	for_each_sgtable_dma_sg(r->sgt, sg, i) {
		if (sg_dma_address(sg) != expect)
			goto fail_unmap;	/* not contiguous: the PPP needs one physical range */
		expect += sg_dma_len(sg);
	}
	r->len = expect - r->phys;
	return 0;
fail_unmap:
	dma_buf_unmap_attachment_unlocked(r->att, r->sgt, DMA_BIDIRECTIONAL);
fail_detach:
	dma_buf_detach(r->buf, r->att);
fail_put:
	dma_buf_put(r->buf);
	r->buf = NULL;
	return -EINVAL;
}

static void img_put(struct img_ref *r)
{
	if (r->pmem)
		hero_pmem_put_file(r->pmem);
	if (r->buf) {
		dma_buf_unmap_attachment_unlocked(r->att, r->sgt, DMA_BIDIRECTIONAL);
		dma_buf_detach(r->buf, r->att);
		dma_buf_put(r->buf);
	}
}

/* ---- the vendor's region/edge helpers (mdp_ppp.c, mdp_ppp22.c), 1:1 only ---- */
static uint32_t luma_offset(struct hero_ppp_img *img, struct hero_ppp_rect *rect, uint32_t bpp)
{
	return (rect->x + rect->y * img->width) * bpp;
}

static uint32_t chroma_offset(struct hero_ppp_img *img, struct hero_ppp_rect *rect, uint32_t bpp)
{
	uint32_t compress_v = (img->format == MDP_Y_CBCR_H2V2 || img->format == MDP_Y_CRCB_H2V2) ? 2 : 1;
	uint32_t off = 0;

	if (IS_PSEUDOPLNR(img->format)) {
		off = (rect->x / 2) * 2;
		off += rect->y == 0 ? 0 : ((rect->y + 1) / compress_v) * img->width;
		off *= bpp;
	}
	return off;
}

/* mdp_ppp22.c get_edge_info / mdp_ppp_cfg_edge_cond (no rotation) */
static void get_edge_info(uint32_t src, uint32_t src_coord, uint32_t dst, int32_t *interp1, int32_t *interp2,
			  int32_t *repeat1, int32_t *repeat2)
{
	if (src > 3 * dst) {
		*interp1 = 0; *interp2 = src - 1; *repeat1 = 0; *repeat2 = 0;
	} else if (src == 3 * dst) {
		*interp1 = 0; *interp2 = src; *repeat1 = 0; *repeat2 = 1;
	} else if (src > dst && src < 3 * dst) {
		*interp1 = -1; *interp2 = src; *repeat1 = 1; *repeat2 = 1;
	} else if (src == dst) {
		*interp1 = -1; *interp2 = src + 1; *repeat1 = 1; *repeat2 = 2;
	} else {
		*interp1 = -2; *interp2 = src + 1; *repeat1 = 2; *repeat2 = 2;
	}
	*interp1 += src_coord;
	*interp2 += src_coord;
}

static int edge_cond(struct hero_ppp_blit *b, struct ppp_regs *regs)
{
	int32_t li[4], lr[4] = { 0 }, ci[4], cb[4], cr[4];
	enum { L, R, T, B };

	if (regs->op & (PPP_OP_SCALE_Y_ON | PPP_OP_SCALE_X_ON)) {
		get_edge_info(b->src_rect.h, b->src_rect.y, b->dst_rect.h, &li[T], &li[B], &lr[T], &lr[B]);
		get_edge_info(b->src_rect.w, b->src_rect.x, b->dst_rect.w, &li[L], &li[R], &lr[L], &lr[R]);
	} else {
		li[L] = b->src_rect.x;
		li[R] = b->src_rect.x + b->src_rect.w - 1;
		li[T] = b->src_rect.y;
		li[B] = b->src_rect.y + b->src_rect.h - 1;
	}
	memcpy(ci, li, sizeof(ci));
	cb[L] = b->src_rect.x;
	cb[R] = b->src_rect.x + b->src_rect.w - 1;
	cb[T] = b->src_rect.y;
	cb[B] = b->src_rect.y + b->src_rect.h - 1;
	if (IS_YCRCB(b->src.format)) {
		ci[L] = ci[L] >> 1;
		ci[R] = (ci[R] + 1) >> 1;
		cb[L] = cb[L] >> 1;
		cb[R] = cb[R] >> 1;
	}
	if (b->src.format == MDP_Y_CBCR_H2V2 || b->src.format == MDP_Y_CRCB_H2V2) {
		ci[T] = (ci[T] - 1) >> 1;
		ci[B] = (ci[B] + 1) >> 1;
		cb[T] = (cb[T] + 1) >> 1;
		cb[B] = cb[B] >> 1;
	}
	cr[L] = cb[L] - ci[L];
	cr[R] = ci[R] - cb[R];
	cr[T] = cb[T] - ci[T];
	cr[B] = ci[B] - cb[B];
	for (int i = 0; i < 4; i++)
		if (cr[i] < 0 || cr[i] > 3 || lr[i] < 0 || lr[i] > 3)
			return -EINVAL;
	regs->edge = (cr[L] & 3) << MDP_LEFT_CHROMA | (cr[R] & 3) << MDP_RIGHT_CHROMA |
		     (cr[T] & 3) << MDP_TOP_CHROMA | (cr[B] & 3) << MDP_BOTTOM_CHROMA |
		     (lr[L] & 3) << MDP_LEFT_LUMA | (lr[R] & 3) << MDP_RIGHT_LUMA |
		     (lr[T] & 3) << MDP_TOP_LUMA | (lr[B] & 3) << MDP_BOTTOM_LUMA;
	return 0;
}

/* mdp_ppp22.c scale_params: phase init/step in U3.29, computed in U31.33 */
#define ONE_HALF	(1LL << 32)
#define ONE		(1LL << 33)
#define FRAC_MASK	(ONE - 1)
#define INT_MASK	(~FRAC_MASK)

static int scale_params(uint32_t dim_in, uint32_t dim_out, uint32_t origin, uint32_t *phase_init, uint32_t *phase_step)
{
	int64_t k1, k2, k3, k4, tmp;
	uint64_t n, os, os_p, od, od_p, oreq;
	unsigned int rpa = 0;
	int64_t ip64, delta;

	if (!dim_in || !dim_out)
		return -1;
	if (dim_out % 3 == 0)
		rpa = !(dim_in % (dim_out / 3));
	n = div_u64((uint64_t)dim_out << 34, dim_in);
	k3 = (n + 1) >> 1;
	n = div_u64((uint64_t)dim_in << 34, dim_out);
	k1 = (n + 1) >> 1;
	k2 = (k1 - ONE) >> 1;
	*phase_init = (int)(k2 >> 4);
	k4 = (k3 - ONE) >> 1;
	if (rpa) {
		os = ((uint64_t)origin << 33) - ONE_HALF;
		tmp = (dim_out * os) + ONE_HALF;
		od = div_u64(tmp, dim_in) - ONE_HALF;
	} else {
		os = ((uint64_t)origin << 1) - 1;
		od = (((k3 * os) >> 1) + k4);
	}
	od_p = od & INT_MASK;
	if (od_p != od)
		od_p += ONE;
	if (rpa) {
		tmp = (dim_in * od_p) + ONE_HALF;
		os_p = div_u64(tmp, dim_in) - ONE_HALF;
	} else {
		os_p = ((k1 * (od_p >> 33)) + k2);
	}
	oreq = (os_p & INT_MASK) - ONE;
	ip64 = os_p - oreq;
	delta = ((int64_t)origin << 33) - oreq;
	ip64 -= delta;
	delta = (ip64 & (1LL << 63)) ? 4 : -4;
	delta <<= 33;
	while (abs((int)(ip64 >> 33)) > 4)
		ip64 += delta;
	*phase_init = (int)(ip64 >> 4);
	*phase_step = (uint32_t)(k1 >> 4);
	return 0;
}

static int table_for(uint32_t in, uint32_t out)
{
	uint32_t f = out * 10 / in;

	return f > 8 ? MDP_DOWNSCALE_PT8TO1 : f > 6 ? MDP_DOWNSCALE_PT6TOPT8 : f > 4 ? MDP_DOWNSCALE_PT4TOPT6 :
	       MDP_DOWNSCALE_PT2TOPT4;
}

/* mdp_ppp22.c mdp_ppp_cfg_scale (registers only; the tables are written in do_blit) */
static int cfg_scale(struct hero_ppp_blit *b, struct ppp_regs *regs)
{
	uint32_t sw = b->src_rect.w, sh = b->src_rect.h, dw = b->dst_rect.w, dh = b->dst_rect.h;

	if (sw == dw && sh == dh)
		return 0;
	/* 0.25x .. 4x in each direction */
	if (dw * 4 < sw || dh * 4 < sh || dw > sw * 4 || dh > sh * 4)
		return -EINVAL;
	if (scale_params(sw, dw, 1, &regs->phasex_init, &regs->phasex_step) ||
	    scale_params(sh, dh, 1, &regs->phasey_init, &regs->phasey_step))
		return -EINVAL;
	regs->op |= PPP_OP_SCALE_Y_ON | PPP_OP_SCALE_X_ON;
	return 0;
}

static void load_table(const struct mdp_table_entry *t, int n)
{
	for (int i = 0; i < n; i++)
		w(t[i].val, t[i].reg);
}

static bool fmt_ok(uint32_t f)
{
	return f < ARRAY_SIZE(bytes_per_pixel) && bytes_per_pixel[f];
}

static int do_blit(struct hero_ppp_blit *b)
{
	struct img_ref src, dst;
	struct ppp_regs regs = { 0 };
	unsigned long need;
	uint32_t v, luma;
	int rc, n;

	if (!fmt_ok(b->src.format) || !fmt_ok(b->dst.format) || !IS_RGB(b->dst.format))
		return -EINVAL;
	if (!b->src_rect.w || !b->src_rect.h || !b->dst_rect.w || !b->dst_rect.h)
		return -EINVAL;
	if (b->src_rect.x + b->src_rect.w > b->src.width || b->src_rect.y + b->src_rect.h > b->src.height ||
	    b->dst_rect.x + b->dst_rect.w > b->dst.width || b->dst_rect.y + b->dst_rect.h > b->dst.height)
		return -EINVAL;
	if (b->src.width > 4096 || b->src.height > 4096 || b->dst.width > 4096 || b->dst.height > 4096)
		return -EINVAL;

	rc = img_get(b->src.fd, &src);
	if (rc)
		return rc;
	rc = img_get(b->dst.fd, &dst);
	if (rc) {
		img_put(&src);
		return rc;
	}
	/* bounds: the whole source image (luma + chroma) and the destination must lie in their buffers */
	regs.src_bpp = bytes_per_pixel[b->src.format];
	regs.dst_bpp = bytes_per_pixel[b->dst.format];
	need = (unsigned long)b->src.width * b->src.height * regs.src_bpp;
	if (b->src.format == MDP_Y_CBCR_H2V2 || b->src.format == MDP_Y_CRCB_H2V2)
		need += need / 2;	/* 4:2:0: chroma plane half the luma */
	else if (IS_PSEUDOPLNR(b->src.format))
		need *= 2;		/* 4:2:2 */
	need += b->src.offset;
	if (need > src.len || b->dst.offset + (unsigned long)b->dst.stride * b->dst.height > dst.len ||
	    b->dst.stride < b->dst.width * regs.dst_bpp || (b->dst.stride & 3)) {
		rc = -EINVAL;
		goto out;
	}

	regs.src_cfg = src_img_cfg[b->src.format];
	regs.src_cfg |= (b->src_rect.x & 1) ? PPP_SRC_BPP_ROI_ODD_X : 0;
	regs.src_cfg |= (b->src_rect.y & 1) ? PPP_SRC_BPP_ROI_ODD_Y : 0;
	regs.src_pack = pack_pattern[b->src.format];
	regs.dst_cfg = dst_img_cfg[b->dst.format] | PPP_DST_OUT_SEL_AXI;
	regs.dst_pack = pack_pattern[b->dst.format];
	luma = src.phys + b->src.offset;
	regs.src0 = luma + luma_offset(&b->src, &b->src_rect, regs.src_bpp);
	regs.src1 = IS_PSEUDOPLNR(b->src.format) ? luma + b->src.width * b->src.height * regs.src_bpp : 0;
	if (regs.src1)
		regs.src1 += chroma_offset(&b->src, &b->src_rect, regs.src_bpp);
	regs.src_ystride = b->src.width * regs.src_bpp;
	regs.src_rect = (b->src_rect.h << 16) | (b->src_rect.w & 0x1fff);
	regs.dst0 = dst.phys + b->dst.offset + b->dst_rect.y * b->dst.stride + b->dst_rect.x * regs.dst_bpp;
	regs.dst1 = 0;
	regs.dst_ystride = b->dst.stride;
	regs.dst_rect = (b->dst_rect.h << 16) | (b->dst_rect.w & 0xfff);
	regs.op = 0;
	if (IS_YCRCB(b->src.format))
		regs.op |= PPP_OP_CONVERT_YCBCR2RGB | PPP_OP_CONVERT_ON;
	if (b->flags & HERO_PPP_DITHER)
		regs.op |= PPP_OP_DITHER_EN;
	regs.op |= dst_op_chroma[b->dst.format] | src_op_chroma[b->src.format];
	rc = cfg_scale(b, &regs);
	if (rc)
		goto out;
	rc = edge_cond(b, &regs);
	if (rc)
		goto out;
	regs.src_ystride = (regs.src_ystride & 0x3fff) | (regs.src_ystride & 0x3fff) << 16;
	regs.dst_ystride = (regs.dst_ystride & 0x3fff) | (regs.dst_ystride & 0x3fff) << 16;

	rc = clk_prepare_enable(ppp.clk);
	if (rc)
		goto out;
	if (!(readl(ppp.mdp + 0x60) & 1))
		w(1, 0x60);	/* debug-interface write access (vendor mdp_hw_init) */
	for (n = 0; n < ARRAY_SIZE(csc_matrix_config_table); n++)
		w(csc_matrix_config_table[n].val, csc_matrix_config_table[n].reg);
	w(0x04000400, MDP_COMMAND_CONFIG);
	if (regs.op & (PPP_OP_SCALE_X_ON | PPP_OP_SCALE_Y_ON)) {
		/* the vendor loaded these once (init) and on change; ~140 writes per blit keep this stateless */
		load_table(mdp_upscale_table, ARRAY_SIZE(mdp_upscale_table));
		load_table(mdp_downscale_x_table[table_for(b->src_rect.w, b->dst_rect.w)], 64);
		load_table(mdp_downscale_y_table[table_for(b->src_rect.h, b->dst_rect.h)], 64);
	}
	w(DL0_ROI_DONE, MDP_INTR_CLEAR);

	w(regs.src_rect, PPP_ADDR_SRC_ROI);
	w(regs.src0, PPP_ADDR_SRC0);
	w(regs.src1, PPP_ADDR_SRC1);
	w(regs.src_ystride, PPP_ADDR_SRC_YSTRIDE);
	w(regs.src_cfg, PPP_ADDR_SRC_CFG);
	w(regs.src_pack, PPP_ADDR_SRC_PACK_PATTERN);
	w(regs.op, PPP_ADDR_OPERATION);
	w(regs.phasex_init, PPP_ADDR_PHASEX_INIT);
	w(regs.phasey_init, PPP_ADDR_PHASEY_INIT);
	w(regs.phasex_step, PPP_ADDR_PHASEX_STEP);
	w(regs.phasey_step, PPP_ADDR_PHASEY_STEP);
	w(regs.edge, PPP_ADDR_EDGE);
	w(0xff << 24, PPP_ADDR_ALPHA_TRANSP);
	w(regs.dst_cfg, PPP_ADDR_DST_CFG);
	w(regs.dst_pack, PPP_ADDR_DST_PACK_PATTERN);
	w(regs.dst_rect, PPP_ADDR_DST_ROI);
	w(regs.dst0, PPP_ADDR_DST0);
	w(regs.dst1, PPP_ADDR_DST1);
	w(regs.dst_ystride, PPP_ADDR_DST_YSTRIDE);
	wmb();
	w(0x1000, MDP_DISPLAY0_START);
	rc = readl_poll_timeout(ppp.mdp + MDP_INTR_STATUS, v, v & DL0_ROI_DONE, 50, 200000);
	w(DL0_ROI_DONE, MDP_INTR_CLEAR);
	clk_disable_unprepare(ppp.clk);
	if (rc) {
		ppp.timeouts++;
		dev_err_ratelimited(ppp.dev, "blit %ux%u -> %ux%u timed out (status 0x%08x)\n", b->src_rect.w, b->src_rect.h,
				    b->dst_rect.w, b->dst_rect.h, v);
		rc = -ETIMEDOUT;
	} else {
		ppp.blits++;
	}
out:
	if (rc && rc != -ETIMEDOUT)
		ppp.errors++;
	img_put(&dst);
	img_put(&src);
	return rc;
}

static long ppp_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct hero_ppp_blit b;
	long rc;

	if (cmd != HERO_PPP_IOCTL_BLIT)
		return -ENOTTY;
	if (copy_from_user(&b, (void __user *)arg, sizeof(b)))
		return -EFAULT;
	mutex_lock(&ppp.lock);
	rc = do_blit(&b);
	mutex_unlock(&ppp.lock);
	return rc;
}

static const struct file_operations ppp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ppp_ioctl,
};

static int hero_ppp_probe(struct platform_device *pdev)
{
	int rc;

	ppp.dev = &pdev->dev;
	rc = dma_coerce_mask_and_coherent(ppp.dev, DMA_BIT_MASK(32));
	if (rc)
		return rc;
	ppp.clk = devm_clk_get(ppp.dev, "mdp");
	if (IS_ERR(ppp.clk))
		return dev_err_probe(ppp.dev, PTR_ERR(ppp.clk), "mdp clock\n");
	ppp.mdp = devm_ioremap(ppp.dev, MDP_PHYS, MDP_SIZE);	/* shared with hero_mddi: not requested */
	if (!ppp.mdp)
		return -ENOMEM;
	mutex_init(&ppp.lock);
	ppp.misc.minor = MISC_DYNAMIC_MINOR;
	ppp.misc.name = "hero_ppp";
	ppp.misc.fops = &ppp_fops;
	ppp.misc.mode = 0660;
	rc = misc_register(&ppp.misc);
	if (rc)
		return rc;
	dev_info(ppp.dev, "MDP PPP blits: /dev/hero_ppp (YCrCb/RGB -> RGB, scaled 0.25x-4x)\n");
	return 0;
}

static void hero_ppp_remove(struct platform_device *pdev)
{
	misc_deregister(&ppp.misc);
}

static const struct of_device_id hero_ppp_of_match[] = {
	{ .compatible = "htc,hero-ppp" },
	{ }
};
MODULE_DEVICE_TABLE(of, hero_ppp_of_match);

static struct platform_driver hero_ppp_driver = {
	.probe = hero_ppp_probe,
	.remove = hero_ppp_remove,
	.driver = { .name = "hero_ppp", .of_match_table = hero_ppp_of_match },
};
module_platform_driver(hero_ppp_driver);

MODULE_DESCRIPTION("HTC Hero MDP PPP blits for the camera preview");
MODULE_LICENSE("GPL");
