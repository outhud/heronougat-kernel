// SPDX-License-Identifier: GPL-2.0-only
/*
 * MSM7200A applications DMOV, deliberately restricted to SDCC2.
 * Hardware provenance: vendor 2.6.35 mach-msm/dma.[ch], msm_sdcc.c.
 * This is the old 0x400-domain-stride ADM, not the ADM3/IPQ8064 engine.
 */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>

#include "../virt-dma.h"
#include "msm7x00-dmov.h"

#define DMOV_APP                0xc00
#define DMOV_CH(off)            (DMOV_APP + (off) + 4 * HERO_DMOV_CHANNEL)
#define DMOV_CMD_PTR            DMOV_CH(0x000)
#define DMOV_RESULT             DMOV_CH(0x040)
#define DMOV_FLUSH              DMOV_CH(0x080)
#define DMOV_STATUS             DMOV_CH(0x200)
#define DMOV_RESULT_CONF        DMOV_CH(0x300)
#define DMOV_ISR                (DMOV_APP + 0x380)
#define DMOV_READY              BIT(0)
#define DMOV_RESULT_VALID       BIT(1)
#define DMOV_VALID              BIT(31)
#define DMOV_ERROR              BIT(3)
#define DMOV_FLUSHED            BIT(2)
#define DMOV_DONE               BIT(1)
#define DMOV_TERMINAL           (DMOV_ERROR | DMOV_FLUSHED | DMOV_DONE)
#define DMOV_ABORT_US           1000

struct hero_dmov_hw {
	struct hero_dmov_box box[HERO_DMOV_MAX_SG];
	__le32 ptr;
} __aligned(8);

struct hero_dmov_desc {
	struct virt_dma_desc vd;
	struct hero_dmov_hw *hw;
	dma_addr_t bus;
	u32 bytes;
	bool read;
};

struct hero_dmov {
	struct dma_device dma;
	struct virt_dma_chan vc;
	struct hero_dmov_desc *active;
	void __iomem *base;
	struct clk *clk;
	struct dma_pool *pool;
	dma_cookie_t failed_cookie;
	bool configured;
	bool claimed;
	bool poisoned;
	bool faulted;
	u32 saved_conf;
	int irq;
	u32 submitted, completed, errors, terminated, rejected;
	u32 reads, writes, irqs, polled, last_result;
};

static struct hero_dmov *to_dmov(struct dma_chan *chan)
{
	return container_of(chan, struct hero_dmov, vc.chan);
}

static struct hero_dmov_desc *to_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct hero_dmov_desc, vd);
}

static void hero_dmov_free_desc(struct virt_dma_desc *vd)
{
	struct hero_dmov_desc *desc = to_desc(vd);
	struct hero_dmov *dmov = to_dmov(vd->tx.chan);

	dma_pool_free(dmov->pool, desc->hw, desc->bus);
	kfree(desc);
}

/* vc.lock held. Read results even when the VIC has delayed the DMA IRQ. */
static bool hero_dmov_result(struct hero_dmov *dmov)
{
	struct hero_dmov_desc *desc = dmov->active;
	u32 result;

	if (!(readl(dmov->base + DMOV_STATUS) & DMOV_RESULT_VALID))
		return false;
	result = readl(dmov->base + DMOV_RESULT);
	dmov->last_result = result;
	if (!(result & DMOV_VALID) || !(result & DMOV_TERMINAL))
		return false;
	if (result & DMOV_ERROR)
		/* Vendor error recovery: clear the failed channel's flush state. */
		writel(0, dmov->base + DMOV_FLUSH);
	if (!desc)
		return true;
	if ((result & (DMOV_ERROR | DMOV_FLUSHED)) || !(result & DMOV_DONE)) {
		dmov->faulted = true;
		dmov->failed_cookie = desc->vd.tx.cookie;
		desc->vd.tx_result.result = DMA_TRANS_ABORTED;
		desc->vd.tx_result.residue = desc->bytes;
		dmov->errors++;
	} else {
		dmov->completed++;
	}
	dmov->active = NULL;
	vchan_cookie_complete(&desc->vd);
	return true;
}

static void hero_dmov_start(struct hero_dmov *dmov)
{
	struct virt_dma_desc *vd;
	struct hero_dmov_desc *desc;

	if (dmov->active || dmov->poisoned)
		return;
	vd = vchan_next_desc(&dmov->vc);
	if (!vd)
		return;
	desc = to_desc(vd);
	if (!(readl(dmov->base + DMOV_STATUS) & DMOV_READY)) {
		/* No command submitted: report a failed cookie, never claim success. */
		list_del(&vd->node);
		dmov->faulted = true;
		dmov->failed_cookie = vd->tx.cookie;
		vd->tx_result.result = DMA_TRANS_ABORTED;
		vd->tx_result.residue = desc->bytes;
		dmov->errors++;
		vchan_cookie_complete(vd);
		return;
	}
	list_del(&vd->node);
	dmov->active = desc;
	dmov->submitted++;
	if (desc->read)
		dmov->reads++;
	else
		dmov->writes++;
	/* Coherent commands are visible before the MMIO doorbell. */
	dma_wmb();
	writel(HERO_DMOV_PTR_LIST |
	       ((desc->bus + offsetof(struct hero_dmov_hw, ptr)) >> 3),
	       dmov->base + DMOV_CMD_PTR);
}

static irqreturn_t hero_dmov_irq(int irq, void *data)
{
	struct hero_dmov *dmov = data;
	unsigned long flags;
	u32 pending;

	spin_lock_irqsave(&dmov->vc.lock, flags);
	/* Applications-domain ISR is read-to-clear, as in vendor dma.c. */
	pending = readl(dmov->base + DMOV_ISR);
	if (!(pending & BIT(HERO_DMOV_CHANNEL))) {
		spin_unlock_irqrestore(&dmov->vc.lock, flags);
		return IRQ_NONE;
	}
	dmov->irqs++;
	hero_dmov_result(dmov);
	hero_dmov_start(dmov);
	spin_unlock_irqrestore(&dmov->vc.lock, flags);
	return IRQ_HANDLED;
}

static enum dma_status hero_dmov_status(struct dma_chan *chan, dma_cookie_t cookie,
					struct dma_tx_state *state)
{
	struct hero_dmov *dmov = to_dmov(chan);
	unsigned long flags;
	enum dma_status status;

	spin_lock_irqsave(&dmov->vc.lock, flags);
	if (dmov->active && hero_dmov_result(dmov))
		dmov->polled++;
	status = dma_cookie_status(chan, cookie, state);
	if (cookie == dmov->failed_cookie)
		status = DMA_ERROR;
	if (status == DMA_IN_PROGRESS && dmov->active)
		dma_set_residue(state, dmov->active->bytes);
	spin_unlock_irqrestore(&dmov->vc.lock, flags);
	return status;
}

static int hero_dmov_config(struct dma_chan *chan, struct dma_slave_config *conf)
{
	struct hero_dmov *dmov = to_dmov(chan);

	/* The exposed channel has precisely one supported peripheral/CRCI. */
	dmov->configured = false;
	if (conf->src_addr != HERO_DMOV_FIFO || conf->dst_addr != HERO_DMOV_FIFO ||
	    conf->src_addr_width != DMA_SLAVE_BUSWIDTH_4_BYTES ||
	    conf->dst_addr_width != DMA_SLAVE_BUSWIDTH_4_BYTES ||
	    conf->src_maxburst != 16 || conf->dst_maxburst != 16 || conf->device_fc)
		return -EINVAL;
	dmov->configured = true;
	return 0;
}

static struct dma_async_tx_descriptor *
hero_dmov_prep(struct dma_chan *chan, struct scatterlist *sgl, unsigned int nents,
	      enum dma_transfer_direction dir, unsigned long flags, void *context)
{
	struct hero_dmov *dmov = to_dmov(chan);
	struct hero_dmov_desc *desc;
	struct scatterlist *sg;
	u32 total = 0;
	unsigned int i;
	bool read = dir == DMA_DEV_TO_MEM;

	if (!dmov->configured || dmov->poisoned || dmov->faulted || !nents || nents > HERO_DMOV_MAX_SG ||
	    (dir != DMA_DEV_TO_MEM && dir != DMA_MEM_TO_DEV))
		goto reject;
	for_each_sg(sgl, sg, nents, i) {
		if (!hero_dmov_valid_segment(sg_dma_address(sg), sg_dma_len(sg)) ||
		    sg_dma_len(sg) > HERO_DMOV_MAX_BYTES - total)
			goto reject;
		total += sg_dma_len(sg);
	}
	desc = kzalloc(sizeof(*desc), GFP_ATOMIC);
	if (!desc)
		return NULL;
	desc->hw = dma_pool_zalloc(dmov->pool, GFP_ATOMIC, &desc->bus);
	if (!desc->hw) {
		kfree(desc);
		return NULL;
	}
	desc->bytes = total;
	desc->read = read;
	for_each_sg(sgl, sg, nents, i)
		hero_dmov_make_box(&desc->hw->box[i], sg_dma_address(sg),
				   sg_dma_len(sg), read, i == nents - 1);
	desc->hw->ptr = cpu_to_le32((desc->bus >> 3) | HERO_DMOV_PTR_LP);
	return vchan_tx_prep(&dmov->vc, &desc->vd, flags);
reject:
	dmov->rejected++;
	return NULL;
}

static void hero_dmov_issue(struct dma_chan *chan)
{
	struct hero_dmov *dmov = to_dmov(chan);
	unsigned long flags;

	spin_lock_irqsave(&dmov->vc.lock, flags);
	if (vchan_issue_pending(&dmov->vc))
		hero_dmov_start(dmov);
	spin_unlock_irqrestore(&dmov->vc.lock, flags);
}

static int hero_dmov_terminate(struct dma_chan *chan)
{
	struct hero_dmov *dmov = to_dmov(chan);
	struct hero_dmov_desc *desc;
	unsigned long flags;
	u32 status;
	int ret = 0;
	LIST_HEAD(head);

	spin_lock_irqsave(&dmov->vc.lock, flags);
	/* Consume an already terminal command before issuing an abort. */
	if (dmov->active)
		hero_dmov_result(dmov);
	desc = dmov->active;
	if (desc) {
		/* Non-graceful vendor stop: abort, do not wait for another CRCI. */
		writel(0, dmov->base + DMOV_FLUSH);
		ret = readl_poll_timeout_atomic(dmov->base + DMOV_STATUS, status,
				status & DMOV_RESULT_VALID, 1, DMOV_ABORT_US);
		if (!ret && !hero_dmov_result(dmov))
			ret = -EIO;
		if (ret || dmov->active) {
			/* Retain ALL descriptors/mappings. Client must not recycle RAM. */
			dmov->poisoned = true;
			spin_unlock_irqrestore(&dmov->vc.lock, flags);
			dev_crit(dmov->dma.dev, "channel 8 abort unproved: status=%#x\n", status);
			return ret ?: -EIO;
		}
		dmov->terminated++;
	}
	vchan_get_all_descriptors(&dmov->vc, &head);
	spin_unlock_irqrestore(&dmov->vc.lock, flags);
	vchan_dma_desc_free_list(&dmov->vc, &head);
	return 0;
}

static void hero_dmov_synchronize(struct dma_chan *chan)
{
	vchan_synchronize(&to_dmov(chan)->vc);
}

static int hero_dmov_alloc(struct dma_chan *chan)
{
	struct hero_dmov *dmov = to_dmov(chan);
	u32 status;
	int ret;

	ret = clk_prepare_enable(dmov->clk);
	if (ret)
		return ret;
	status = readl(dmov->base + DMOV_STATUS);
	/* Do not take over a firmware-active channel or consume stale results. */
	if (!(status & DMOV_READY) || (status & DMOV_RESULT_VALID) ||
	    ((status >> 27) & 3)) {
		dev_warn(dmov->dma.dev, "channel 8 not idle (%#x), retaining PIO\n", status);
		clk_disable_unprepare(dmov->clk);
		return -EBUSY;
	}
	dmov->saved_conf = readl(dmov->base + DMOV_RESULT_CONF);
	writel(BIT(0) | BIT(1), dmov->base + DMOV_RESULT_CONF);
	dmov->claimed = true;
	enable_irq(dmov->irq);
	return 0;
}

static void hero_dmov_free(struct dma_chan *chan)
{
	struct hero_dmov *dmov = to_dmov(chan);

	if (hero_dmov_terminate(chan))
		panic("Hero DMOV still owns memory during channel release");
	disable_irq(dmov->irq);
	vchan_synchronize(&dmov->vc);
	vchan_free_chan_resources(&dmov->vc);
	writel(dmov->saved_conf, dmov->base + DMOV_RESULT_CONF);
	dmov->claimed = false;
	dmov->configured = false;
	clk_disable_unprepare(dmov->clk);
}

static struct dma_chan *hero_dmov_xlate(struct of_phandle_args *spec, struct of_dma *ofdma)
{
	struct hero_dmov *dmov = ofdma->of_dma_data;

	if (spec->args_count != 2 || spec->args[0] != HERO_DMOV_CHANNEL ||
	    spec->args[1] != HERO_DMOV_CRCI)
		return NULL;
	return dma_get_slave_channel(&dmov->vc.chan);
}

static ssize_t stats_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct hero_dmov *dmov = dev_get_drvdata(dev);
	unsigned long flags;
	ssize_t n;

	spin_lock_irqsave(&dmov->vc.lock, flags);
	n = sysfs_emit(buf, "claimed=%u active=%u poisoned=%u faulted=%u submitted=%u completed=%u "
		       "errors=%u terminated=%u rejected=%u reads=%u writes=%u "
		       "irqs=%u polled=%u last_result=%#x\n",
		       dmov->claimed, !!dmov->active, dmov->poisoned, dmov->faulted, dmov->submitted,
		       dmov->completed, dmov->errors, dmov->terminated, dmov->rejected,
		       dmov->reads, dmov->writes, dmov->irqs, dmov->polled, dmov->last_result);
	spin_unlock_irqrestore(&dmov->vc.lock, flags);
	return n;
}
static DEVICE_ATTR_RO(stats);

static void hero_dmov_pool_destroy(void *data)
{
	dma_pool_destroy(data);
}

static int hero_dmov_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hero_dmov *dmov;
	struct dma_device *dma;
	int irq, ret;

	dmov = devm_kzalloc(dev, sizeof(*dmov), GFP_KERNEL);
	if (!dmov)
		return -ENOMEM;
	dmov->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dmov->base))
		return PTR_ERR(dmov->base);
	dmov->clk = devm_clk_get(dev, "adm");
	if (IS_ERR(dmov->clk))
		return dev_err_probe(dev, PTR_ERR(dmov->clk), "ADM clock unavailable\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	dma_set_max_seg_size(dev, HERO_DMOV_MAX_BYTES);
	dmov->pool = dma_pool_create("hero-dmov", dev, sizeof(struct hero_dmov_hw), 8, 0);
	if (!dmov->pool)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, hero_dmov_pool_destroy, dmov->pool);
	if (ret)
		return ret;
	dma = &dmov->dma;
	dma->dev = dev;
	INIT_LIST_HEAD(&dma->channels);
	dma_cap_set(DMA_SLAVE, dma->cap_mask);
	dma->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dma->dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	dma->directions = BIT(DMA_DEV_TO_MEM) | BIT(DMA_MEM_TO_DEV);
	dma->residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;
	dma->device_alloc_chan_resources = hero_dmov_alloc;
	dma->device_free_chan_resources = hero_dmov_free;
	dma->device_config = hero_dmov_config;
	dma->device_prep_slave_sg = hero_dmov_prep;
	dma->device_issue_pending = hero_dmov_issue;
	dma->device_tx_status = hero_dmov_status;
	dma->device_terminate_all = hero_dmov_terminate;
	dma->device_synchronize = hero_dmov_synchronize;
	vchan_init(&dmov->vc, dma);
	dmov->vc.desc_free = hero_dmov_free_desc;
	platform_set_drvdata(pdev, dmov);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	dmov->irq = irq;
	ret = devm_request_irq(dev, irq, hero_dmov_irq, IRQF_NO_AUTOEN, dev_name(dev), dmov);
	if (ret)
		return ret;
	ret = dma_async_device_register(dma);
	if (ret)
		return ret;
	ret = of_dma_controller_register(dev->of_node, hero_dmov_xlate, dmov);
	if (ret)
		goto unregister;
	ret = device_create_file(dev, &dev_attr_stats);
	if (ret) {
		of_dma_controller_free(dev->of_node);
		goto unregister;
	}
	dev_info(dev, "old ADM: apps SD3, SDCC2 channel 8 CRCI 7 (opt-in client)\n");
	return 0;
unregister:
	dma_async_device_unregister(dma);
	return ret;
}

/* Built in: no unbind while an MMC client may own mappings. */
static const struct of_device_id hero_dmov_match[] = {
	{ .compatible = "qcom,msm7200a-dmov" },
	{ }
};
static struct platform_driver hero_dmov_driver = {
	.probe = hero_dmov_probe,
	.driver = {
		.name = "msm7x00-dmov",
		.of_match_table = hero_dmov_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(hero_dmov_driver);
MODULE_DESCRIPTION("MSM7200A applications DMOV for SDCC2");
MODULE_LICENSE("GPL");
