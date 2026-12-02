/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MSM7X00_DMOV_H
#define MSM7X00_DMOV_H

#include <linux/types.h>

/* Vendor 2.6.35 mach-msm/dma.h and msm_sdcc.c, non-ADM3 generation. */
#define HERO_DMOV_CHANNEL       8
#define HERO_DMOV_CRCI          7
#define HERO_DMOV_FIFO          0xa0500080U
#define HERO_DMOV_ROW           64U
#define HERO_DMOV_MAX_SG        128U
#define HERO_DMOV_MAX_BYTES     65472U /* full rows within SDCC's 16-bit length */
#define HERO_DMOV_CMD_LC        (1U << 31)
#define HERO_DMOV_PTR_LP        (1U << 31)
#define HERO_DMOV_PTR_LIST      (1U << 29)

struct hero_dmov_box {
	__le32 cmd;
	__le32 src;
	__le32 dst;
	__le32 row_len;
	__le32 rows;
	__le32 row_offset;
};

/* Never round up: doing so writes/reads outside the mapped SG segment. */
static inline bool hero_dmov_valid_segment(u64 addr, u32 len)
{
	return len && !(addr & 3) && !(len % HERO_DMOV_ROW) &&
	       len <= HERO_DMOV_MAX_BYTES && addr <= 0xffffffffULL &&
	       addr + len - 1 <= 0xffffffffULL;
}

static inline bool hero_dmov_make_box(struct hero_dmov_box *box, u64 addr,
				      u32 len, bool read, bool last)
{
	u32 rows, cmd;

	if (!hero_dmov_valid_segment(addr, len))
		return false;
	rows = len / HERO_DMOV_ROW;
	cmd = 3 | (HERO_DMOV_CRCI << (read ? 3 : 7));
	if (last)
		cmd |= HERO_DMOV_CMD_LC;
	box->cmd = cpu_to_le32(cmd);
	box->src = cpu_to_le32(read ? HERO_DMOV_FIFO : (u32)addr);
	box->dst = cpu_to_le32(read ? (u32)addr : HERO_DMOV_FIFO);
	box->row_len = cpu_to_le32((HERO_DMOV_ROW << 16) | HERO_DMOV_ROW);
	box->rows = cpu_to_le32((rows << 16) | rows);
	box->row_offset = cpu_to_le32(read ? HERO_DMOV_ROW : HERO_DMOV_ROW << 16);
	return true;
}

#endif
