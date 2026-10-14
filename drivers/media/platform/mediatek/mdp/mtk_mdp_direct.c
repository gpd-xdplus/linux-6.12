// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT8173 MDP driven from the CPU for RGB formats, and for NV12 into RGB.
 *
 * The VPU firmware behind mtk-mdp programs the MDP for video formats only.
 * This path programs RDMA1 -> RSZ2 -> WROT1 itself, the same engines and
 * IOMMU ports the firmware uses, one horizontal tile at a time, triggered
 * through a single-shot MDP mutex and finished when RDMA goes idle.
 * Register sequences follow MediaTek's userspace MDP library
 * (DpEngine_RDMA/SCL/WROT, DpEngineMutex, DpPathConnection) for 32-bit
 * RGB in and out with the 6-tap scaler.
 *
 * The scaler runs between 2x down and any upscale. Rotation and flips are
 * done by WROT. Colour passes through untouched unless direct_csc is set,
 * in which case RDMA converts to BT.601 YUV and WROT converts back.
 *
 * An NV12M source (video for a display plane) is read as two planes and
 * converted to RGB by WROT with the source's BT.601/BT.709 matrix.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>

#include "mtk_mdp_core.h"
#include "mtk_mdp_direct.h"

#define MDP_RDMA1_PA			0x14002000
#define MDP_RSZ2_PA			0x14005000
#define MDP_WROT1_PA			0x14008000

/* MMSYS_CONFIG routing for RDMA1 -> RSZ2 -> WROT1 */
#define MMSYS_MDP_PRZ2_MOUT_EN		0x02c
#define MMSYS_MDP_PRZ2_SEL_IN		0x060
#define MMSYS_MDP_WROT1_SEL_IN		0x080
#define PRZ2_MOUT_TO_WROT1		BIT(1)
#define PRZ2_SEL_FROM_RDMA1		1
#define WROT1_SEL_FROM_PRZ2		1

#define MUTEX_INTEN			0x000
#define MUTEX_INTSTA			0x004
#define MUTEX_EN(n)			(0x020 + 0x20 * (n))
#define MUTEX_MOD(n)			(0x02c + 0x20 * (n))
#define MUTEX_SOF(n)			(0x030 + 0x20 * (n))
#define MUTEX_NUM			10
#define MUTEX_MOD_MDP			(BIT(1) | BIT(4) | BIT(9))

#define RDMA_EN				0x000
#define RDMA_RESET			0x008
#define RDMA_CON			0x020
#define RDMA_GMCIF_CON			0x028
#define RDMA_SRC_CON			0x030
#define RDMA_MF_BKGD_SIZE_IN_BYTE	0x060
#define RDMA_MF_SRC_SIZE		0x070
#define RDMA_MF_CLIP_SIZE		0x078
#define RDMA_MF_OFFSET_1		0x080
#define RDMA_SF_BKGD_SIZE_IN_BYTE	0x090
#define RDMA_SRC_END_0			0x100
#define RDMA_SRC_END_1			0x108
#define RDMA_SRC_END_2			0x110
#define RDMA_SRC_OFFSET_0		0x118
#define RDMA_SRC_OFFSET_1		0x120
#define RDMA_SRC_OFFSET_2		0x128
#define RDMA_TRANSFORM_0		0x200
#define RDMA_DMABUF_CON_0		0x240
#define RDMA_ULTRA_TH_HIGH_CON_0	0x248
#define RDMA_ULTRA_TH_LOW_CON_0		0x250
#define RDMA_DMABUF_CON_1		0x258
#define RDMA_ULTRA_TH_HIGH_CON_1	0x260
#define RDMA_ULTRA_TH_LOW_CON_1		0x268
#define RDMA_DMABUF_CON_2		0x270
#define RDMA_MON_STA_1			0x408
#define RDMA_SRC_BASE_0			0xf00
#define RDMA_SRC_BASE_1			0xf08
#define RDMA_SRC_BASE_2			0xf10

#define RSZ_ENABLE			0x000
#define RSZ_CONTROL			0x004
#define RSZ_INPUT_IMAGE			0x00c
#define RSZ_OUTPUT_IMAGE		0x010
#define RSZ_HORI_STEP			0x014
#define RSZ_VERT_STEP			0x018
#define RSZ_LUMA_H_INT			0x01c
#define RSZ_LUMA_H_SUB			0x020
#define RSZ_LUMA_V_INT			0x024
#define RSZ_LUMA_V_SUB			0x028
#define RSZ_CHROMA_H_INT		0x02c
#define RSZ_CHROMA_H_SUB		0x030
#define RSZ_CHROMA_V_INT		0x034
#define RSZ_CHROMA_V_SUB		0x038

#define VIDO_CTRL			0x000
#define VIDO_DMA_PERF			0x004
#define VIDO_MAIN_BUF_SIZE		0x008
#define VIDO_SOFT_RST			0x010
#define VIDO_SOFT_RST_STAT		0x014
#define VIDO_CROP_OFST			0x020
#define VIDO_TAR_SIZE			0x024
#define VIDO_OFST_ADDR			0x02c
#define VIDO_STRIDE			0x030
#define VIDO_OFST_ADDR_C		0x038
#define VIDO_STRIDE_C			0x03c
#define VIDO_DITHER			0x054
#define VIDO_OFST_ADDR_V		0x068
#define VIDO_STRIDE_V			0x06c
#define VIDO_RSV_1			0x070
#define VIDO_DMA_PREULTRA		0x074
#define VIDO_IN_SIZE			0x078
#define VIDO_ROT_EN			0x07c
#define VIDO_MAT_CTRL			0x084
#define VIDO_BASE_ADDR			0xf00
#define VIDO_BASE_ADDR_C		0xf04
#define VIDO_BASE_ADDR_V		0xf08

/* MediaTek colour code for 32-bit RGBA: packed, one plane, 32 bpp */
#define DP_COLOR_RGBA8888		0x1002002
#define DP_COLOR_FMT(c)			((c) & 0x1f)
/* RDMA source control for linear NV12: format 12, 4:2:0 read mode */
#define RDMA_SRC_CON_NV12		(0x80000 | 0x400 | 0xc)
/* WROT YUV-to-RGB matrices, by source profile */
#define WROT_MAT_BT601			6
#define WROT_MAT_BT709			7
#define WROT_MAT_JPEG			4
/* RDMA input tile limit for a 4:2:0 source, with the scaler's below it */
#define RDMA_TILE_IN_NV12		512

#define RSZ_UNIT			0x8000
#define WROT_TILE_W			480
#define WROT_TILE_W_ROT			256
#define MDP_MAX_DIM			8191

static int direct_mutex = 7;
module_param(direct_mutex, int, 0644);
MODULE_PARM_DESC(direct_mutex, "MDP mutex used by the direct RGB path (5-9)");

static bool direct_csc;
module_param(direct_csc, bool, 0644);
MODULE_PARM_DESC(direct_csc, "Route RGB through BT.601 YUV inside the MDP");

static unsigned int direct_tile_us;
module_param(direct_tile_us, uint, 0644);
MODULE_PARM_DESC(direct_tile_us, "Fixed wait per tile instead of polling RDMA idle");

/* Fallback without the GCE event: reprogramming WROT mid-drain wedges the path. */
static unsigned int direct_drain_us = 500;
module_param(direct_drain_us, uint, 0644);
MODULE_PARM_DESC(direct_drain_us, "Wait after RDMA idle for WROT to finish, without the GCE event");

/* GCE sync tokens latch hardware events; the CPU reads and clears them by id. */
#define GCE_SYNC_TOKEN_ID		0x060
#define GCE_SYNC_TOKEN_VAL		0x064
#define GCE_SYNC_TOKEN_UPD		0x068
#define GCE_EVENT_MDP_WROT1_W_EOF	36

static bool direct_gce = true;
module_param(direct_gce, bool, 0644);
MODULE_PARM_DESC(direct_gce, "End each tile on the WROT1 write-done GCE event");

static unsigned int direct_timeout_us = 50000;
module_param(direct_timeout_us, uint, 0644);
MODULE_PARM_DESC(direct_timeout_us, "Per-tile completion timeout");

static bool direct_debug;
module_param(direct_debug, bool, 0644);
MODULE_PARM_DESC(direct_debug, "Log the frame and tile geometry");

struct mtk_mdp_direct {
	struct device	*dev;
	void __iomem	*rdma;
	void __iomem	*rsz;
	void __iomem	*wrot;
	void __iomem	*mmsys;
	void __iomem	*mutex;
	void __iomem	*gce;
	struct clk	*gce_clk;
};

struct mdp_direct_job {
	u32 src;		/* IOVA of the first source pixel */
	u32 src_end;
	u32 src_pitch;
	bool nv12;		/* NV12 source: chroma plane below, WROT matrix */
	u32 src_uv;
	u32 src_uv_end;
	u32 uv_pitch;
	u32 mat;
	u32 in_w, in_h;
	u32 dst;		/* IOVA of the destination rectangle */
	u32 dst_pitch;
	u32 w, h;		/* scaler output, before rotation */
	u32 rot;
	bool flip;
	u32 step_x, step_y;
	u32 rsz_ctrl;
};

static inline void mdp_wr(void __iomem *base, u32 off, u32 val, u32 mask)
{
	if (mask != 0xffffffff)
		val = (readl(base + off) & ~mask) | (val & mask);
	writel(val, base + off);
}

bool mtk_mdp_direct_fmt(const struct mtk_mdp_fmt *fmt)
{
	return fmt && (fmt->flags & MTK_MDP_FMT_FLAG_DIRECT);
}

bool mtk_mdp_direct_job(struct mtk_mdp_ctx *ctx)
{
	return mtk_mdp_direct_fmt(ctx->s_frame.fmt) ||
	       mtk_mdp_direct_fmt(ctx->d_frame.fmt);
}

/* 6-tap scaler step and filter table index for one axis. */
static int mdp_rsz_axis(u32 in, u32 out, bool vert, u32 *step, u32 *ctrl)
{
	static const u32 thr[] = { 0x8001, 0x8e39, 0xa001, 0xb6dc, 0xd556,
				   0xe8bb, 0x10001 };
	static const u8 tbl_h[] = { 0x1b, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19,
				    0x1a };
	static const u8 tbl_v[] = { 0x36, 0x28, 0x2a, 0x2c, 0x2e, 0x30, 0x32,
				    0x34 };
	u32 r, i;

	/* Below 2x down the library switches to other filters, not ported. */
	if (out < 2 || (out - 1) * 2 < in)
		return -ERANGE;

	if (in == out)
		r = RSZ_UNIT;
	else
		r = div_u64((u64)(in - 1) * 2 * RSZ_UNIT + (out - 1),
			    2 * (out - 1));

	for (i = 0; i < ARRAY_SIZE(thr); i++)
		if (r < thr[i])
			break;

	*step = r;
	*ctrl |= vert ? (u32)tbl_v[i] << 20 : (u32)tbl_h[i] << 16;
	*ctrl |= (in < out) ? BIT(4) : 0;
	return 0;
}

/* WROT line-buffer split for a tile of width h, as the library sizes it. */
static u32 mdp_wrot_main_buf(u32 h)
{
	const u32 budget = 0x2000;
	u32 step, cand;

	step = (budget / (2 * h)) * 2;
	if (!step)
		return (h << 16) | (4 << 8);
	cand = DIV_ROUND_UP(h, DIV_ROUND_UP(h, step) * 4) * 4;
	if (h < cand)
		cand = DIV_ROUND_UP(h, 4) * 4;
	cand = min(cand, 0x20u);
	while (cand > 4 && DIV_ROUND_UP(h, cand) * cand * cand > budget)
		cand -= 4;
	return (h << 16) | (cand << 8);
}

/* Offset of the first written byte of a tile; reversed writes end-1. */
static u32 mdp_wrot_tile_addr(const struct mdp_direct_job *j, u32 x0)
{
	const u32 bpp = 4, p = j->dst_pitch, w = j->w, h = j->h;

	switch (j->rot) {
	case 90:
		return j->flip ? p * x0 : h * bpp + p * x0 - 1;
	case 180:
		return j->flip ? (h - 1) * p + bpp * x0 :
				 (w - x0) * bpp + (h - 1) * p - 1;
	case 270:
		return j->flip ? h * bpp + (w - x0 - 1) * p - 1 :
				 (w - x0 - 1) * p;
	default:
		return j->flip ? (w - x0) * bpp - 1 : bpp * x0;
	}
}

static void mdp_direct_reset(struct mtk_mdp_direct *d)
{
	u32 v;

	writel(1, d->rdma + RDMA_RESET);
	if (readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v, v & BIT(8), 2,
			       2000))
		dev_warn(d->dev, "RDMA1 reset not idle: %08x\n", v);
	writel(0, d->rdma + RDMA_RESET);

	mdp_wr(d->rsz, RSZ_ENABLE, BIT(16), BIT(16));
	mdp_wr(d->rsz, RSZ_ENABLE, 0, BIT(16));
	mdp_wr(d->rsz, RSZ_ENABLE, 1, 1);

	writel(1, d->wrot + VIDO_SOFT_RST);
	readl_poll_timeout(d->wrot + VIDO_SOFT_RST_STAT, v, v & 1, 2, 200);
	writel(0, d->wrot + VIDO_SOFT_RST);
	if (readl_poll_timeout(d->wrot + VIDO_SOFT_RST_STAT, v, !(v & 1), 2,
			       2000))
		dev_warn(d->dev, "WROT1 reset stuck: %08x\n", v);
}

static void mdp_direct_frame(struct mtk_mdp_direct *d,
			     const struct mdp_direct_job *j)
{
	u32 fmt = DP_COLOR_FMT(DP_COLOR_RGBA8888);
	u32 rot_enc = (j->rot / 90) << 20;

	/* RDMA1: linear source, no UFO, no block mode. */
	mdp_wr(d->rdma, RDMA_DMABUF_CON_2, 0, 0x7);
	mdp_wr(d->rdma, RDMA_GMCIF_CON, 0x10071, 0x30071);
	mdp_wr(d->rdma, RDMA_SRC_CON,
	       j->nv12 ? RDMA_SRC_CON_NV12 : 0x80000 | 0x600 | fmt, 0x3c8fe0f);
	writel(j->src, d->rdma + RDMA_SRC_BASE_0);
	writel(j->nv12 ? j->src_uv : 0, d->rdma + RDMA_SRC_BASE_1);
	writel(0, d->rdma + RDMA_SRC_BASE_2);
	writel(j->src_end, d->rdma + RDMA_SRC_END_0);
	writel(j->nv12 ? j->src_uv_end : 0, d->rdma + RDMA_SRC_END_1);
	writel(0, d->rdma + RDMA_SRC_END_2);
	mdp_wr(d->rdma, RDMA_MF_BKGD_SIZE_IN_BYTE, j->src_pitch, 0x1fffff);
	mdp_wr(d->rdma, RDMA_SF_BKGD_SIZE_IN_BYTE, j->nv12 ? j->uv_pitch : 0,
	       0x1fffff);
	/* RGB to BT.601 YUV is table 2 with the transform bit; YUV reads raw. */
	mdp_wr(d->rdma, RDMA_TRANSFORM_0,
	       direct_csc && !j->nv12 ? (BIT(16) | (2 << 24)) : 0, 0xf110000);
	writel(0x8080808, d->rdma + RDMA_ULTRA_TH_HIGH_CON_0);
	writel(0x4040404, d->rdma + RDMA_DMABUF_CON_1);
	writel(0x4040404, d->rdma + RDMA_ULTRA_TH_LOW_CON_1);
	mdp_wr(d->rdma, RDMA_DMABUF_CON_0, 0x7000024, 0x700007f);
	mdp_wr(d->rdma, RDMA_ULTRA_TH_LOW_CON_0, 0x3000013, 0x700003f);
	mdp_wr(d->rdma, RDMA_ULTRA_TH_HIGH_CON_1, 0x3000013, 0x700001f);

	/* RSZ2 */
	mdp_wr(d->rsz, RSZ_HORI_STEP, j->step_x, 0x7fffff);
	mdp_wr(d->rsz, RSZ_VERT_STEP, j->step_y, 0x7fffff);
	mdp_wr(d->rsz, RSZ_CONTROL, j->rsz_ctrl, 0x7ff1df3);

	/*
	 * WROT1: 32-bit RGB out, rotation and flip in CTRL. Its converter
	 * writes B, G, R; the swap bit restores R, G, B for a YUV source.
	 */
	mdp_wr(d->wrot, VIDO_CTRL,
	       0x4000 | rot_enc | (j->flip ? BIT(24) : 0) | BIT(31) |
	       BIT(29) | 0x1000 | (j->nv12 ? BIT(8) : 0) | fmt, 0xf131510f);
	mdp_wr(d->wrot, VIDO_DMA_PREULTRA, 0x6005c, 0xffffff);
	mdp_wr(d->wrot, VIDO_STRIDE, j->dst_pitch, 0xffff);
	mdp_wr(d->wrot, VIDO_STRIDE_C, 0, 0xffff);
	mdp_wr(d->wrot, VIDO_STRIDE_V, 0, 0xffff);
	mdp_wr(d->wrot, VIDO_DMA_PERF, 0x7000000, 0x1f000000);
	/* YUV to RGB: matrix by source profile; bit 0 enables it. */
	mdp_wr(d->wrot, VIDO_MAT_CTRL,
	       j->nv12 ? (1 | (j->mat << 4)) :
	       direct_csc ? (1 | (WROT_MAT_BT601 << 4)) : 0, 0xf3);
	mdp_wr(d->wrot, VIDO_DITHER, 0xff000000, 0xff000000);
	mdp_wr(d->wrot, VIDO_RSV_1, BIT(31), BIT(31));
	writel(j->dst, d->wrot + VIDO_BASE_ADDR);
	writel(0, d->wrot + VIDO_BASE_ADDR_C);
	writel(0, d->wrot + VIDO_BASE_ADDR_V);
}

static void mdp_direct_tile(struct mtk_mdp_direct *d,
			    const struct mdp_direct_job *j, u32 o0, u32 o1)
{
	u64 pos0 = (u64)o0 * j->step_x, pos1 = (u64)o1 * j->step_x;
	u32 i0, i1, ofs, xint, xsub, tw = o1 - o0 + 1, iw;

	/* Input columns the 6-tap filter needs for outputs o0..o1. */
	i0 = pos0 < 2 * RSZ_UNIT ? 0 : div_u64(pos0, RSZ_UNIT) - 2;
	pos1 += 3 * RSZ_UNIT;
	i1 = pos1 <= (u64)(j->in_w - 1) * RSZ_UNIT ?
		div_u64(pos1, RSZ_UNIT) : j->in_w - 1;
	/* 4:2:0 chroma: an input tile starts on an even column, even wide. */
	if (j->nv12) {
		i0 &= ~1U;
		i1 = min(i1 | 1, j->in_w - 1);
	}
	ofs = pos0 - (u64)i0 * RSZ_UNIT;
	xint = ofs / RSZ_UNIT;
	xsub = ofs % RSZ_UNIT;
	iw = i1 - i0 + 1;

	if (direct_debug)
		dev_info(d->dev, "tile out %u-%u in %u-%u int %u sub %u\n",
			 o0, o1, i0, i1, xint, xsub);

	/* WROT1 */
	mdp_wr(d->wrot, VIDO_OFST_ADDR, mdp_wrot_tile_addr(j, o0), 0xfffffff);
	mdp_wr(d->wrot, VIDO_OFST_ADDR_C, 0, 0xfffffff);
	mdp_wr(d->wrot, VIDO_OFST_ADDR_V, 0, 0xfffffff);
	mdp_wr(d->wrot, VIDO_IN_SIZE, tw | j->h << 16, 0x1fff1fff);
	mdp_wr(d->wrot, VIDO_TAR_SIZE, tw | j->h << 16, 0x1fff1fff);
	mdp_wr(d->wrot, VIDO_CROP_OFST, 0, 0x1fff1fff);
	mdp_wr(d->wrot, VIDO_MAIN_BUF_SIZE, mdp_wrot_main_buf(tw), 0x1fff7f00);
	mdp_wr(d->wrot, VIDO_ROT_EN, 1, 1);

	/* RSZ2: bit 31 of the input word mirrors the last input column. */
	mdp_wr(d->rsz, RSZ_INPUT_IMAGE, iw | j->in_h << 16 | (i1 & 1) << 31,
	       0xdfff1fff);
	mdp_wr(d->rsz, RSZ_LUMA_H_INT, xint, 0x1fff);
	mdp_wr(d->rsz, RSZ_LUMA_H_SUB, xsub, 0x1fffff);
	mdp_wr(d->rsz, RSZ_LUMA_V_INT, 0, 0x1fff);
	mdp_wr(d->rsz, RSZ_LUMA_V_SUB, 0, 0x1fffff);
	mdp_wr(d->rsz, RSZ_CHROMA_H_INT, xint, 0x1fff);
	mdp_wr(d->rsz, RSZ_CHROMA_H_SUB, xsub, 0x1fffff);
	mdp_wr(d->rsz, RSZ_CHROMA_V_INT, 0, 0x1fff);
	mdp_wr(d->rsz, RSZ_CHROMA_V_SUB, 0, 0x1fffff);
	mdp_wr(d->rsz, RSZ_OUTPUT_IMAGE,
	       tw | j->h << 16 | (o1 < j->w - 1 ? BIT(31) : 0), 0x9fff1fff);

	/* RDMA1 */
	mdp_wr(d->rdma, RDMA_EN, 1, 1);
	mdp_wr(d->rdma, RDMA_CON, 0x1010, 0x1110);
	/* NV12: one byte of luma and one CbCr byte per column. */
	writel(j->nv12 ? i0 : i0 * 4, d->rdma + RDMA_SRC_OFFSET_0);
	writel(j->nv12 ? i0 : 0, d->rdma + RDMA_SRC_OFFSET_1);
	writel(j->nv12 ? i0 : 0, d->rdma + RDMA_SRC_OFFSET_2);
	mdp_wr(d->rdma, RDMA_MF_SRC_SIZE, iw | j->in_h << 16, 0x1fff1fff);
	mdp_wr(d->rdma, RDMA_MF_CLIP_SIZE, iw | j->in_h << 16, 0x1fff1fff);
	mdp_wr(d->rdma, RDMA_MF_OFFSET_1, 0, 0x3f001f);
}

static void mdp_direct_dump(struct mtk_mdp_direct *d, int id)
{
	dev_err(d->dev,
		"mutex inten %08x intsta %08x en %08x mod %08x sof %08x\n",
		readl(d->mutex + MUTEX_INTEN), readl(d->mutex + MUTEX_INTSTA),
		readl(d->mutex + MUTEX_EN(id)), readl(d->mutex + MUTEX_MOD(id)),
		readl(d->mutex + MUTEX_SOF(id)));
	dev_err(d->dev, "rdma en %08x mon %08x %08x %08x %08x\n",
		readl(d->rdma + RDMA_EN), readl(d->rdma + 0x400),
		readl(d->rdma + 0x404), readl(d->rdma + 0x408),
		readl(d->rdma + 0x40c));
	dev_err(d->dev, "rsz en %08x ctl %08x in %08x out %08x\n",
		readl(d->rsz + RSZ_ENABLE), readl(d->rsz + RSZ_CONTROL),
		readl(d->rsz + RSZ_INPUT_IMAGE),
		readl(d->rsz + RSZ_OUTPUT_IMAGE));
	dev_err(d->dev, "wrot ctl %08x rot_en %08x in %08x tar %08x\n",
		readl(d->wrot + VIDO_CTRL), readl(d->wrot + VIDO_ROT_EN),
		readl(d->wrot + VIDO_IN_SIZE), readl(d->wrot + VIDO_TAR_SIZE));
	dev_err(d->dev, "mmsys prz2 mout %08x sel %08x wrot1 sel %08x\n",
		readl(d->mmsys + MMSYS_MDP_PRZ2_MOUT_EN),
		readl(d->mmsys + MMSYS_MDP_PRZ2_SEL_IN),
		readl(d->mmsys + MMSYS_MDP_WROT1_SEL_IN));
}

/* The mutex raises no EOF for MDP mods here; RDMA idle marks the tile. */
static int mdp_direct_kick(struct mtk_mdp_direct *d, int id)
{
	u32 v;
	int ret = 0;

	if (d->gce && direct_gce) {
		writel(GCE_EVENT_MDP_WROT1_W_EOF, d->gce + GCE_SYNC_TOKEN_UPD);
		writel(1, d->mutex + MUTEX_EN(id));
		writel(GCE_EVENT_MDP_WROT1_W_EOF, d->gce + GCE_SYNC_TOKEN_ID);
		ret = readl_poll_timeout(d->gce + GCE_SYNC_TOKEN_VAL, v, v & 1,
					 10, direct_timeout_us);
	} else if (direct_tile_us) {
		writel(1, d->mutex + MUTEX_EN(id));
		usleep_range(direct_tile_us, direct_tile_us + 50);
	} else {
		writel(1, d->mutex + MUTEX_EN(id));
		readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v, !(v & BIT(8)),
				   0, 200);
		ret = readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v,
					 v & BIT(8), 20, direct_timeout_us);
		/* WROT drains the last few scaled lines after RDMA stops. */
		if (!ret)
			udelay(direct_drain_us);
	}
	if (ret)
		mdp_direct_dump(d, id);

	writel(0, d->mutex + MUTEX_EN(id));
	mdp_wr(d->rdma, RDMA_EN, 0, 1);
	mdp_wr(d->wrot, VIDO_ROT_EN, 0, 1);
	return ret;
}

static int mdp_direct_setup(struct mtk_mdp_ctx *ctx, struct mdp_direct_job *j)
{
	struct mtk_mdp_frame *s = &ctx->s_frame, *t = &ctx->d_frame;
	struct device *dev = &ctx->mdp_dev->pdev->dev;
	dma_addr_t src, dst;
	int ret;

	j->nv12 = s->fmt->pixelformat == V4L2_PIX_FMT_NV12M &&
		  mtk_mdp_direct_fmt(t->fmt);
	if ((!mtk_mdp_direct_fmt(s->fmt) && !j->nv12) ||
	    !mtk_mdp_direct_fmt(t->fmt)) {
		dev_err(dev, "direct path needs RGB, or NV12 into RGB\n");
		return -EINVAL;
	}

	j->rot = ctx->rotation;
	j->flip = ctx->hflip;
	if (ctx->vflip) {
		j->rot = (j->rot + 180) % 360;
		j->flip = !j->flip;
	}

	j->in_w = s->crop.width;
	j->in_h = s->crop.height;
	j->src_pitch = s->pitch[0];
	if (j->nv12) {
		dma_addr_t uv;

		if ((s->crop.left | s->crop.top | s->crop.width |
		     s->crop.height) & 1) {
			dev_err(dev, "direct path needs an even NV12 crop\n");
			return -EINVAL;
		}
		src = s->addr.addr[0] + s->crop.top * s->pitch[0] + s->crop.left;
		uv = s->addr.addr[1] + (s->crop.top / 2) * s->pitch[1] +
		     s->crop.left;
		if (upper_32_bits(uv) ||
		    upper_32_bits(s->addr.addr[1] + s->pitch[1] * s->height / 2)) {
			dev_err(dev, "direct path needs 32-bit IOVAs\n");
			return -EINVAL;
		}
		j->src_uv = lower_32_bits(uv);
		j->src_uv_end = lower_32_bits(s->addr.addr[1] +
					      s->pitch[1] * s->height / 2);
		j->uv_pitch = s->pitch[1];
		/* No full-range BT.709 matrix exists: limited BT.709 stands in. */
		if (ctx->colorspace == V4L2_COLORSPACE_REC709 ||
		    ctx->ycbcr_enc == V4L2_YCBCR_ENC_709)
			j->mat = WROT_MAT_BT709;
		else if (ctx->quant == V4L2_QUANTIZATION_FULL_RANGE)
			j->mat = WROT_MAT_JPEG;
		else
			j->mat = WROT_MAT_BT601;
	} else {
		src = s->addr.addr[0] + s->crop.top * s->pitch[0] +
		      s->crop.left * 4;
	}
	j->src_end = s->addr.addr[0] + s->pitch[0] * s->height;

	j->dst_pitch = t->pitch[0];
	dst = t->addr.addr[0] + t->crop.top * t->pitch[0] + t->crop.left * 4;
	if (j->rot == 90 || j->rot == 270) {
		j->w = t->crop.height;
		j->h = t->crop.width;
	} else {
		j->w = t->crop.width;
		j->h = t->crop.height;
	}

	if (upper_32_bits(src) || upper_32_bits(dst) ||
	    upper_32_bits(s->addr.addr[0] + s->pitch[0] * s->height)) {
		dev_err(dev, "direct path needs 32-bit IOVAs\n");
		return -EINVAL;
	}
	j->src = lower_32_bits(src);
	j->dst = lower_32_bits(dst);

	if (!j->in_w || !j->in_h || j->in_w > MDP_MAX_DIM ||
	    j->in_h > MDP_MAX_DIM || j->w > MDP_MAX_DIM || j->h > MDP_MAX_DIM ||
	    j->dst_pitch > 0xffff || j->src_pitch > 0x1fffff ||
	    j->dst_pitch & 3 || (!j->nv12 && j->src_pitch & 3)) {
		dev_err(dev, "direct path geometry out of range\n");
		return -EINVAL;
	}

	j->rsz_ctrl = BIT(0) | BIT(1);
	ret = mdp_rsz_axis(j->in_w, j->w, false, &j->step_x, &j->rsz_ctrl);
	if (!ret)
		ret = mdp_rsz_axis(j->in_h, j->h, true, &j->step_y,
				   &j->rsz_ctrl);
	if (ret) {
		dev_err(dev, "direct path scales at most 2x down: %ux%u to %ux%u\n",
			j->in_w, j->in_h, j->w, j->h);
		return ret;
	}

	if (direct_debug)
		dev_info(dev, "direct %ux%u -> %ux%u rot %u flip %d step %x/%x ctl %x\n",
			 j->in_w, j->in_h, j->w, j->h, j->rot, j->flip,
			 j->step_x, j->step_y, j->rsz_ctrl);
	return 0;
}

int mtk_mdp_direct_process(struct mtk_mdp_ctx *ctx)
{
	struct mtk_mdp_direct *d = ctx->mdp_dev->direct;
	struct mdp_direct_job j = { };
	u32 mout, sel_rsz, sel_wrot, mod, sof, limit, n, k, x0, x1;
	int id = direct_mutex, ret, i;

	if (!d)
		return -ENODEV;
	if (id < 5 || id >= MUTEX_NUM)
		return -EINVAL;

	ret = mdp_direct_setup(ctx, &j);
	if (ret)
		return ret;
	/* The GCE clock runs only while the mailbox is busy. */
	if (d->gce && direct_gce && clk_prepare_enable(d->gce_clk))
		return -EIO;

	for (i = 0; i < MUTEX_NUM; i++) {
		if (i != id && (readl(d->mutex + MUTEX_MOD(i)) & MUTEX_MOD_MDP))
			dev_warn_once(d->dev, "mutex %d also holds MDP mods %08x\n",
				      i, readl(d->mutex + MUTEX_MOD(i)));
	}

	mout = readl(d->mmsys + MMSYS_MDP_PRZ2_MOUT_EN);
	sel_rsz = readl(d->mmsys + MMSYS_MDP_PRZ2_SEL_IN);
	sel_wrot = readl(d->mmsys + MMSYS_MDP_WROT1_SEL_IN);
	mod = readl(d->mutex + MUTEX_MOD(id));
	sof = readl(d->mutex + MUTEX_SOF(id));

	writel(PRZ2_SEL_FROM_RDMA1, d->mmsys + MMSYS_MDP_PRZ2_SEL_IN);
	writel(PRZ2_MOUT_TO_WROT1, d->mmsys + MMSYS_MDP_PRZ2_MOUT_EN);
	writel(WROT1_SEL_FROM_PRZ2, d->mmsys + MMSYS_MDP_WROT1_SEL_IN);
	writel(MUTEX_MOD_MDP, d->mutex + MUTEX_MOD(id));
	writel(0, d->mutex + MUTEX_SOF(id));

	mdp_direct_reset(d);
	mdp_direct_frame(d, &j);

	/* Tile edges on 16-pixel boundaries, each within the WROT limit. */
	limit = (j.rot == 90 || j.rot == 270) ? WROT_TILE_W_ROT : WROT_TILE_W;
	n = DIV_ROUND_UP(j.w, limit - 16);
	/* NV12 also caps each tile's input width (plus the filter's margin). */
	if (j.nv12)
		n = max(n, DIV_ROUND_UP(j.in_w, RDMA_TILE_IN_NV12 - 32));
	for (k = 0; k < n && !ret; k++) {
		x0 = round_down(k * j.w / n, 16);
		x1 = (k + 1 == n) ? j.w - 1 : round_down((k + 1) * j.w / n, 16) - 1;
		mdp_direct_tile(d, &j, x0, x1);
		ret = mdp_direct_kick(d, id);
	}

	mdp_wr(d->rsz, RSZ_ENABLE, 0, 1);
	writel(mod, d->mutex + MUTEX_MOD(id));
	writel(sof, d->mutex + MUTEX_SOF(id));
	writel(sel_rsz, d->mmsys + MMSYS_MDP_PRZ2_SEL_IN);
	writel(mout, d->mmsys + MMSYS_MDP_PRZ2_MOUT_EN);
	writel(sel_wrot, d->mmsys + MMSYS_MDP_WROT1_SEL_IN);

	if (ret)
		mdp_direct_reset(d);
	if (d->gce && direct_gce)
		clk_disable_unprepare(d->gce_clk);
	return ret;
}

static void __iomem *mdp_direct_map_compat(struct device *dev,
					   const char *compat)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_find_compatible_node(NULL, NULL, compat);
	if (!np)
		return NULL;
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return NULL;
	/* Owned by mmsys/mutex drivers; only MDP-private registers are used. */
	return devm_ioremap(dev, res.start, resource_size(&res));
}

int mtk_mdp_direct_init(struct mtk_mdp_dev *mdp)
{
	struct device *dev = &mdp->pdev->dev;
	struct mtk_mdp_direct *d;
	struct mtk_mdp_comp *comp;
	struct resource res;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	list_for_each_entry(comp, &mdp->comp_list, node) {
		void __iomem **slot;

		if (of_address_to_resource(comp->dev_node, 0, &res))
			continue;
		switch (res.start) {
		case MDP_RDMA1_PA:
			slot = &d->rdma;
			break;
		case MDP_RSZ2_PA:
			slot = &d->rsz;
			break;
		case MDP_WROT1_PA:
			slot = &d->wrot;
			break;
		default:
			continue;
		}
		*slot = devm_ioremap(dev, res.start, resource_size(&res));
	}

	d->mmsys = mdp_direct_map_compat(dev, "mediatek,mt8173-mmsys");
	d->mutex = mdp_direct_map_compat(dev, "mediatek,mt8173-disp-mutex");
	d->gce = mdp_direct_map_compat(dev, "mediatek,mt8173-gce");
	if (d->gce) {
		struct device_node *np = of_find_compatible_node(NULL, NULL,
								 "mediatek,mt8173-gce");

		d->gce_clk = np ? of_clk_get(np, 0) : ERR_PTR(-ENODEV);
		of_node_put(np);
		if (IS_ERR(d->gce_clk))
			d->gce = NULL;
	}

	if (!d->rdma || !d->rsz || !d->wrot || !d->mmsys || !d->mutex) {
		dev_warn(dev, "direct RGB path unavailable\n");
		devm_kfree(dev, d);
		return -ENODEV;
	}

	mdp->direct = d;
	dev_info(dev, "direct RGB path: RDMA1 -> RSZ2 -> WROT1\n");
	return 0;
}
