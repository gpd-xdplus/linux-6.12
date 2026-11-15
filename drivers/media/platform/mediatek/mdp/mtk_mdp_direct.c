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
 *
 * A decoder's UFO-compressed MT21C frame is read in block mode, with the
 * per-block length tables that follow each plane, and written out as NV12M
 * or YUV420M: the conversion the VPU firmware otherwise does. The register
 * program is the firmware's, read back from the engines after its jobs.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <soc/mediatek/smi.h>

#include "mtk_mdp_core.h"
#include "mtk_mdp_direct.h"

#define MDP_RDMA1_PA			0x14002000
#define MDP_RSZ2_PA			0x14005000
#define MDP_WROT1_PA			0x14008000
#define MDP_RDMA0_PA			0x14001000
#define MDP_RSZ0_PA			0x14003000
#define MDP_WROT0_PA			0x14007000
#define SMI_LARB0_PA			0x14021000
#define SMI_LARB4_PA			0x14027000
#define SMI_LARB_OSTD(p)		(0x200 + 4 * (p))
#define SMI_LARB_OSTD_RESET		0x1f
#define SMI_LARB_MMU_EN			0xf00
#define LARB0_MDP_PORTS			(BIT(5) | BIT(7))	/* MDP_RDMA0, MDP_WROT0 */

/* MMSYS_CONFIG routing for RDMA1 -> RSZ2 -> WROT1 */
#define MMSYS_MDP_PRZ2_MOUT_EN		0x02c
#define MMSYS_SW0_RST_B			0x140	/* 0 resets: bit 4 RDMA1, 7 RSZ2, 12 WROT1 */
#define MMSYS_MDP_PRZ2_SEL_IN		0x060
#define MMSYS_MDP_WROT1_SEL_IN		0x080
#define PRZ2_MOUT_TO_WROT1		BIT(1)
#define PRZ2_SEL_FROM_RDMA1		1
#define WROT1_SEL_FROM_PRZ2		1
/* Pipe 0: RDMA0 -> PRZ0 -> MDP0 -> WROT0 */
#define MMSYS_MDP_RDMA0_MOUT_EN		0x020
#define MMSYS_MDP_PRZ0_MOUT_EN		0x024
#define MMSYS_MDP0_MOUT_EN		0x038
#define MMSYS_MDP_PRZ0_SEL_IN		0x058
#define MMSYS_MDP0_SEL_IN		0x06c
#define MMSYS_MDP_WROT0_SEL_IN		0x07c

#define MUTEX_INTEN			0x000
#define MUTEX_INTSTA			0x004
#define MUTEX_EN(n)			(0x020 + 0x20 * (n))
#define MUTEX_MOD(n)			(0x02c + 0x20 * (n))
#define MUTEX_SOF(n)			(0x030 + 0x20 * (n))
#define MUTEX_NUM			10
#define MUTEX_MOD_MDP			(BIT(1) | BIT(4) | BIT(9))
#define MUTEX_MOD_MDP0			(BIT(0) | BIT(2) | BIT(8))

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
/* Debug words: select (n << 8), read back at DBG_OUT. */
#define VIDO_DBG_SEL			0x018
#define VIDO_DBG_OUT			0x0d0
#define WROT_DBG_DONE			3	/* bit 5: tile written */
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
/* The same planes read a chroma line per luma line (format 13, 4:2:2) */
#define RDMA_SRC_CON_NV16		(0x80000 | 0x400 | 0xd)
/* WROT YUV-to-RGB matrices, by source profile */
#define WROT_MAT_BT601			6
#define WROT_MAT_BT709			7
#define WROT_MAT_JPEG			4
/* RDMA input tile limit for a 4:2:0 source, with the scaler's below it */
#define RDMA_TILE_IN_NV12		512

/* RDMA block mode for UFO MT21C: 16x32 blocks, 4:2:0 */
#define RDMA_SRC_CON_MT21C		0x000a8e0c
#define RDMA_BLK_LINE_0			0x088
#define RDMA_BLK_LINE_1			0x0b8
#define RDMA_BLK_C0			0x0c0
#define RDMA_BLK_BUF_0			0x0d0
#define RDMA_BLK_C1			0x0d8
#define RDMA_BLK_E0			0x0e0
#define RDMA_BLK_BUF_1			0x0e8
#define RDMA_UFO_OFFSET			0x148
#define RDMA_BLK_208			0x208
#define RDMA_BLK_218			0x218
#define RDMA_BLK_228			0x228
#define RDMA_BLK_238			0x238
#define RDMA_UFO_LEN_0			0xf20
#define RDMA_UFO_LEN_1			0xf28
/* WROT YUV outputs, and the firmware's tile width for them */
#define WROT_FMT_NV12			0xc
#define WROT_FMT_I420			0x8
#define WROT_FMT_YUYV			0x5	/* with the swap bit: YVYU */
#define WROT_TILE_W_YUV			320

#define RSZ_UNIT			0x8000
/* Coefficient tables of a 1:1 or enlarging axis */
#define RSZ_TBL_H_INTERP		0x1bU
#define RSZ_TBL_V_INTERP		0x36U
#define WROT_TILE_W			480
#define WROT_TILE_W_ROT			256
#define MDP_MAX_DIM			8191

static bool direct_blk = true;
module_param(direct_blk, bool, 0644);
MODULE_PARM_DESC(direct_blk, "Convert decoder MT21C frames here instead of in the VPU firmware");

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

static bool direct_dual = true;
module_param(direct_dual, bool, 0644);
MODULE_PARM_DESC(direct_dual, "Split YUV conversions across both MDP pipes");

/* RDMA RGB to YUV table for the packed output: 3 is BT.709 limited, as the
 * AVI InfoFrame says (2 is BT.601 limited, 0 and 8+ other or broken). */
static unsigned int direct_pack_mat = 3;
module_param(direct_pack_mat, uint, 0644);

static bool direct_dual_rgb = true;
module_param(direct_dual_rgb, bool, 0644);
MODULE_PARM_DESC(direct_dual_rgb, "Split RGB conversions across both MDP pipes too");

static int direct_mutex0 = 6;
module_param(direct_mutex0, int, 0644);
MODULE_PARM_DESC(direct_mutex0, "MDP mutex used by pipe 0 (5-9)");

static bool direct_wrot_poll = true;
module_param(direct_wrot_poll, bool, 0644);
MODULE_PARM_DESC(direct_wrot_poll, "End the drain on WROT's tile-done debug bit, capped at direct_drain_us");

static unsigned int direct_drain_waits, direct_drain_max_us;
module_param(direct_drain_waits, uint, 0444);
MODULE_PARM_DESC(direct_drain_waits, "Tiles WROT was still writing at RDMA idle");
module_param(direct_drain_max_us, uint, 0444);
MODULE_PARM_DESC(direct_drain_max_us, "Longest wait for WROT after RDMA idle");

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
	u32		rst;		/* this pipe's MMSYS_SW0_RST_B bits */
	struct mtk_mdp_direct *p0;	/* pipe 0 view: RDMA0 -> RSZ0 -> WROT0 */
	void __iomem	*larb0;
	void __iomem	*larb4;
};

/*
 * A packed 4K frame is written while the HDMI overlay on the same larbs reads
 * a 4K plane: unlimited, the MDP ports starve it and the sink shows short
 * green runs. One outstanding transaction each costs the MDP nothing.
 */
static unsigned int direct_pack_ostd = 1;
module_param(direct_pack_ostd, uint, 0644);
/* The same for the two read ports, which a 4K source keeps busier. */
static unsigned int direct_pack_ostd_rd = 1;
module_param(direct_pack_ostd_rd, uint, 0644);
/* Other jobs while a packed display is live (a packed job in the last 100 ms). */
static unsigned int direct_pack_rgb_ostd = 2;
module_param(direct_pack_rgb_ostd, uint, 0644);
static unsigned long mdp_pack_seen;

bool mtk_mdp_direct_packing(void)
{
	return mdp_pack_seen && time_before(jiffies, mdp_pack_seen + HZ / 5);
}
/* A packed pass that drops lines below 2x interpolates them, without the
 * shrinking filter: the two passes together still enlarge the picture. */
static bool direct_pack_interp = true;
module_param(direct_pack_interp, bool, 0644);

/* larb, port: MDP_RDMA0, MDP_WROT0 on larb0; MDP_RDMA1, MDP_WROT1 on larb4. */
static const u8 mdp_ostd_ports[][2] = { { 0, 5 }, { 0, 7 }, { 4, 4 }, { 4, 5 } };

static void mdp_direct_ostd(struct mtk_mdp_direct *d, u32 limit, u32 limit_rd)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mdp_ostd_ports); i++) {
		void __iomem *larb = mdp_ostd_ports[i][0] ? d->larb4 : d->larb0;
		u32 off = SMI_LARB_OSTD(mdp_ostd_ports[i][1]);

		if (!larb)
			continue;
		/* A read can come back 0 while the larb powers up: restore the
		 * reset value, never a read. */
		writel(i & 1 ? limit : limit_rd, larb + off);
	}
}

struct mdp_direct_job {
	u32 src;		/* IOVA of the first source pixel */
	u32 src_end;
	u32 src_pitch;
	bool nv12;		/* NV12 source: chroma plane below, WROT matrix */
	bool blk;		/* UFO MT21C source, block mode */
	u32 src_len, src_uv_len;	/* UFO length tables */
	u32 yuv;		/* WROT YUV format code; 0 writes RGB */
	bool pack;		/* packed 4:2:0 out: two passes of alternate lines */
	bool odd;		/* the pass writing the odd lines, with Cr */
	bool alt;		/* each pass reads every other source line */
	u32 src_line;		/* bytes of one source line, for the odd pass */
	u32 v_ofs, h_ofs;	/* odd pass: source phase, RSZ units */
	u32 bpp;		/* bytes a destination column */
	u32 dst_c, dst_v, dst_pitch_c;
	u32 src_uv;
	u32 crop_x, crop_y;	/* block mode: the visible rectangle's left/top */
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

static u32 mdp_direct_yuv_out(const struct mtk_mdp_fmt *fmt)
{
	switch (fmt->pixelformat) {
	case V4L2_PIX_FMT_NV12M:
		return WROT_FMT_NV12;
	case V4L2_PIX_FMT_YUV420M:
	case V4L2_PIX_FMT_YVU420M:
		return WROT_FMT_I420;
	default:
		return 0;
	}
}

static bool mdp_direct_blk_job(struct mtk_mdp_ctx *ctx)
{
	return direct_blk && ctx->s_frame.fmt->pixelformat == V4L2_PIX_FMT_MT21C &&
	       (mdp_direct_yuv_out(ctx->d_frame.fmt) ||
		(mtk_mdp_direct_fmt(ctx->d_frame.fmt) &&
		 ctx->d_frame.fmt->pixelformat != V4L2_PIX_FMT_MM21));
}

bool mtk_mdp_direct_job(struct mtk_mdp_ctx *ctx)
{
	return mtk_mdp_direct_fmt(ctx->s_frame.fmt) ||
	       mtk_mdp_direct_fmt(ctx->d_frame.fmt) || mdp_direct_blk_job(ctx);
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

/*
 * Of a packed frame's two passes, the one showing the lower source position:
 * the odd lines, or the even ones when WROT writes the lines bottom-up.
 */
static bool mdp_pack_lower(const struct mdp_direct_job *j)
{
	return j->odd != (j->rot == 180 || j->rot == 270);
}

/* Offset of the first written byte of a tile; reversed writes end-1. */
static u32 mdp_wrot_tile_addr(const struct mdp_direct_job *j, u32 x0)
{
	const u32 bpp = j->bpp, p = j->dst_pitch, w = j->w, h = j->h;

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
			       2000)) {
		/* wedged on bad input: the vendor's MMSYS soft reset of the pipe's engines */
		dev_warn(d->dev, "RDMA reset not idle: %08x, resetting from MMSYS\n", v);
		writel(~d->rst, d->mmsys + MMSYS_SW0_RST_B);
		writel(~0U, d->mmsys + MMSYS_SW0_RST_B);
	}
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

/* The firmware's frame program for UFO MT21C into NV12M/YUV420M. */
static void mdp_direct_frame_blk(struct mtk_mdp_direct *d,
				 const struct mdp_direct_job *j)
{
	mdp_wr(d->rdma, RDMA_DMABUF_CON_2, 0, 0x7);
	writel(0x370, d->rdma + RDMA_GMCIF_CON);
	writel(RDMA_SRC_CON_MT21C, d->rdma + RDMA_SRC_CON);
	writel(j->src, d->rdma + RDMA_SRC_BASE_0);
	writel(j->src_uv, d->rdma + RDMA_SRC_BASE_1);
	writel(0, d->rdma + RDMA_SRC_BASE_2);
	writel(j->src_end, d->rdma + RDMA_SRC_END_0);
	writel(j->src_uv_end, d->rdma + RDMA_SRC_END_1);
	writel(0, d->rdma + RDMA_SRC_END_2);
	writel(j->src_len, d->rdma + RDMA_UFO_LEN_0);
	writel(j->src_uv_len, d->rdma + RDMA_UFO_LEN_1);
	writel(j->src_pitch, d->rdma + RDMA_MF_BKGD_SIZE_IN_BYTE);
	writel(j->uv_pitch, d->rdma + RDMA_SF_BKGD_SIZE_IN_BYTE);
	writel(8, d->rdma + RDMA_BLK_C0);
	writel(8, d->rdma + RDMA_BLK_C1);
	writel(0x1200, d->rdma + RDMA_BLK_E0);
	writel(0x20000660, d->rdma + RDMA_TRANSFORM_0);
	writel(0x18060000, d->rdma + RDMA_BLK_208);
	writel(0x400, d->rdma + RDMA_BLK_218);
	writel(0x400, d->rdma + RDMA_BLK_228);
	writel(0x400, d->rdma + RDMA_BLK_238);
	writel(0x3000000, d->rdma + RDMA_DMABUF_CON_0);
	writel(0x3000000, d->rdma + RDMA_ULTRA_TH_LOW_CON_0);
	writel(0x3000000, d->rdma + RDMA_ULTRA_TH_HIGH_CON_1);
	writel(0, d->rdma + RDMA_ULTRA_TH_HIGH_CON_0);
	writel(0, d->rdma + RDMA_DMABUF_CON_1);
	writel(0, d->rdma + RDMA_ULTRA_TH_LOW_CON_1);

	mdp_wr(d->rsz, RSZ_HORI_STEP, j->step_x, 0x7fffff);
	mdp_wr(d->rsz, RSZ_VERT_STEP, j->step_y, 0x7fffff);
	mdp_wr(d->rsz, RSZ_CONTROL, j->rsz_ctrl, 0x7ff1df3);

	/* Packed or RGB out: WROT is programmed as for any such job. */
	if (!j->yuv)
		return;

	writel(0x1000 | j->yuv, d->wrot + VIDO_CTRL);
	writel(0x7000000, d->wrot + VIDO_DMA_PERF);
	writel(j->dst_pitch, d->wrot + VIDO_STRIDE);
	writel(j->dst_pitch_c, d->wrot + VIDO_STRIDE_C);
	writel(j->dst_pitch_c, d->wrot + VIDO_STRIDE_V);
	writel(0, d->wrot + VIDO_MAT_CTRL);
	writel(0xff000000, d->wrot + VIDO_DITHER);
	writel(BIT(31), d->wrot + VIDO_RSV_1);
	writel(j->dst, d->wrot + VIDO_BASE_ADDR);
	writel(j->dst_c, d->wrot + VIDO_BASE_ADDR_C);
	writel(j->yuv == WROT_FMT_NV12 ? 0 : j->dst_v, d->wrot + VIDO_BASE_ADDR_V);
}

static void mdp_direct_frame(struct mtk_mdp_direct *d,
			     const struct mdp_direct_job *j)
{
	u32 fmt = DP_COLOR_FMT(DP_COLOR_RGBA8888);
	u32 out = j->pack ? WROT_FMT_YUYV : fmt;
	u32 rot_enc = (j->rot / 90) << 20;
	bool csc = direct_csc || j->pack;

	if (j->blk) {
		mdp_direct_frame_blk(d, j);
		if (j->yuv)
			return;
		goto wrot;
	}

	/*
	 * RDMA1: linear source, no UFO, no block mode. Bit 14 is the red/blue
	 * order its RGB to YUV matrix needs.
	 */
	mdp_wr(d->rdma, RDMA_DMABUF_CON_2, 0, 0x7);
	mdp_wr(d->rdma, RDMA_GMCIF_CON, 0x10071, 0x30071);
	mdp_wr(d->rdma, RDMA_SRC_CON,
	       j->nv12 ? (j->alt ? RDMA_SRC_CON_NV16 : RDMA_SRC_CON_NV12) :
	       (0x80000 | 0x600 | fmt) ^ (j->pack ? BIT(14) : 0),
	       0x3c8fe0f);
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
	       csc && !j->nv12 ? (BIT(16) | (direct_pack_mat << 24)) : 0, 0xf110000);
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

wrot:
	/*
	 * WROT1: 32-bit RGB out, rotation and flip in CTRL. Its converter
	 * writes B, G, R; the swap bit restores R, G, B for a YUV source.
	 */
	/* Bits 31 and 29 pick the chroma sample down and across: a packed
	 * job sets only the one along its written lines. */
	mdp_wr(d->wrot, VIDO_CTRL,
	       0x4000 | rot_enc | (j->flip ? BIT(24) : 0) |
	       (!j->pack ? BIT(31) | BIT(29) :
		j->rot == 90 || j->rot == 270 ? BIT(29) : BIT(31)) | 0x1000 |
	       ((j->pack ? j->odd : j->nv12 || j->blk) ? BIT(8) : 0) | out,
	       0xf131510f);
	mdp_wr(d->wrot, VIDO_DMA_PREULTRA, 0x6005c, 0xffffff);
	mdp_wr(d->wrot, VIDO_STRIDE, j->dst_pitch, 0xffff);
	mdp_wr(d->wrot, VIDO_STRIDE_C, 0, 0xffff);
	mdp_wr(d->wrot, VIDO_STRIDE_V, 0, 0xffff);
	mdp_wr(d->wrot, VIDO_DMA_PERF, 0x7000000, 0x1f000000);
	/* YUV to RGB: matrix by source profile; bit 0 enables it. */
	mdp_wr(d->wrot, VIDO_MAT_CTRL,
	       j->pack ? 0 : j->nv12 || j->blk ? (1 | (j->mat << 4)) :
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
	u64 pos0 = (u64)o0 * j->step_x + (mdp_pack_lower(j) ? j->h_ofs : 0);
	u64 pos1 = (u64)o1 * j->step_x + (mdp_pack_lower(j) ? j->h_ofs : 0);
	u32 i0, i1, ofs, xint, xsub, tw = o1 - o0 + 1, iw;

	/* Input columns the 6-tap filter needs for outputs o0..o1. */
	i0 = pos0 < 2 * RSZ_UNIT ? 0 : div_u64(pos0, RSZ_UNIT) - 2;
	pos1 += 3 * RSZ_UNIT;
	i1 = pos1 <= (u64)(j->in_w - 1) * RSZ_UNIT ?
		div_u64(pos1, RSZ_UNIT) : j->in_w - 1;
	/* 4:2:0 chroma: an input tile starts on an even column, even wide. */
	if (j->nv12 || j->blk) {
		i0 &= ~1U;
		i1 = min(i1 | 1, j->in_w - 1);
	}
	/* Block mode crops only on the left: the clip runs to a block edge. */
	if (j->blk)
		i1 = min(ALIGN(j->crop_x + i1 + 1, 16) - j->crop_x, j->in_w) - 1;
	ofs = pos0 - (u64)i0 * RSZ_UNIT;
	xint = ofs / RSZ_UNIT;
	xsub = ofs % RSZ_UNIT;
	iw = i1 - i0 + 1;

	if (direct_debug)
		dev_info(d->dev, "tile out %u-%u in %u-%u int %u sub %u\n",
			 o0, o1, i0, i1, xint, xsub);

	/* WROT1 */
	if (j->yuv) {
		writel(o0, d->wrot + VIDO_OFST_ADDR);
		writel(j->yuv == WROT_FMT_NV12 ? o0 : o0 / 2, d->wrot + VIDO_OFST_ADDR_C);
		writel(j->yuv == WROT_FMT_NV12 ? o0 : o0 / 2, d->wrot + VIDO_OFST_ADDR_V);
		writel((tw << 16) | 0x3000, d->wrot + VIDO_MAIN_BUF_SIZE);
	} else {
		mdp_wr(d->wrot, VIDO_OFST_ADDR, mdp_wrot_tile_addr(j, o0), 0xfffffff);
		mdp_wr(d->wrot, VIDO_OFST_ADDR_C, 0, 0xfffffff);
		mdp_wr(d->wrot, VIDO_OFST_ADDR_V, 0, 0xfffffff);
		mdp_wr(d->wrot, VIDO_MAIN_BUF_SIZE, mdp_wrot_main_buf(tw), 0x1fff7f00);
	}
	mdp_wr(d->wrot, VIDO_IN_SIZE, tw | j->h << 16, 0x1fff1fff);
	mdp_wr(d->wrot, VIDO_TAR_SIZE, tw | j->h << 16, 0x1fff1fff);
	mdp_wr(d->wrot, VIDO_CROP_OFST, 0, 0x1fff1fff);
	mdp_wr(d->wrot, VIDO_ROT_EN, 1, 1);

	/* RSZ2: bit 31 of the input word mirrors the last input column. */
	mdp_wr(d->rsz, RSZ_INPUT_IMAGE, iw | j->in_h << 16 | (i1 & 1) << 31,
	       0xdfff1fff);
	mdp_wr(d->rsz, RSZ_LUMA_H_INT, xint, 0x1fff);
	mdp_wr(d->rsz, RSZ_LUMA_H_SUB, xsub, 0x1fffff);
	mdp_wr(d->rsz, RSZ_LUMA_V_INT, mdp_pack_lower(j) ? j->v_ofs / RSZ_UNIT : 0, 0x1fff);
	mdp_wr(d->rsz, RSZ_LUMA_V_SUB, mdp_pack_lower(j) ? j->v_ofs % RSZ_UNIT : 0, 0x1fffff);
	mdp_wr(d->rsz, RSZ_CHROMA_H_INT, xint, 0x1fff);
	mdp_wr(d->rsz, RSZ_CHROMA_H_SUB, xsub, 0x1fffff);
	mdp_wr(d->rsz, RSZ_CHROMA_V_INT, mdp_pack_lower(j) ? j->v_ofs / RSZ_UNIT : 0, 0x1fff);
	mdp_wr(d->rsz, RSZ_CHROMA_V_SUB, mdp_pack_lower(j) ? j->v_ofs % RSZ_UNIT : 0, 0x1fffff);
	mdp_wr(d->rsz, RSZ_OUTPUT_IMAGE,
	       tw | j->h << 16 | (o1 < j->w - 1 ? BIT(31) : 0), 0x9fff1fff);

	/* RDMA1 */
	if (j->blk) {
		/* Block columns: start on a 16-wide block, crop the rest; rows
		 * start on a 32-line block row, the remainder is cropped. */
		u32 x0 = j->crop_x + i0, xa = x0 & ~15U;
		u32 bw = ALIGN(j->crop_x + i1 + 1, 16) - xa, lw = ALIGN(bw, 64);
		u32 rows = j->crop_y / 32, yo = j->crop_y % 32;
		u32 ofs = xa * 32 + rows * j->src_pitch, ofs_c = xa * 16 + rows * j->uv_pitch;

		mdp_wr(d->rdma, RDMA_EN, 1, 1);
		writel(0x10, d->rdma + RDMA_CON);
		writel(ofs, d->rdma + RDMA_SRC_OFFSET_0);
		writel(ofs_c, d->rdma + RDMA_SRC_OFFSET_1);
		writel(ofs_c, d->rdma + RDMA_SRC_OFFSET_2);
		writel(ofs, d->rdma + RDMA_UFO_OFFSET);
		writel(bw | ALIGN(j->in_h + yo, 32) << 16, d->rdma + RDMA_MF_SRC_SIZE);
		writel(iw | j->in_h << 16, d->rdma + RDMA_MF_CLIP_SIZE);
		writel(yo << 16 | (x0 - xa), d->rdma + RDMA_MF_OFFSET_1);
		writel((bw / 2) << 16 | 0x200, d->rdma + RDMA_BLK_LINE_0);
		writel((bw / 2) << 16 | 0x100, d->rdma + RDMA_BLK_LINE_1);
		writel(lw << 16 | lw / 8, d->rdma + RDMA_BLK_BUF_0);
		writel((lw / 2) << 16 | lw / 16, d->rdma + RDMA_BLK_BUF_1);
		return;
	}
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

static u32 wrot_dbg(struct mtk_mdp_direct *d, u32 n)
{
	writel(n << 8, d->wrot + VIDO_DBG_SEL);
	return readl(d->wrot + VIDO_DBG_OUT);
}

/* WROT can still be writing after RDMA idle; reprogramming it then wedges the path. */
static void mdp_direct_drain(struct mtk_mdp_direct *d)
{
	u32 sel = readl(d->wrot + VIDO_DBG_SEL), us;
	ktime_t t0 = ktime_get(), end = ktime_add_us(t0, direct_drain_us);
	bool done = wrot_dbg(d, WROT_DBG_DONE) & BIT(5);

	if (!done) {
		direct_drain_waits++;
		do {
			udelay(2);
			done = wrot_dbg(d, WROT_DBG_DONE) & BIT(5);
		} while (!done && ktime_before(ktime_get(), end));
		us = ktime_us_delta(ktime_get(), t0);
		direct_drain_max_us = max(direct_drain_max_us, us);
	}
	writel(sel, d->wrot + VIDO_DBG_SEL);
	if (!done)
		dev_warn_ratelimited(d->dev, "WROT still busy after %u us drain\n",
				     direct_drain_us);
}

/* The mutex raises no EOF for MDP mods here; RDMA idle marks the tile. */
/* The write-done event fires before a multi-plane YUV write has drained. */
/* A YUV tile without the GCE event: start, then end on RDMA idle and the WROT drain. */
static void mdp_direct_start(struct mtk_mdp_direct *d, int id)
{
	writel(1, d->mutex + MUTEX_EN(id));
}

static int mdp_direct_finish(struct mtk_mdp_direct *d, int id)
{
	u32 v;
	int ret;

	readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v, !(v & BIT(8)), 0, 200);
	ret = readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v, v & BIT(8), 20,
				 direct_timeout_us);
	if (!ret && direct_wrot_poll)
		mdp_direct_drain(d);
	else if (!ret)
		udelay(direct_drain_us);
	if (ret)
		mdp_direct_dump(d, id);
	writel(0, d->mutex + MUTEX_EN(id));
	mdp_wr(d->rdma, RDMA_EN, 0, 1);
	mdp_wr(d->wrot, VIDO_ROT_EN, 0, 1);
	return ret;
}

static int mdp_direct_kick(struct mtk_mdp_direct *d, int id, bool use_gce)
{
	u32 v;
	int ret = 0;

	if (use_gce) {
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
		if (!ret && direct_wrot_poll)
			mdp_direct_drain(d);
		else if (!ret)
			udelay(direct_drain_us);
	}
	if (ret)
		mdp_direct_dump(d, id);

	writel(0, d->mutex + MUTEX_EN(id));
	mdp_wr(d->rdma, RDMA_EN, 0, 1);
	mdp_wr(d->wrot, VIDO_ROT_EN, 0, 1);
	return ret;
}

/* A decoder frame: whole MT21C planes in, same-size NV12M/YUV420M out. */
static int mdp_direct_setup_blk(struct mtk_mdp_ctx *ctx, struct mdp_direct_job *j,
				const struct mtk_mdp_frame *s)
{
	struct mtk_mdp_frame *t = &ctx->d_frame;
	struct device *dev = &ctx->mdp_dev->pdev->dev;
	u64 y = s->addr.addr[0], c = s->addr.addr[1];
	/* The length tables sit after planes padded to 64x64 blocks. */
	u32 ysz = ALIGN(s->pitch[0], 64) * ALIGN(s->height, 64);
	u32 csz = ALIGN(s->pitch[1], 64) * ALIGN(s->height, 64) / 2;
	int i, ret;

	u32 sw = s->crop.width, sh = s->crop.height, w = t->crop.width, h = t->crop.height;
	bool rgb;

	j->pack = t->fmt->pixelformat == MTK_MDP_PIX_FMT_HDMI420;
	/* RGB out: turned, flipped and placed as from any other source. */
	rgb = !j->pack && !mdp_direct_yuv_out(t->fmt);
	if (rgb) {
		j->rot = ctx->rotation;
		j->flip = ctx->hflip;
		if (ctx->vflip) {
			j->rot = (j->rot + 180) % 360;
			j->flip = !j->flip;
		}
		if (j->rot == 90 || j->rot == 270)
			swap(w, h);
	}
	if (j->pack && ((w | h | t->crop.left | t->crop.top | sw | sh) & 1)) {
		dev_err(dev, "packed 4:2:0 needs an even rectangle\n");
		return -EINVAL;
	}
	/* Each packed pass writes every other line, from at most twice as many. */
	if (j->pack) {
		h /= 2;
		if (h < 2 || sh > 2 * h) {
			dev_err(dev, "packed 4:2:0 from MT21C: %u lines into %u\n", sh, 2 * h);
			return -EINVAL;
		}
	}

	/* Odd sizes: the decoder's padding is converted too while the planes have room. */
	if (!j->pack && !rgb && ((w | h) & 1)) {
		u32 cw = ALIGN(w, 2), ch = ALIGN(h, 2);

		if (t->pitch[0] < cw || t->payload[0] < (unsigned long)t->pitch[0] * ch ||
		    (t->fmt->num_planes > 1 &&
		     t->payload[1] < (unsigned long)t->pitch[1] * ch / 2)) {
			cw = w & ~1U;
			ch = h & ~1U;
		}
		if (sw == w)
			sw = cw;
		if (sh == h)
			sh = ch;
		w = cw;
		h = ch;
	}
	/* Below the format's 16-pixel minimum the picture goes top-left, unscaled. */
	if (sw < 16 && w == 16)
		w = ALIGN(sw, 2);
	if (sh < 16 && h == 16)
		h = ALIGN(sh, 2);
	if (sw & 1 && sw + 1 == w)
		sw = w;
	if (sh & 1 && sh + 1 == h)
		sh = h;
	if ((sw | sh | w | (j->pack ? 0 : h)) & 1) {
		dev_err(dev, "direct MT21C scales even sizes only: %ux%u -> %ux%u\n",
			sw, sh, w, h);
		return -EINVAL;
	}
	if ((!j->pack && !rgb &&
	     (t->crop.left || t->crop.top || ctx->rotation || ctx->hflip || ctx->vflip)) ||
	    (j->pack && (ctx->rotation || ctx->hflip || ctx->vflip)) ||
	    (s->crop.left | s->crop.top) & 1) {
		dev_err(dev, "direct MT21C needs an even crop, no rotation\n");
		return -EINVAL;
	}
	for (i = 0; i < 3; i++)
		if (upper_32_bits(t->addr.addr[i]))
			return -EINVAL;
	if (upper_32_bits(y + ysz) || upper_32_bits(c + csz))
		return -EINVAL;

	j->blk = true;
	j->yuv = mdp_direct_yuv_out(t->fmt);
	j->src = lower_32_bits(y);
	j->src_uv = lower_32_bits(c);
	j->src_len = lower_32_bits(y + ysz);
	j->src_uv_len = lower_32_bits(c + csz);
	j->src_end = j->src_len;
	j->src_uv_end = j->src_uv_len;
	j->src_pitch = s->pitch[0] * 32;
	j->uv_pitch = s->pitch[1] * 16;
	j->in_w = sw;
	j->in_h = sh;
	j->crop_x = s->crop.left;
	j->crop_y = s->crop.top;
	j->w = w;
	j->h = h;
	j->dst = lower_32_bits(t->addr.addr[0]);
	j->dst_pitch = t->pitch[0];
	j->dst_pitch_c = t->pitch[1];
	if (j->pack) {
		j->yuv = 0;
		j->bpp = 2;
		j->dst += t->crop.top * t->pitch[0] + t->crop.left * j->bpp;
		j->dst_pitch = 2 * t->pitch[0];
		if (j->dst_pitch > 0xffff)
			return -EINVAL;
	} else if (rgb) {
		j->yuv = 0;
		j->bpp = 4;
		j->dst += t->crop.top * t->pitch[0] + t->crop.left * j->bpp;
		if (ctx->colorspace == V4L2_COLORSPACE_REC709 ||
		    ctx->ycbcr_enc == V4L2_YCBCR_ENC_709)
			j->mat = WROT_MAT_BT709;
		else if (ctx->quant == V4L2_QUANTIZATION_FULL_RANGE)
			j->mat = WROT_MAT_JPEG;
		else
			j->mat = WROT_MAT_BT601;
	} else if (t->fmt->pixelformat == V4L2_PIX_FMT_YVU420M) {
		j->dst_c = lower_32_bits(t->addr.addr[2]);
		j->dst_v = lower_32_bits(t->addr.addr[1]);
	} else {
		j->dst_c = lower_32_bits(t->addr.addr[1]);
		j->dst_v = lower_32_bits(t->addr.addr[2]);
	}

	j->rsz_ctrl = BIT(0) | BIT(1);
	ret = mdp_rsz_axis(j->in_w, j->w, false, &j->step_x, &j->rsz_ctrl);
	/* The two passes' lines together span the source: twice the frame's step. */
	if (!ret && j->pack)
		ret = mdp_rsz_axis(min(j->in_h, 2 * (j->h - 1)), j->h, true,
				   &j->step_y, &j->rsz_ctrl);
	else if (!ret)
		ret = mdp_rsz_axis(j->in_h, j->h, true, &j->step_y, &j->rsz_ctrl);
	if (ret) {
		dev_err(dev, "direct path scales at most 2x down: %ux%u -> %ux%u\n",
			j->in_w, j->in_h, j->w, j->h);
		return ret;
	}
	if (j->pack) {
		j->step_y = div_u64((u64)(j->in_h - 1) * 2 * RSZ_UNIT, 2 * j->h - 1);
		j->v_ofs = j->step_y / 2;
		if (direct_pack_interp && j->step_y > RSZ_UNIT)
			j->rsz_ctrl = (j->rsz_ctrl & ~(0x1fU << 21)) |
				      RSZ_TBL_V_INTERP << 20;
	}
	return 0;
}

static int mdp_direct_setup(struct mtk_mdp_ctx *ctx, struct mdp_direct_job *j)
{
	struct mtk_mdp_frame *s = &ctx->s_frame, *t = &ctx->d_frame;
	struct device *dev = &ctx->mdp_dev->pdev->dev;
	dma_addr_t src, dst;
	u32 th;
	int ret;

	j->nv12 = s->fmt->pixelformat == V4L2_PIX_FMT_NV12M &&
		  mtk_mdp_direct_fmt(t->fmt);
	if (mdp_direct_blk_job(ctx))
		return mdp_direct_setup_blk(ctx, j, s);
	j->pack = t->fmt->pixelformat == MTK_MDP_PIX_FMT_HDMI420;
	j->bpp = j->pack ? 2 : 4;
	if (j->pack && ((t->crop.height & 1) || (t->crop.top & 1) ||
			(t->crop.left & 1) || (t->crop.width & 1))) {
		dev_err(dev, "packed 4:2:0 needs an even rectangle\n");
		return -EINVAL;
	}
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
		/* A packed frame takes the source's YCbCr as it is. */
		if (j->pack && (j->mat != WROT_MAT_BT709 ||
				ctx->quant == V4L2_QUANTIZATION_FULL_RANGE)) {
			dev_err(dev, "packed 4:2:0 from YUV needs limited BT.709\n");
			return -EINVAL;
		}
		/* The decoder's own frame, when this buffer has one noted: a
		 * packed job upright, an RGB job within the scaler's 2x. */
		if (direct_blk) {
			u32 ow = (j->rot == 90 || j->rot == 270) ? t->crop.height : t->crop.width;
			u32 oh = (j->rot == 90 || j->rot == 270) ? t->crop.width : t->crop.height;
			bool usable = j->pack ? !j->rot && !j->flip :
				      !((ow | oh) & 1) && ow >= 2 && oh >= 2 &&
				      (ow - 1) * 2 >= s->crop.width &&
				      (oh - 1) * 2 >= s->crop.height;
			const struct mtk_mdp_frame *o = mtk_mdp_origin_find(ctx, usable);

			if (o && (s->crop.left + s->crop.width > o->crop.width ||
				  s->crop.top + s->crop.height > o->crop.height))
				o = mtk_mdp_origin_find(ctx, false);
			if (o) {
				struct mdp_direct_job b = { };
				struct mtk_mdp_frame f = *o;

				f.crop.left += s->crop.left;
				f.crop.top += s->crop.top;
				f.crop.width = s->crop.width;
				f.crop.height = s->crop.height;
				if (!mdp_direct_setup_blk(ctx, &b, &f)) {
					*j = b;
					return 0;
				}
				mtk_mdp_origin_find(ctx, false);
			}
		}
	} else {
		src = s->addr.addr[0] + s->crop.top * s->pitch[0] +
		      s->crop.left * 4;
	}
	j->src_end = s->addr.addr[0] + s->pitch[0] * s->height;

	/* Packed 4:2:0: each pass writes every other line, half as many. */
	th = j->pack ? t->crop.height / 2 : t->crop.height;
	j->dst_pitch = j->pack ? 2 * t->pitch[0] : t->pitch[0];
	dst = t->addr.addr[0] + t->crop.top * t->pitch[0] + t->crop.left * j->bpp;
	if (j->rot == 90 || j->rot == 270) {
		j->w = th;
		j->h = t->crop.width;
	} else {
		j->w = t->crop.width;
		j->h = th;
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

	/*
	 * Packed 4:2:0: each pass writes every other line. At 2x or more down a
	 * pass reads every other source line; below, the odd pass starts one
	 * output line further down the source.
	 */
	if (j->pack && (j->rot == 0 || j->rot == 180) && j->in_h >= 2 * j->h) {
		j->alt = true;
		j->src_line = j->src_pitch;
		j->src_pitch *= 2;
		j->in_h /= 2;
		/* Written bottom-up, the even lines are the lower ones. */
		if (j->rot == 180)
			j->src += j->src_line;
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

	if (j->pack && !j->alt) {
		/* A quarter turn makes destination lines scaler columns. */
		if (j->rot == 90 || j->rot == 270) {
			j->h_ofs = j->step_x / 2;
			if (direct_pack_interp && j->step_x > RSZ_UNIT)
				j->rsz_ctrl = (j->rsz_ctrl & ~(0x1fU << 16)) |
					      RSZ_TBL_H_INTERP << 16;
		} else {
			j->v_ofs = j->step_y / 2;
			if (direct_pack_interp && j->step_y > RSZ_UNIT)
				j->rsz_ctrl = (j->rsz_ctrl & ~(0x1fU << 21)) |
					      RSZ_TBL_V_INTERP << 20;
		}
	}

	if (direct_debug)
		dev_info(dev, "direct %ux%u -> %ux%u rot %u flip %d step %x/%x ctl %x\n",
			 j->in_w, j->in_h, j->w, j->h, j->rot, j->flip,
			 j->step_x, j->step_y, j->rsz_ctrl);
	return 0;
}

static struct device *mdp_pipe0_dev;

/* Pipe 0 is usable only once larb0 translates both of its ports. */
static bool mdp_pipe0_get(struct mtk_mdp_direct *d)
{
	if (!d->p0 || !d->larb0 || !mdp_pipe0_dev)
		return false;
	if (pm_runtime_resume_and_get(mdp_pipe0_dev))
		return false;
	if ((readl(d->larb0 + SMI_LARB_MMU_EN) & LARB0_MDP_PORTS) != LARB0_MDP_PORTS) {
		dev_warn_once(d->dev, "larb0 MMU_EN %08x: pipe 0 ports untranslated, single pipe\n",
			      readl(d->larb0 + SMI_LARB_MMU_EN));
		pm_runtime_put(mdp_pipe0_dev);
		return false;
	}
	return true;
}

static const u32 mdp_pipe0_route[][2] = {
	{ MMSYS_MDP_RDMA0_MOUT_EN, BIT(0) },	/* to PRZ0 */
	{ MMSYS_MDP_PRZ0_SEL_IN, 1 },		/* from RDMA0 */
	{ MMSYS_MDP_PRZ0_MOUT_EN, BIT(0) },	/* to MDP0 */
	{ MMSYS_MDP0_SEL_IN, 0 },		/* from PRZ0 */
	{ MMSYS_MDP0_MOUT_EN, BIT(2) },		/* to WROT0 */
	{ MMSYS_MDP_WROT0_SEL_IN, 0 },		/* from MDP0 */
};

int mtk_mdp_direct_process(struct mtk_mdp_ctx *ctx)
{
	struct mtk_mdp_direct *d = ctx->mdp_dev->direct;
	struct mdp_direct_job j = { };
	u32 mout, sel_rsz, sel_wrot, mod, sof, limit, n, k, x0, x1;
	u32 route0[ARRAY_SIZE(mdp_pipe0_route)], mod0 = 0, sof0 = 0, ostd;
	int id = direct_mutex, id0 = direct_mutex0, ret, ret0, i;
	bool use_gce, dual_rgb, dual = false;

	if (!d)
		return -ENODEV;
	if (id < 5 || id >= MUTEX_NUM)
		return -EINVAL;

	ret = mdp_direct_setup(ctx, &j);
	if (ret)
		return ret;
	/* Two pipes end their tiles by polling: the GCE event is pipe 1's only. */
	dual_rgb = direct_dual && direct_dual_rgb && !j.yuv &&
		   !direct_tile_us && id0 >= 5 && id0 < MUTEX_NUM && id0 != id;
	/* The GCE clock runs only while the mailbox is busy. */
	use_gce = d->gce && direct_gce && !j.yuv && !j.blk && !dual_rgb;
	if (use_gce && clk_prepare_enable(d->gce_clk))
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

	if (j.pack)
		mdp_pack_seen = jiffies;
	ostd = j.pack ? direct_pack_ostd :
	       time_before(jiffies, mdp_pack_seen + HZ / 10) ? direct_pack_rgb_ostd : 0;
	if (ostd)
		mdp_direct_ostd(d, ostd, j.pack ? direct_pack_ostd_rd : ostd);
	mdp_direct_reset(d);
	mdp_direct_frame(d, &j);

	/* Block-mode YUV, and RGB: pipe 0 takes every other tile. */
	if (((direct_dual && j.blk && j.yuv && !use_gce && !direct_tile_us &&
	      id0 >= 5 && id0 < MUTEX_NUM && id0 != id) || dual_rgb) &&
	    mdp_pipe0_get(d)) {
		dual = true;
		for (i = 0; i < ARRAY_SIZE(mdp_pipe0_route); i++) {
			route0[i] = readl(d->mmsys + mdp_pipe0_route[i][0]);
			writel(mdp_pipe0_route[i][1], d->mmsys + mdp_pipe0_route[i][0]);
		}
		mod0 = readl(d->mutex + MUTEX_MOD(id0));
		sof0 = readl(d->mutex + MUTEX_SOF(id0));
		writel(MUTEX_MOD_MDP0, d->mutex + MUTEX_MOD(id0));
		writel(0, d->mutex + MUTEX_SOF(id0));
		mdp_direct_reset(d->p0);
		mdp_direct_frame(d->p0, &j);
	}

	/* Tile edges on 16-pixel boundaries, each within the WROT limit. */
	limit = (j.rot == 90 || j.rot == 270) ? WROT_TILE_W_ROT : WROT_TILE_W;
	if (j.yuv)
		limit = WROT_TILE_W_YUV + 16;
	n = DIV_ROUND_UP(j.w, limit - 16);
	/* NV12 also caps each tile's input width (plus the filter's margin). */
	if (j.nv12)
		n = max(n, DIV_ROUND_UP(j.in_w, RDMA_TILE_IN_NV12 - 32));
	/* A block-mode source is read in tiles as narrow as its YUV jobs'. */
	if (j.blk && !j.yuv)
		n = max(n, DIV_ROUND_UP(j.in_w, WROT_TILE_W_YUV - 32));
#define TILE_X0(k)	round_down((k) * j.w / n, 16)
#define TILE_X1(k)	((k) + 1 == n ? j.w - 1 : round_down(((k) + 1) * j.w / n, 16) - 1)
again:
	for (k = 0; k < n && !ret; k += dual ? 2 : 1) {
		x0 = TILE_X0(k);
		x1 = TILE_X1(k);
		mdp_direct_tile(d, &j, x0, x1);
		if (!dual) {
			ret = mdp_direct_kick(d, id, use_gce);
			continue;
		}
		if (k + 1 < n)
			mdp_direct_tile(d->p0, &j, TILE_X0(k + 1), TILE_X1(k + 1));
		mdp_direct_start(d, id);
		if (k + 1 < n)
			mdp_direct_start(d->p0, id0);
		ret = mdp_direct_finish(d, id);
		ret0 = k + 1 < n ? mdp_direct_finish(d->p0, id0) : 0;
		ret = ret ?: ret0;
	}
	/* Packed 4:2:0: the odd lines, one line down, chroma swapped. */
	if (j.pack && !j.odd && !ret) {
		j.odd = true;
		j.dst += j.dst_pitch / 2;
		if (j.alt)
			j.src += mdp_pack_lower(&j) ? j.src_line : -j.src_line;
		mdp_direct_frame(d, &j);
		if (dual)
			mdp_direct_frame(d->p0, &j);
		goto again;
	}
#undef TILE_X0
#undef TILE_X1

	if (dual) {
		mdp_wr(d->p0->rsz, RSZ_ENABLE, 0, 1);
		writel(mod0, d->mutex + MUTEX_MOD(id0));
		writel(sof0, d->mutex + MUTEX_SOF(id0));
		for (i = ARRAY_SIZE(mdp_pipe0_route) - 1; i >= 0; i--)
			writel(route0[i], d->mmsys + mdp_pipe0_route[i][0]);
		if (ret)
			mdp_direct_reset(d->p0);
		pm_runtime_put(mdp_pipe0_dev);
	}
	mdp_wr(d->rsz, RSZ_ENABLE, 0, 1);
	writel(mod, d->mutex + MUTEX_MOD(id));
	writel(sof, d->mutex + MUTEX_SOF(id));
	writel(sel_rsz, d->mmsys + MMSYS_MDP_PRZ2_SEL_IN);
	writel(mout, d->mmsys + MMSYS_MDP_PRZ2_MOUT_EN);
	writel(sel_wrot, d->mmsys + MMSYS_MDP_WROT1_SEL_IN);

	if (ret)
		mdp_direct_reset(d);
	if (ostd)
		mdp_direct_ostd(d, SMI_LARB_OSTD_RESET, SMI_LARB_OSTD_RESET);
	if (use_gce)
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

static int direct_snap;
module_param(direct_snap, int, 0644);
MODULE_PARM_DESC(direct_snap, "Log the MDP registers after this many firmware jobs");

/* Debug: the firmware's register program, read back after its job. */
void mtk_mdp_direct_snapshot(struct mtk_mdp_dev *mdp)
{
	struct mtk_mdp_comp *comp;
	struct resource res;

	if (direct_snap <= 0)
		return;
	direct_snap--;
	list_for_each_entry(comp, &mdp->comp_list, node) {
		void __iomem *b;
		u32 o, v;

		if (of_address_to_resource(comp->dev_node, 0, &res))
			continue;
		b = ioremap(res.start, 0x1000);
		if (!b)
			continue;
		for (o = 0; o < 0x1000; o += 4) {
			if (o >= 0x400 && o < 0xf00)
				continue;
			v = readl(b + o);
			if (v)
				pr_info("XDMDPSNAP %08llx %08x\n", (u64)res.start + o, v);
		}
		iounmap(b);
	}
	if (mdp->direct) {
		struct mtk_mdp_direct *d = mdp->direct;
		u32 o;

		for (o = 0x020; o < 0x0c0; o += 4)
			if (readl(d->mmsys + o))
				pr_info("XDMDPSNAP mmsys+%03x %08x\n", o, readl(d->mmsys + o));
		for (o = 0; o < 0x160; o += 4)
			if (readl(d->mutex + o))
				pr_info("XDMDPSNAP mutex+%03x %08x\n", o, readl(d->mutex + o));
	}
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

	d->rst = BIT(4) | BIT(7) | BIT(12);	/* RDMA1, RSZ2, WROT1 */
	d->p0 = devm_kmemdup(dev, d, sizeof(*d), GFP_KERNEL);
	if (d->p0) {
		d->p0->rdma = devm_ioremap(dev, MDP_RDMA0_PA, SZ_4K);
		d->p0->rsz = devm_ioremap(dev, MDP_RSZ0_PA, SZ_4K);
		d->p0->wrot = devm_ioremap(dev, MDP_WROT0_PA, SZ_4K);
		d->p0->rst = BIT(3) | BIT(5) | BIT(11);	/* RDMA0, RSZ0, WROT0 */
		d->p0->p0 = NULL;
		if (!d->p0->rdma || !d->p0->rsz || !d->p0->wrot)
			d->p0 = NULL;
	}
	/* larb0 and larb4 belong to mtk-smi: only the MDP ports' limits change. */
	d->larb0 = devm_ioremap(dev, SMI_LARB0_PA, SZ_4K);
	d->larb4 = devm_ioremap(dev, SMI_LARB4_PA, SZ_4K);
	mdp->direct = d;
	dev_info(dev, "direct RGB path: RDMA1 -> RSZ2 -> WROT1%s\n",
		 d->p0 ? ", YUV also on RDMA0 -> RSZ0 -> WROT0" : "");
	return 0;
}

/* Owns the larb0 ports of pipe 0, so the IOMMU translates RDMA0 and WROT0. */
static int mdp_pipe0_probe(struct platform_device *pdev)
{
	struct device_link *link;

	pm_runtime_enable(&pdev->dev);
	/* larb0 is usually already on for the display: push its new port enables now. */
	list_for_each_entry(link, &pdev->dev.links.suppliers, c_node)
		if (link->supplier->driver &&
		    !strcmp(link->supplier->driver->name, "mtk-smi-larb"))
			mtk_smi_larb_sync_ports(link->supplier);
	mdp_pipe0_dev = &pdev->dev;
	dev_info(&pdev->dev, "MDP pipe 0 ports attached\n");
	return 0;
}

static void mdp_pipe0_remove(struct platform_device *pdev)
{
	mdp_pipe0_dev = NULL;
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mdp_pipe0_of_ids[] = {
	{ .compatible = "xdplus,mt8173-mdp-pipe0" },
	{ }
};

struct platform_driver mtk_mdp_pipe0_driver = {
	.probe		= mdp_pipe0_probe,
	.remove_new	= mdp_pipe0_remove,
	.driver = {
		.name	= "mtk-mdp-pipe0",
		.of_match_table = mdp_pipe0_of_ids,
	},
};
