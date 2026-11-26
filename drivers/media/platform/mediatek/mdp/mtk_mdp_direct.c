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
 *
 * A frame runs as one GCE packet per pipe (reset, frame program, then each
 * tile: program, mutex trigger, wait for the engines' done events), as
 * mtk-mdp3 does. Without a GCE thread, or after a packet fails, the CPU
 * writes the same program and polls each tile's end.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>
#include <soc/mediatek/smi.h>
#include <dt-bindings/memory/mtk-memory-port.h>

#include "mtk_mdp_core.h"
#include "mtk_mdp_direct.h"

/* SMI larb reset value of a port's outstanding-transaction limit */
#define MDP_OSTD_DEFAULT		0x1f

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

static bool direct_csc;
module_param(direct_csc, bool, 0644);
MODULE_PARM_DESC(direct_csc, "Route RGB through BT.601 YUV inside the MDP");

static unsigned int direct_tile_us;
module_param(direct_tile_us, uint, 0644);
MODULE_PARM_DESC(direct_tile_us, "Fixed wait per tile instead of polling RDMA idle");

/* Reprogramming WROT mid-drain wedges the path. */
static unsigned int direct_drain_us = 500;
module_param(direct_drain_us, uint, 0644);
MODULE_PARM_DESC(direct_drain_us, "Longest wait after RDMA idle for WROT to finish");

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

static bool direct_wrot_poll = true;
module_param(direct_wrot_poll, bool, 0644);
MODULE_PARM_DESC(direct_wrot_poll, "End the drain on WROT's tile-done debug bit, capped at direct_drain_us");

static unsigned int direct_drain_waits, direct_drain_max_us;
module_param(direct_drain_waits, uint, 0444);
MODULE_PARM_DESC(direct_drain_waits, "Tiles WROT was still writing at RDMA idle");
module_param(direct_drain_max_us, uint, 0444);
MODULE_PARM_DESC(direct_drain_max_us, "Longest wait for WROT after RDMA idle");

static unsigned int direct_timeout_us = 50000;
module_param(direct_timeout_us, uint, 0644);
MODULE_PARM_DESC(direct_timeout_us, "Per-tile completion timeout");

static bool direct_debug;
module_param(direct_debug, bool, 0644);
MODULE_PARM_DESC(direct_debug, "Log the frame and tile geometry");

static bool direct_cmdq = true;
module_param(direct_cmdq, bool, 0644);
MODULE_PARM_DESC(direct_cmdq, "Run each pipe's frame as one GCE packet");

/* Tile end in a packet, bits: 1 RDMA frame-done event, 2 WROT write-done
 * event, 4 WROT's tile-done bit, 8 RDMA busy then idle. */
#define MDP_END_RDMA_EOF	BIT(0)
#define MDP_END_WROT_EOF	BIT(1)
#define MDP_END_WROT_BIT	BIT(2)
#define MDP_END_RDMA_IDLE	BIT(3)
static unsigned int direct_cmdq_end[4] = { 3, 7, 3, 7 };
module_param_array(direct_cmdq_end, uint, NULL, 0644);
MODULE_PARM_DESC(direct_cmdq_end, "What ends a tile in a packet: pipe 1 one plane, pipe 1 YUV planes, pipe 0 likewise");

static bool direct_cmdq_rst = true;
module_param(direct_cmdq_rst, bool, 0644);
MODULE_PARM_DESC(direct_cmdq_rst, "Reset the engines inside the packet instead of from the CPU first");

/* Frames in a row that only finish without pipe 0 before it is given up. */
#define MDP_PIPE0_STRIKES		2

/* Packets failing in a row before the frames stay on the CPU. */
#define MDP_CMDQ_MAX_FAILS		3

static unsigned int direct_cmdq_jobs, direct_cmdq_fails;
module_param(direct_cmdq_jobs, uint, 0444);
module_param(direct_cmdq_fails, uint, 0444);
MODULE_PARM_DESC(direct_cmdq_fails, "Frames redone from the CPU after a failed packet");

/* A packet's buffer: the widest packed frame on one pipe fits. */
#define MDP_CMDQ_BUF_SIZE		SZ_64K

enum { MDP_RDMA, MDP_RSZ, MDP_WROT, MDP_ENGINES };

/* One MDP pipe: its engines, mmsys route, mutex modules and resets. */
struct mdp_direct_pipe {
	int		mbox;			/* index in the device's mboxes */
	const char	*rst_names[3];
	enum mtk_ddp_comp_id route[4];		/* RDMA ... WROT */
	enum mtk_mutex_mod_index mods[3];	/* RDMA, RSZ, WROT */
};

static const struct mdp_direct_pipe mdp_pipe1 = {
	.mbox = 0,
	.rst_names = { "rdma1", "rsz2", "wrot1" },
	.route = { DDP_COMPONENT_MDP_RDMA1, DDP_COMPONENT_MDP_RSZ2,
		   DDP_COMPONENT_MDP_WROT1, DDP_COMPONENT_ID_MAX },
	.mods = { MUTEX_MOD_IDX_MDP_RDMA1, MUTEX_MOD_IDX_MDP_RSZ2,
		  MUTEX_MOD_IDX_MDP_WROT1 },
};

static const struct mdp_direct_pipe mdp_pipe0 = {
	.mbox = 1,
	.rst_names = { "rdma0", "rsz0", "wrot0" },
	.route = { DDP_COMPONENT_MDP_RDMA0, DDP_COMPONENT_MDP_RSZ0,
		   DDP_COMPONENT_MDP_PATH0, DDP_COMPONENT_MDP_WROT0 },
	.mods = { MUTEX_MOD_IDX_MDP_RDMA0, MUTEX_MOD_IDX_MDP_RSZ0,
		  MUTEX_MOD_IDX_MDP_WROT0 },
};

struct mtk_mdp_direct {
	struct device	*dev;
	void __iomem	*rdma;
	void __iomem	*rsz;
	void __iomem	*wrot;
	const struct mdp_direct_pipe *pipe;
	struct device	*mmsys;
	struct mtk_mutex *mutex;
	struct reset_control_bulk_data rst[3];
	bool		has_rst;
	struct device	*larb;		/* the larb behind this pipe's two ports */
	u32		port_rd, port_wr;
	struct mtk_mdp_direct *p0;	/* pipe 0 view: RDMA0 -> RSZ0 -> WROT0 */
	bool		dead;		/* kept failing: left alone until the next boot */
	unsigned int	strikes;	/* frames in a row only pipe 1 could finish */
	/* GCE: the pipe's thread, its packet and the engines as GCE addresses them */
	struct cmdq_client cl;
	struct cmdq_pkt	pkt;
	struct cmdq_client_reg creg[MDP_ENGINES];
	int		ev_rdma, ev_wrot;	/* frame-done events, -1 if none */
	struct completion done;
	int		sta;
	u32		dbg_sel;
	bool		rec;		/* register writes go into the packet */
	unsigned int	cmdq_fails;	/* in a row */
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

static void mdp_direct_ostd(struct mtk_mdp_direct *d, u32 limit, u32 limit_rd)
{
	struct mtk_mdp_direct *pipes[] = { d->p0, d };
	int i;

	for (i = 0; i < ARRAY_SIZE(pipes); i++) {
		if (!pipes[i] || !pipes[i]->larb)
			continue;
		mtk_smi_larb_set_ostd(pipes[i]->larb, pipes[i]->port_rd, limit_rd);
		mtk_smi_larb_set_ostd(pipes[i]->larb, pipes[i]->port_wr, limit);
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

/* An engine register: into the pipe's packet while one is being built. */
static void mdp_w(struct mtk_mdp_direct *d, int e, u32 off, u32 val, u32 mask)
{
	void __iomem *base = e == MDP_RDMA ? d->rdma : e == MDP_RSZ ? d->rsz : d->wrot;

	if (d->rec)
		cmdq_pkt_write_mask(&d->pkt, d->creg[e].subsys,
				    d->creg[e].offset + off, val, mask);
	else
		mdp_wr(base, off, val, mask);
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

/* Returns -EIO when the pipe's RDMA stays busy through both resets. */
static int mdp_direct_reset(struct mtk_mdp_direct *d)
{
	int ret = 0;
	u32 v;

	writel(1, d->rdma + RDMA_RESET);
	if (readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v, v & BIT(8), 2,
			       2000)) {
		/* wedged on bad input: the MMSYS soft reset of the pipe's engines */
		dev_warn_ratelimited(d->dev, "pipe %d: RDMA reset not idle: %08x, resetting from MMSYS\n",
				     d->pipe == &mdp_pipe1, v);
		if (d->has_rst) {
			reset_control_bulk_assert(ARRAY_SIZE(d->rst), d->rst);
			reset_control_bulk_deassert(ARRAY_SIZE(d->rst), d->rst);
		}
		writel(1, d->rdma + RDMA_RESET);
		if (readl_poll_timeout(d->rdma + RDMA_MON_STA_1, v, v & BIT(8), 2, 2000))
			ret = -EIO;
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
		dev_warn_ratelimited(d->dev, "pipe %d: WROT reset stuck: %08x\n",
				     d->pipe == &mdp_pipe1, v);
	return ret;
}

/* The firmware's frame program for UFO MT21C into NV12M/YUV420M. */
static void mdp_direct_frame_blk(struct mtk_mdp_direct *d,
				 const struct mdp_direct_job *j)
{
	mdp_w(d, MDP_RDMA, RDMA_DMABUF_CON_2, 0, 0x7);
	mdp_w(d, MDP_RDMA, RDMA_GMCIF_CON, 0x370, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_CON, RDMA_SRC_CON_MT21C, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_BASE_0, j->src, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_BASE_1, j->src_uv, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_BASE_2, 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_END_0, j->src_end, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_END_1, j->src_uv_end, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_END_2, 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_UFO_LEN_0, j->src_len, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_UFO_LEN_1, j->src_uv_len, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_MF_BKGD_SIZE_IN_BYTE, j->src_pitch, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SF_BKGD_SIZE_IN_BYTE, j->uv_pitch, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_C0, 8, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_C1, 8, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_E0, 0x1200, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_TRANSFORM_0, 0x20000660, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_208, 0x18060000, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_218, 0x400, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_228, 0x400, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_BLK_238, 0x400, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_DMABUF_CON_0, 0x3000000, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_LOW_CON_0, 0x3000000, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_HIGH_CON_1, 0x3000000, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_HIGH_CON_0, 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_DMABUF_CON_1, 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_LOW_CON_1, 0, ~0U);

	mdp_w(d, MDP_RSZ, RSZ_HORI_STEP, j->step_x, 0x7fffff);
	mdp_w(d, MDP_RSZ, RSZ_VERT_STEP, j->step_y, 0x7fffff);
	mdp_w(d, MDP_RSZ, RSZ_CONTROL, j->rsz_ctrl, 0x7ff1df3);

	/* Packed or RGB out: WROT is programmed as for any such job. */
	if (!j->yuv)
		return;

	mdp_w(d, MDP_WROT, VIDO_CTRL, 0x1000 | j->yuv, ~0U);
	mdp_w(d, MDP_WROT, VIDO_DMA_PERF, 0x7000000, ~0U);
	mdp_w(d, MDP_WROT, VIDO_STRIDE, j->dst_pitch, ~0U);
	mdp_w(d, MDP_WROT, VIDO_STRIDE_C, j->dst_pitch_c, ~0U);
	mdp_w(d, MDP_WROT, VIDO_STRIDE_V, j->dst_pitch_c, ~0U);
	mdp_w(d, MDP_WROT, VIDO_MAT_CTRL, 0, ~0U);
	mdp_w(d, MDP_WROT, VIDO_DITHER, 0xff000000, ~0U);
	mdp_w(d, MDP_WROT, VIDO_RSV_1, BIT(31), ~0U);
	mdp_w(d, MDP_WROT, VIDO_BASE_ADDR, j->dst, ~0U);
	mdp_w(d, MDP_WROT, VIDO_BASE_ADDR_C, j->dst_c, ~0U);
	mdp_w(d, MDP_WROT, VIDO_BASE_ADDR_V, j->yuv == WROT_FMT_NV12 ? 0 : j->dst_v, ~0U);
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
	mdp_w(d, MDP_RDMA, RDMA_DMABUF_CON_2, 0, 0x7);
	mdp_w(d, MDP_RDMA, RDMA_GMCIF_CON, 0x10071, 0x30071);
	mdp_w(d, MDP_RDMA, RDMA_SRC_CON,
	       j->nv12 ? (j->alt ? RDMA_SRC_CON_NV16 : RDMA_SRC_CON_NV12) :
	       (0x80000 | 0x600 | fmt) ^ (j->pack ? BIT(14) : 0),
	       0x3c8fe0f);
	mdp_w(d, MDP_RDMA, RDMA_SRC_BASE_0, j->src, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_BASE_1, j->nv12 ? j->src_uv : 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_BASE_2, 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_END_0, j->src_end, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_END_1, j->nv12 ? j->src_uv_end : 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_END_2, 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_MF_BKGD_SIZE_IN_BYTE, j->src_pitch, 0x1fffff);
	mdp_w(d, MDP_RDMA, RDMA_SF_BKGD_SIZE_IN_BYTE, j->nv12 ? j->uv_pitch : 0,
	       0x1fffff);
	/* RGB to BT.601 YUV is table 2 with the transform bit; YUV reads raw. */
	mdp_w(d, MDP_RDMA, RDMA_TRANSFORM_0,
	       csc && !j->nv12 ? (BIT(16) | (direct_pack_mat << 24)) : 0, 0xf110000);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_HIGH_CON_0, 0x8080808, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_DMABUF_CON_1, 0x4040404, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_LOW_CON_1, 0x4040404, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_DMABUF_CON_0, 0x7000024, 0x700007f);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_LOW_CON_0, 0x3000013, 0x700003f);
	mdp_w(d, MDP_RDMA, RDMA_ULTRA_TH_HIGH_CON_1, 0x3000013, 0x700001f);

	/* RSZ2 */
	mdp_w(d, MDP_RSZ, RSZ_HORI_STEP, j->step_x, 0x7fffff);
	mdp_w(d, MDP_RSZ, RSZ_VERT_STEP, j->step_y, 0x7fffff);
	mdp_w(d, MDP_RSZ, RSZ_CONTROL, j->rsz_ctrl, 0x7ff1df3);

wrot:
	/*
	 * WROT1: 32-bit RGB out, rotation and flip in CTRL. Its converter
	 * writes B, G, R; the swap bit restores R, G, B for a YUV source.
	 */
	/* Bits 31 and 29 pick the chroma sample down and across: a packed
	 * job sets only the one along its written lines. */
	mdp_w(d, MDP_WROT, VIDO_CTRL,
	       0x4000 | rot_enc | (j->flip ? BIT(24) : 0) |
	       (!j->pack ? BIT(31) | BIT(29) :
		j->rot == 90 || j->rot == 270 ? BIT(29) : BIT(31)) | 0x1000 |
	       ((j->pack ? j->odd : j->nv12 || j->blk) ? BIT(8) : 0) | out,
	       0xf131510f);
	mdp_w(d, MDP_WROT, VIDO_DMA_PREULTRA, 0x6005c, 0xffffff);
	mdp_w(d, MDP_WROT, VIDO_STRIDE, j->dst_pitch, 0xffff);
	mdp_w(d, MDP_WROT, VIDO_STRIDE_C, 0, 0xffff);
	mdp_w(d, MDP_WROT, VIDO_STRIDE_V, 0, 0xffff);
	mdp_w(d, MDP_WROT, VIDO_DMA_PERF, 0x7000000, 0x1f000000);
	/* YUV to RGB: matrix by source profile; bit 0 enables it. */
	mdp_w(d, MDP_WROT, VIDO_MAT_CTRL,
	       j->pack ? 0 : j->nv12 || j->blk ? (1 | (j->mat << 4)) :
	       direct_csc ? (1 | (WROT_MAT_BT601 << 4)) : 0, 0xf3);
	mdp_w(d, MDP_WROT, VIDO_DITHER, 0xff000000, 0xff000000);
	mdp_w(d, MDP_WROT, VIDO_RSV_1, BIT(31), BIT(31));
	mdp_w(d, MDP_WROT, VIDO_BASE_ADDR, j->dst, ~0U);
	mdp_w(d, MDP_WROT, VIDO_BASE_ADDR_C, 0, ~0U);
	mdp_w(d, MDP_WROT, VIDO_BASE_ADDR_V, 0, ~0U);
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
		mdp_w(d, MDP_WROT, VIDO_OFST_ADDR, o0, ~0U);
		mdp_w(d, MDP_WROT, VIDO_OFST_ADDR_C, j->yuv == WROT_FMT_NV12 ? o0 : o0 / 2, ~0U);
		mdp_w(d, MDP_WROT, VIDO_OFST_ADDR_V, j->yuv == WROT_FMT_NV12 ? o0 : o0 / 2, ~0U);
		mdp_w(d, MDP_WROT, VIDO_MAIN_BUF_SIZE, (tw << 16) | 0x3000, ~0U);
	} else {
		mdp_w(d, MDP_WROT, VIDO_OFST_ADDR, mdp_wrot_tile_addr(j, o0), 0xfffffff);
		mdp_w(d, MDP_WROT, VIDO_OFST_ADDR_C, 0, 0xfffffff);
		mdp_w(d, MDP_WROT, VIDO_OFST_ADDR_V, 0, 0xfffffff);
		mdp_w(d, MDP_WROT, VIDO_MAIN_BUF_SIZE, mdp_wrot_main_buf(tw), 0x1fff7f00);
	}
	mdp_w(d, MDP_WROT, VIDO_IN_SIZE, tw | j->h << 16, 0x1fff1fff);
	mdp_w(d, MDP_WROT, VIDO_TAR_SIZE, tw | j->h << 16, 0x1fff1fff);
	mdp_w(d, MDP_WROT, VIDO_CROP_OFST, 0, 0x1fff1fff);
	mdp_w(d, MDP_WROT, VIDO_ROT_EN, 1, 1);

	/* RSZ2: bit 31 of the input word mirrors the last input column. */
	mdp_w(d, MDP_RSZ, RSZ_INPUT_IMAGE, iw | j->in_h << 16 | (i1 & 1) << 31,
	       0xdfff1fff);
	mdp_w(d, MDP_RSZ, RSZ_LUMA_H_INT, xint, 0x1fff);
	mdp_w(d, MDP_RSZ, RSZ_LUMA_H_SUB, xsub, 0x1fffff);
	mdp_w(d, MDP_RSZ, RSZ_LUMA_V_INT, mdp_pack_lower(j) ? j->v_ofs / RSZ_UNIT : 0, 0x1fff);
	mdp_w(d, MDP_RSZ, RSZ_LUMA_V_SUB, mdp_pack_lower(j) ? j->v_ofs % RSZ_UNIT : 0, 0x1fffff);
	mdp_w(d, MDP_RSZ, RSZ_CHROMA_H_INT, xint, 0x1fff);
	mdp_w(d, MDP_RSZ, RSZ_CHROMA_H_SUB, xsub, 0x1fffff);
	mdp_w(d, MDP_RSZ, RSZ_CHROMA_V_INT, mdp_pack_lower(j) ? j->v_ofs / RSZ_UNIT : 0, 0x1fff);
	mdp_w(d, MDP_RSZ, RSZ_CHROMA_V_SUB, mdp_pack_lower(j) ? j->v_ofs % RSZ_UNIT : 0, 0x1fffff);
	mdp_w(d, MDP_RSZ, RSZ_OUTPUT_IMAGE,
	       tw | j->h << 16 | (o1 < j->w - 1 ? BIT(31) : 0), 0x9fff1fff);

	/* RDMA1 */
	if (j->blk) {
		/* Block columns: start on a 16-wide block, crop the rest; rows
		 * start on a 32-line block row, the remainder is cropped. */
		u32 x0 = j->crop_x + i0, xa = x0 & ~15U;
		u32 bw = ALIGN(j->crop_x + i1 + 1, 16) - xa, lw = ALIGN(bw, 64);
		u32 rows = j->crop_y / 32, yo = j->crop_y % 32;
		u32 ofs = xa * 32 + rows * j->src_pitch, ofs_c = xa * 16 + rows * j->uv_pitch;

		mdp_w(d, MDP_RDMA, RDMA_EN, 1, 1);
		mdp_w(d, MDP_RDMA, RDMA_CON, 0x10, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_SRC_OFFSET_0, ofs, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_SRC_OFFSET_1, ofs_c, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_SRC_OFFSET_2, ofs_c, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_UFO_OFFSET, ofs, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_MF_SRC_SIZE, bw | ALIGN(j->in_h + yo, 32) << 16, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_MF_CLIP_SIZE, iw | j->in_h << 16, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_MF_OFFSET_1, yo << 16 | (x0 - xa), ~0U);
		mdp_w(d, MDP_RDMA, RDMA_BLK_LINE_0, (bw / 2) << 16 | 0x200, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_BLK_LINE_1, (bw / 2) << 16 | 0x100, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_BLK_BUF_0, lw << 16 | lw / 8, ~0U);
		mdp_w(d, MDP_RDMA, RDMA_BLK_BUF_1, (lw / 2) << 16 | lw / 16, ~0U);
		return;
	}
	mdp_w(d, MDP_RDMA, RDMA_EN, 1, 1);
	mdp_w(d, MDP_RDMA, RDMA_CON, 0x1010, 0x1110);
	/* NV12: one byte of luma and one CbCr byte per column. */
	mdp_w(d, MDP_RDMA, RDMA_SRC_OFFSET_0, j->nv12 ? i0 : i0 * 4, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_OFFSET_1, j->nv12 ? i0 : 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_SRC_OFFSET_2, j->nv12 ? i0 : 0, ~0U);
	mdp_w(d, MDP_RDMA, RDMA_MF_SRC_SIZE, iw | j->in_h << 16, 0x1fff1fff);
	mdp_w(d, MDP_RDMA, RDMA_MF_CLIP_SIZE, iw | j->in_h << 16, 0x1fff1fff);
	mdp_w(d, MDP_RDMA, RDMA_MF_OFFSET_1, 0, 0x3f001f);
}

static unsigned long mdp_dumped;

static u32 wrot_dbg(struct mtk_mdp_direct *d, u32 n);

static void mdp_direct_dump(struct mtk_mdp_direct *d)
{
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
	/* Once per boot: the full monitor and debug words of a stuck pipe. */
	if (!test_and_set_bit(0, &mdp_dumped)) {
		u32 sel = readl(d->wrot + VIDO_DBG_SEL), i;

		for (i = 0; i < 0x40; i += 0x10)
			dev_err(d->dev, "rdma mon+%02x: %08x %08x %08x %08x\n", i,
				readl(d->rdma + 0x400 + i), readl(d->rdma + 0x404 + i),
				readl(d->rdma + 0x408 + i), readl(d->rdma + 0x40c + i));
		for (i = 0; i < 16; i += 4)
			dev_err(d->dev, "wrot dbg %u: %08x %08x %08x %08x\n", i,
				wrot_dbg(d, i), wrot_dbg(d, i + 1),
				wrot_dbg(d, i + 2), wrot_dbg(d, i + 3));
		writel(sel, d->wrot + VIDO_DBG_SEL);
		dev_err(d->dev, "wrot rst %08x stat %08x, rdma reset %08x src %08x %08x\n",
			readl(d->wrot + VIDO_SOFT_RST), readl(d->wrot + VIDO_SOFT_RST_STAT),
			readl(d->rdma + RDMA_RESET), readl(d->rdma + RDMA_SRC_BASE_0),
			readl(d->rdma + RDMA_SRC_END_0));
	}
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

/* The mutex raises no EOF for MDP mods here; RDMA idle and the WROT drain mark the tile. */
static void mdp_direct_start(struct mtk_mdp_direct *d)
{
	mtk_mutex_enable(d->mutex);
}

static int mdp_direct_finish(struct mtk_mdp_direct *d)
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
		mdp_direct_dump(d);
	mtk_mutex_disable(d->mutex);
	mdp_wr(d->rdma, RDMA_EN, 0, 1);
	mdp_wr(d->wrot, VIDO_ROT_EN, 0, 1);
	return ret;
}

static int mdp_direct_kick(struct mtk_mdp_direct *d)
{
	if (!direct_tile_us) {
		mdp_direct_start(d);
		return mdp_direct_finish(d);
	}
	mtk_mutex_enable(d->mutex);
	usleep_range(direct_tile_us, direct_tile_us + 50);
	mtk_mutex_disable(d->mutex);
	mdp_wr(d->rdma, RDMA_EN, 0, 1);
	mdp_wr(d->wrot, VIDO_ROT_EN, 0, 1);
	return 0;
}

static void mdp_cmdq_poll(struct mtk_mdp_direct *d, int e, u32 off, u32 val, u32 mask)
{
	cmdq_pkt_poll_mask(&d->pkt, d->creg[e].subsys, d->creg[e].offset + off,
			   val, mask);
}

/* The engine resets of mdp_direct_reset(), waited for by the GCE thread. */
static void mdp_cmdq_reset(struct mtk_mdp_direct *d)
{
	mdp_w(d, MDP_RDMA, RDMA_RESET, 1, ~0U);
	mdp_cmdq_poll(d, MDP_RDMA, RDMA_MON_STA_1, BIT(8), BIT(8));
	mdp_w(d, MDP_RDMA, RDMA_RESET, 0, ~0U);

	mdp_w(d, MDP_RSZ, RSZ_ENABLE, BIT(16), BIT(16));
	mdp_w(d, MDP_RSZ, RSZ_ENABLE, 0, BIT(16));
	mdp_w(d, MDP_RSZ, RSZ_ENABLE, 1, 1);

	/* An idle WROT never shows the reset in its status: no wait for it. */
	mdp_w(d, MDP_WROT, VIDO_SOFT_RST, 1, ~0U);
	mdp_w(d, MDP_WROT, VIDO_SOFT_RST, 0, ~0U);
	mdp_cmdq_poll(d, MDP_WROT, VIDO_SOFT_RST_STAT, 0, 1);
}

static u32 mdp_cmdq_end(const struct mtk_mdp_direct *d, const struct mdp_direct_job *j)
{
	return direct_cmdq_end[(d->pipe == &mdp_pipe0) * 2 + !!j->yuv];
}

/* Trigger the programmed tile and wait for it, all inside the packet. */
static void mdp_cmdq_kick(struct mtk_mdp_direct *d, const struct mdp_direct_job *j)
{
	u32 end = mdp_cmdq_end(d, j);

	if (end & MDP_END_RDMA_EOF)
		cmdq_pkt_clear_event(&d->pkt, d->ev_rdma);
	if (end & MDP_END_WROT_EOF)
		cmdq_pkt_clear_event(&d->pkt, d->ev_wrot);
	mtk_mutex_enable_by_cmdq(d->mutex, &d->pkt);
	if (end & MDP_END_RDMA_IDLE) {
		mdp_cmdq_poll(d, MDP_RDMA, RDMA_MON_STA_1, 0, BIT(8));
		mdp_cmdq_poll(d, MDP_RDMA, RDMA_MON_STA_1, BIT(8), BIT(8));
	}
	if (end & MDP_END_RDMA_EOF)
		cmdq_pkt_wfe(&d->pkt, d->ev_rdma, true);
	if (end & MDP_END_WROT_EOF)
		cmdq_pkt_wfe(&d->pkt, d->ev_wrot, true);
	/* The write-done event comes before a second or third plane has landed. */
	if (end & MDP_END_WROT_BIT) {
		mdp_w(d, MDP_WROT, VIDO_DBG_SEL, WROT_DBG_DONE << 8, ~0U);
		mdp_cmdq_poll(d, MDP_WROT, VIDO_DBG_OUT, BIT(5), BIT(5));
		mdp_w(d, MDP_WROT, VIDO_DBG_SEL, d->dbg_sel, ~0U);
	}
	mtk_mutex_disable_by_cmdq(d->mutex, &d->pkt);
	mdp_w(d, MDP_RDMA, RDMA_EN, 0, 1);
	mdp_w(d, MDP_WROT, VIDO_ROT_EN, 0, 1);
}

static void mdp_cmdq_cb(struct mbox_client *cl, void *mssg)
{
	struct cmdq_client *client = container_of(cl, struct cmdq_client, client);
	struct mtk_mdp_direct *d = container_of(client, struct mtk_mdp_direct, cl);
	struct cmdq_cb_data *data = mssg;

	d->sta = data->sta;
	complete(&d->done);
}

static int mdp_cmdq_open(struct mtk_mdp_direct *d)
{
	struct mbox_chan *chan;

	d->cl.client.dev = d->dev;
	d->cl.client.tx_block = false;
	d->cl.client.knows_txdone = true;
	d->cl.client.rx_callback = mdp_cmdq_cb;
	chan = mbox_request_channel(&d->cl.client, d->pipe->mbox);
	if (IS_ERR(chan))
		return PTR_ERR(chan);
	d->cl.chan = chan;
	if (!d->pkt.va_base && cmdq_pkt_create(&d->cl, &d->pkt, MDP_CMDQ_BUF_SIZE)) {
		mbox_free_channel(chan);
		d->cl.chan = NULL;
		return -ENOMEM;
	}
	d->pkt.cl = &d->cl;
	init_completion(&d->done);
	return 0;
}

/* Can this pipe run the job as a packet: a thread, GCE addresses, its events. */
static bool mdp_cmdq_ok(const struct mtk_mdp_direct *d, const struct mdp_direct_job *j)
{
	u32 end = mdp_cmdq_end(d, j);
	int e;

	if (!d->cl.chan || !end)
		return false;
	for (e = 0; e < MDP_ENGINES; e++)
		if (!d->creg[e].size)
			return false;
	return !((end & MDP_END_RDMA_EOF) && d->ev_rdma < 0) &&
	       !((end & MDP_END_WROT_EOF) && d->ev_wrot < 0);
}

static void mdp_cmdq_begin(struct mtk_mdp_direct *d)
{
	if (!direct_cmdq_rst)
		mdp_direct_reset(d);
	d->dbg_sel = readl(d->wrot + VIDO_DBG_SEL);
	d->pkt.cmd_buf_size = 0;
	d->rec = true;
	if (direct_cmdq_rst)
		mdp_cmdq_reset(d);
}

static int mdp_cmdq_send(struct mtk_mdp_direct *d)
{
	struct device *gce = d->cl.chan->mbox->dev;
	int ret;

	mdp_w(d, MDP_RSZ, RSZ_ENABLE, 0, 1);
	cmdq_pkt_finalize(&d->pkt);
	d->rec = false;
	if (d->pkt.cmd_buf_size > d->pkt.buf_size)
		return -ENOSPC;
	/* The GCE stays clocked until the packet is collected. */
	ret = pm_runtime_resume_and_get(gce);
	if (ret)
		return ret;
	dma_sync_single_for_device(gce, d->pkt.pa_base, d->pkt.cmd_buf_size,
				   DMA_TO_DEVICE);
	reinit_completion(&d->done);
	ret = mbox_send_message(d->cl.chan, &d->pkt);
	if (ret < 0) {
		pm_runtime_put_autosuspend(gce);
		return ret;
	}
	mbox_client_txdone(d->cl.chan, 0);
	return 0;
}

/* A thread that will not stop (stuck in a poll) is torn down and reopened. */
static void mdp_cmdq_abort(struct mtk_mdp_direct *d)
{
	if (mbox_flush(d->cl.chan, 2000) >= 0)
		return;
	mbox_free_channel(d->cl.chan);
	d->cl.chan = NULL;
	if (mdp_cmdq_open(d))
		dev_err(d->dev, "GCE thread lost, frames run from the CPU\n");
}

static int mdp_cmdq_wait(struct mtk_mdp_direct *d, unsigned int tiles)
{
	struct device *gce = d->cl.chan->mbox->dev;
	unsigned long to = usecs_to_jiffies(direct_timeout_us) * (tiles + 1);
	int ret;

	if (wait_for_completion_timeout(&d->done, to)) {
		ret = d->sta;
	} else {
		dev_err(d->dev, "GCE packet timed out (pipe %d)\n",
			d->pipe == &mdp_pipe1);
		mdp_direct_dump(d);
		mdp_cmdq_abort(d);
		ret = -ETIMEDOUT;
	}
	pm_runtime_mark_last_busy(gce);
	pm_runtime_put_autosuspend(gce);
	return ret;
}

/* Tile edges on 16-pixel boundaries: tile k of n across w output columns. */
static u32 mdp_tile_x0(u32 w, u32 n, u32 k)
{
	return round_down(k * w / n, 16);
}

static u32 mdp_tile_x1(u32 w, u32 n, u32 k)
{
	return k + 1 == n ? w - 1 : round_down((k + 1) * w / n, 16) - 1;
}

/* A packed frame's second pass: the odd lines, one line down, chroma swapped. */
static bool mdp_direct_next_pass(struct mdp_direct_job *j)
{
	if (!j->pack || j->odd)
		return false;
	j->odd = true;
	j->dst += j->dst_pitch / 2;
	if (j->alt)
		j->src += mdp_pack_lower(j) ? j->src_line : -j->src_line;
	return true;
}

/* The whole frame as one packet per pipe; pipe 0 takes every other tile. */
static noinline int mdp_cmdq_frame(struct mtk_mdp_direct *d, bool dual,
				   const struct mdp_direct_job *job, u32 n)
{
	struct mtk_mdp_direct *p, *p0 = dual ? d->p0 : NULL;
	struct mdp_direct_job j = *job;
	int ret, ret0 = 0;
	u32 k;

	mdp_cmdq_begin(d);
	if (p0)
		mdp_cmdq_begin(p0);
	do {
		mdp_direct_frame(d, &j);
		if (p0)
			mdp_direct_frame(p0, &j);
		for (k = 0; k < n; k++) {
			p = p0 && (k & 1) ? p0 : d;
			mdp_direct_tile(p, &j, mdp_tile_x0(j.w, n, k),
					mdp_tile_x1(j.w, n, k));
			mdp_cmdq_kick(p, &j);
		}
	} while (mdp_direct_next_pass(&j));

	ret = mdp_cmdq_send(d);
	if (p0)
		ret0 = mdp_cmdq_send(p0);
	if (!ret)
		ret = mdp_cmdq_wait(d, 2 * n);
	if (p0 && !ret0)
		ret0 = mdp_cmdq_wait(p0, 2 * n);
	ret = ret ?: ret0;
	if (ret) {
		/* Stop what the packets left running; the caller resets. */
		mtk_mutex_disable(d->mutex);
		if (p0)
			mtk_mutex_disable(p0->mutex);
	}
	return ret;
}

/* The same frame from the CPU, each tile's end polled. */
static int mdp_cpu_frame(struct mtk_mdp_direct *d, bool dual,
			 const struct mdp_direct_job *job, u32 n)
{
	struct mdp_direct_job j = *job;
	int ret = 0, ret0;
	u32 k;

	mdp_direct_reset(d);
	if (dual)
		mdp_direct_reset(d->p0);
	do {
		mdp_direct_frame(d, &j);
		if (dual)
			mdp_direct_frame(d->p0, &j);
		for (k = 0; k < n && !ret; k += dual ? 2 : 1) {
			mdp_direct_tile(d, &j, mdp_tile_x0(j.w, n, k),
					mdp_tile_x1(j.w, n, k));
			if (!dual) {
				ret = mdp_direct_kick(d);
				continue;
			}
			if (k + 1 < n)
				mdp_direct_tile(d->p0, &j, mdp_tile_x0(j.w, n, k + 1),
						mdp_tile_x1(j.w, n, k + 1));
			mdp_direct_start(d);
			if (k + 1 < n)
				mdp_direct_start(d->p0);
			ret = mdp_direct_finish(d);
			ret0 = k + 1 < n ? mdp_direct_finish(d->p0) : 0;
			ret = ret ?: ret0;
		}
	} while (!ret && mdp_direct_next_pass(&j));

	if (dual)
		mdp_wr(d->p0->rsz, RSZ_ENABLE, 0, 1);
	mdp_wr(d->rsz, RSZ_ENABLE, 0, 1);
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

/* Pipe 0's device: it owns larb0's MDP ports, attached only if they translate. */
static struct device *mdp_pipe0_dev;

static bool mdp_pipe0_get(struct mtk_mdp_direct *d)
{
	if (!d->p0 || !d->p0->mutex || !mdp_pipe0_dev)
		return false;
	return !pm_runtime_resume_and_get(mdp_pipe0_dev);
}

/* The larb behind a device's IOMMU ports, and the port numbers it lists. */
static struct device *mdp_direct_larb(struct device *dev, u32 *rd, u32 *wr)
{
	struct of_phandle_args args;
	struct device_link *link;

	if (of_parse_phandle_with_args(dev->of_node, "iommus", "#iommu-cells", 0, &args))
		return NULL;
	of_node_put(args.np);
	*rd = MTK_M4U_TO_PORT(args.args[0]);
	if (of_parse_phandle_with_args(dev->of_node, "iommus", "#iommu-cells", 1, &args))
		return NULL;
	of_node_put(args.np);
	*wr = MTK_M4U_TO_PORT(args.args[0]);
	list_for_each_entry(link, &dev->links.suppliers, c_node)
		if (link->supplier->driver &&
		    !strcmp(link->supplier->driver->name, "mtk-smi-larb"))
			return link->supplier;
	return NULL;
}

static struct device *mdp_direct_find(const char *compat)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, compat);
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;

	of_node_put(np);
	if (!pdev)
		return NULL;
	if (!platform_get_drvdata(pdev)) {
		put_device(&pdev->dev);
		return NULL;
	}
	return &pdev->dev;
}

/* One pipe's mutex and resets; the display has claimed its mutexes by now. */
static int mdp_direct_bind_pipe(struct mtk_mdp_direct *d, struct device *mutex_dev)
{
	int i;

	d->mutex = mtk_mutex_get(mutex_dev);
	if (IS_ERR(d->mutex)) {
		d->mutex = NULL;
		return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(d->rst); i++)
		d->rst[i].id = d->pipe->rst_names[i];
	d->has_rst = !devm_reset_control_bulk_get_optional_exclusive(d->dev,
				ARRAY_SIZE(d->rst), d->rst) && d->rst[0].rstc;
	return 0;
}

static int mdp_direct_bind(struct mtk_mdp_direct *d)
{
	static DEFINE_MUTEX(lock);
	struct device *mutex_dev;
	int ret = 0;

	if (d->mutex)
		return 0;
	mutex_lock(&lock);
	if (d->mutex)
		goto out;
	d->mmsys = d->mmsys ?: mdp_direct_find("mediatek,mt8173-mmsys");
	mutex_dev = mdp_direct_find("mediatek,mt8173-disp-mutex");
	if (!d->mmsys || !mutex_dev) {
		ret = -ENODEV;
		goto out;
	}
	d->larb = mdp_direct_larb(d->dev, &d->port_rd, &d->port_wr);
	if (d->p0) {
		d->p0->mmsys = d->mmsys;
		if (mdp_pipe0_dev)
			d->p0->larb = mdp_direct_larb(mdp_pipe0_dev, &d->p0->port_rd,
						      &d->p0->port_wr);
		if (!d->p0->mutex && mdp_direct_bind_pipe(d->p0, mutex_dev))
			dev_warn(d->dev, "no mutex for pipe 0, single pipe\n");
	}
	ret = mdp_direct_bind_pipe(d, mutex_dev);
	put_device(mutex_dev);
	/* No GCE thread is no error: that pipe's frames run from the CPU. */
	if (!ret && mdp_cmdq_open(d))
		dev_info(d->dev, "no GCE thread, frames run from the CPU\n");
	if (!ret && d->p0 && d->p0->mutex)
		mdp_cmdq_open(d->p0);
out:
	mutex_unlock(&lock);
	return ret;
}

static void mdp_direct_route(struct mtk_mdp_direct *d, bool on)
{
	const enum mtk_ddp_comp_id *r = d->pipe->route;
	int i;

	for (i = 0; i + 1 < ARRAY_SIZE(d->pipe->route) &&
		    r[i + 1] != DDP_COMPONENT_ID_MAX; i++)
		if (on)
			mtk_mmsys_ddp_connect(d->mmsys, r[i], r[i + 1]);
		else
			mtk_mmsys_ddp_disconnect(d->mmsys, r[i], r[i + 1]);
}

/* The pipe's three engines on its mutex, single-shot. */
static int mdp_direct_mutex_on(struct mtk_mdp_direct *d)
{
	int i, ret = mtk_mutex_prepare(d->mutex);

	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(d->pipe->mods); i++)
		mtk_mutex_write_mod(d->mutex, d->pipe->mods[i], false);
	mtk_mutex_write_sof(d->mutex, MUTEX_SOF_IDX_SINGLE_MODE);
	return 0;
}

static void mdp_direct_mutex_off(struct mtk_mdp_direct *d)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(d->pipe->mods); i++)
		mtk_mutex_write_mod(d->mutex, d->pipe->mods[i], true);
	mtk_mutex_unprepare(d->mutex);
}

int mtk_mdp_direct_process(struct mtk_mdp_ctx *ctx)
{
	struct mtk_mdp_direct *d = ctx->mdp_dev->direct;
	struct mdp_direct_job j = { };
	u32 limit, n, ostd;
	bool dual = false, cmdq;
	int ret;

	if (!d)
		return -ENODEV;
	ret = mdp_direct_bind(d);
	if (ret)
		return ret;

	ret = mdp_direct_setup(ctx, &j);
	if (ret)
		return ret;

	/* Tiles within the WROT limit. */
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

	ret = mdp_direct_mutex_on(d);
	if (ret)
		return ret;
	mdp_direct_route(d, true);

	if (j.pack)
		mdp_pack_seen = jiffies;
	ostd = j.pack ? direct_pack_ostd :
	       time_before(jiffies, mdp_pack_seen + HZ / 10) ? direct_pack_rgb_ostd : 0;
	if (ostd)
		mdp_direct_ostd(d, ostd, j.pack ? direct_pack_ostd_rd : ostd);

	/* Block-mode YUV, and RGB: pipe 0 takes every other tile. */
	if (n > 1 && direct_dual && !direct_tile_us && d->p0 && !d->p0->dead &&
	    (j.yuv ? j.blk : direct_dual_rgb) && mdp_pipe0_get(d)) {
		if (mdp_direct_mutex_on(d->p0)) {
			pm_runtime_put(mdp_pipe0_dev);
		} else {
			dual = true;
			mdp_direct_route(d->p0, true);
		}
	}

	cmdq = direct_cmdq && !direct_tile_us && mdp_cmdq_ok(d, &j) &&
	       (!dual || mdp_cmdq_ok(d->p0, &j));
	if (cmdq) {
		direct_cmdq_jobs++;
		ret = mdp_cmdq_frame(d, dual, &j, n);
		if (!ret) {
			d->cmdq_fails = 0;
		} else {
			direct_cmdq_fails++;
			dev_warn_ratelimited(d->dev, "GCE packet failed (%d), frame redone from the CPU\n", ret);
			if (++d->cmdq_fails >= MDP_CMDQ_MAX_FAILS) {
				dev_err(d->dev, "GCE packets keep failing, direct_cmdq off\n");
				direct_cmdq = false;
				d->cmdq_fails = 0;
			}
		}
	}
	if (!cmdq || ret)
		ret = mdp_cpu_frame(d, dual, &j, n);

	if (dual) {
		mdp_direct_mutex_off(d->p0);
		mdp_direct_route(d->p0, false);
		/* Both paths failed with pipe 0 in the frame: pipe 1 redoes it alone. */
		if (ret) {
			mdp_direct_reset(d->p0);
			ret = mdp_cpu_frame(d, false, &j, n);
			if (!ret && ++d->p0->strikes >= MDP_PIPE0_STRIKES) {
				d->p0->dead = true;
				dev_err(d->dev, "pipe 0 keeps failing: single pipe until the next boot\n");
			}
		} else {
			d->p0->strikes = 0;
		}
		pm_runtime_put(mdp_pipe0_dev);
	}
	mdp_direct_mutex_off(d);
	mdp_direct_route(d, false);

	if (ret)
		mdp_direct_reset(d);
	if (ostd)
		mdp_direct_ostd(d, MDP_OSTD_DEFAULT, MDP_OSTD_DEFAULT);
	return ret;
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
}

/* This engine's slot in pipe 1 or pipe 0, by its DT alias. */
static void __iomem **mdp_direct_slot(struct mtk_mdp_direct *d, struct mtk_mdp_direct *p0,
				      struct mtk_mdp_comp *comp,
				      struct mtk_mdp_direct **pipe, int *eng)
{
	static const struct { enum mtk_mdp_comp_type type; const char *alias; int id1, id0;
			      size_t off; } map[MDP_ENGINES] = {
		[MDP_RDMA] = { MTK_MDP_RDMA, "mdp-rdma", 1, 0, offsetof(struct mtk_mdp_direct, rdma) },
		[MDP_RSZ] = { MTK_MDP_RSZ, "mdp-rsz", 2, 0, offsetof(struct mtk_mdp_direct, rsz) },
		[MDP_WROT] = { MTK_MDP_WROT, "mdp-wrot", 1, 0, offsetof(struct mtk_mdp_direct, wrot) },
	};
	int i, id;

	for (i = 0; i < ARRAY_SIZE(map); i++) {
		if (comp->type != map[i].type)
			continue;
		id = of_alias_get_id(comp->dev_node, map[i].alias);
		if (id != map[i].id1 && id != map[i].id0)
			continue;
		*pipe = id == map[i].id1 ? d : p0;
		*eng = i;
		return (void __iomem **)((char *)*pipe + map[i].off);
	}
	return NULL;
}

/* How the GCE addresses this engine, and the event it raises when done. */
static void mdp_cmdq_engine(struct mtk_mdp_direct *d, int eng, struct device_node *np)
{
	struct of_phandle_args spec;
	u32 ev;

	if (!of_parse_phandle_with_fixed_args(np, "mediatek,gce-client-reg", 3, 0, &spec)) {
		d->creg[eng].subsys = spec.args[0];
		d->creg[eng].offset = spec.args[1];
		d->creg[eng].size = spec.args[2];
		of_node_put(spec.np);
	}
	if (of_property_read_u32(np, "mediatek,gce-events", &ev))
		return;
	if (eng == MDP_RDMA)
		d->ev_rdma = ev;
	else if (eng == MDP_WROT)
		d->ev_wrot = ev;
}

int mtk_mdp_direct_init(struct mtk_mdp_dev *mdp)
{
	struct device *dev = &mdp->pdev->dev;
	struct mtk_mdp_direct *d, *p0;
	struct mtk_mdp_comp *comp;
	struct resource res;
	int eng;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	p0 = devm_kzalloc(dev, sizeof(*p0), GFP_KERNEL);
	if (!d || !p0)
		return -ENOMEM;
	d->dev = p0->dev = dev;
	d->pipe = &mdp_pipe1;
	p0->pipe = &mdp_pipe0;
	d->ev_rdma = d->ev_wrot = p0->ev_rdma = p0->ev_wrot = -1;

	list_for_each_entry(comp, &mdp->comp_list, node) {
		struct mtk_mdp_direct *pipe;
		void __iomem **slot = mdp_direct_slot(d, p0, comp, &pipe, &eng);

		if (!slot || of_address_to_resource(comp->dev_node, 0, &res))
			continue;
		/* Pipe 0's WROT is also the pipe 0 device's: map, don't request. */
		*slot = devm_ioremap(dev, res.start, resource_size(&res));
		mdp_cmdq_engine(pipe, eng, comp->dev_node);
	}

	if (!d->rdma || !d->rsz || !d->wrot) {
		dev_warn(dev, "direct RGB path unavailable\n");
		return -ENODEV;
	}
	if (p0->rdma && p0->rsz && p0->wrot)
		d->p0 = p0;
	mdp->direct = d;
	dev_info(dev, "direct RGB path: RDMA1 -> RSZ2 -> WROT1%s\n",
		 d->p0 ? ", YUV also on RDMA0 -> RSZ0 -> WROT0" : "");
	return 0;
}

/* Owns the larb0 ports of pipe 0, so the IOMMU translates RDMA0 and WROT0. */
static int mdp_pipe0_probe(struct platform_device *pdev)
{
	struct device_link *link;
	int ret;

	pm_runtime_enable(&pdev->dev);
	/* larb0 is usually already on for the display: push its new port enables now. */
	list_for_each_entry(link, &pdev->dev.links.suppliers, c_node) {
		if (!link->supplier->driver ||
		    strcmp(link->supplier->driver->name, "mtk-smi-larb"))
			continue;
		ret = mtk_smi_larb_sync_ports(link->supplier);
		if (ret) {
			dev_warn(&pdev->dev, "ports not translated (%d): single MDP pipe\n", ret);
			return 0;
		}
	}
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
