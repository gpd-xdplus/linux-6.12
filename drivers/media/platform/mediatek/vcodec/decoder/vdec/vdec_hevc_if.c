// SPDX-License-Identifier: GPL-2.0
/*
 * HEVC decoder for MT8173/MT8176.
 *
 * Like the MPEG-4/H.263 backend next door, this one drives the hardware from
 * the AP: no HEVC firmware exists for this SoC, so the register program the
 * vendor stack issued is reproduced here directly. The VP8 backend is the
 * in-tree precedent for a decoder that writes codec registers itself.
 *
 * Three things about the vendor program are load-bearing and are preserved:
 *
 * - The hardware is reset and the barrel shifter re-armed TWICE per picture,
 *   once by the NAL dispatcher and once by the slice handler, with identical
 *   values. Initialising once per frame produces a different machine.
 * - HEVCVLD+0x90 starts the decode. Everything after it -- the MISC re-arm,
 *   the vdecsys write, the completion and error reads and the hardware break
 *   -- happens after the interrupt, never before it.
 * - The break at MISC+0x100 is a break, not a start, and the vendor issues it
 *   only when the block is still marked active.
 *
 * Output is a plain two-plane 4:2:0 surface: align(w,64) * align(h,64) luma
 * followed by half that of chroma. The compressed mode exists in the hardware
 * but the vendor never turned it on for HEVC.
 */

#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "../vdec_drv_if.h"
#include "../mtk_vcodec_dec.h"
#include "../vdec_drv_base.h"
#include "../../common/mtk_vcodec_intr.h"

/* SYS is a syscon here, reached through mtk_vcodec_write_vdecsys(). */
#define HEVC_SYS_CG			0x000
#define HEVC_SYS_CG_ACTIVE		0x00000010
#define HEVC_SYS_CG_POST		0x00000101
#define HEVC_SYS_SRST			0x018

#define HEVC_MISC_CRC_CON		0x004
#define HEVC_MISC_SYS_SEL		0x084
#define HEVC_MISC_SPEC_CON		0x0c8
#define HEVC_MISC_FUNC_CON		0x0cc
#define HEVC_MISC_DCM_CON		0x0ec
#define HEVC_MISC_SRST			0x0f4
#define HEVC_MISC_BREAK			0x100
#define HEVC_MISC_BREAK_STAT		0x104
#define HEVC_MISC_BREAK_DONE		0x00000011
#define HEVC_MISC_IRQ_CON		0x178
#define HEVC_MISC_CRC			0x17c

/*
 * H265_HAL_GetPDNSetting's default branch. The other branches belong to the
 * UFO and secure paths, neither of which this backend takes.
 */
#define HEVC_PDN_SYS_SEL		0x00000002
#define HEVC_PDN_SPEC_CON		0x000000ff
#define HEVC_PDN_FUNC_CON		0x77e30182
#define HEVC_PDN_IRQ_CON		0xfffffa60

#define HEVC_VLD_BS_BASE		0x0b0
#define HEVC_VLD_BS_BASE64		0x0b4
#define HEVC_VLD_BS_END64		0x0b8
#define HEVC_VLD_FETCH			0x08c
#define HEVC_VLD_FETCH_INIT		0x00100000
#define HEVC_VLD_FETCH_SHIFT		0x00800000
#define HEVC_VLD_FETCH_STAT		0x0e8
#define HEVC_VLD_BS_CON			0x0ec
#define HEVC_VLD_PROC_STAT		0x0f4
#define HEVC_VLD_SRST			0x108
#define HEVC_VLD_BS_END			0x110
#define HEVC_VLD_SLICE_CNT		0x120

/* HEVCVLD, window 0x16028000 -- the one the devicetree never claimed. */
/*
 * HEVCVLD is also the bitstream reader the vendor parses slice headers with,
 * and the offset IS the operation:
 *
 *   +0x00        peek the next 32 bits, MSB-aligned; consumes nothing
 *   +(n << 2)    consume n bits, n = 1..31
 *   +0x80        consume 32 bits
 *   +0x98        consume one ue(v) and return its code number
 *   +0x9c        consume one se(v) and return its value
 *
 * A fixed-width u(n) is therefore the peek shifted down by 32 - n followed by
 * the consuming read, which is exactly what the vendor's own helper does.
 */
#define HEVC_HEV_BS_WIN			0x000
#define HEVC_HEV_BS_SKIP32		0x080
#define HEVC_HEV_BS_CNT			0x088
#define HEVC_HEV_BS_CNT_RST		0x00000100
#define HEVC_HEV_BS_UE			0x098
#define HEVC_HEV_BS_SE			0x09c
#define HEVC_HEV_BS_CTRL		0x084
#define HEVC_HEV_BS_CTRL_SCAN		0x00000010
#define HEVC_HEV_BS_BITPOS		0x00000700
#define HEVC_HEV_PARSE_CON		0x0bc
#define HEVC_HEV_START			0x090
#define HEVC_HEV_SCAN			0x094
#define HEVC_HEV_SCAN_BUSY		0x00000100
#define HEVC_HEV_SPS0			0x0a0
#define HEVC_HEV_SPS1			0x0a4
#define HEVC_HEV_SPS2			0x0a8
#define HEVC_HEV_PPS0			0x0ac
#define HEVC_HEV_PPS1			0x0b0
#define HEVC_HEV_PPS2			0x0b4
#define HEVC_HEV_PPS3			0x0b8
#define HEVC_HEV_SHDR0			0x0c0
#define HEVC_HEV_SHDR1			0x0c4
#define HEVC_HEV_SHDR2			0x0c8
#define HEVC_HEV_SHDR3			0x0cc
#define HEVC_HEV_NAL_LEN		0x0d0
#define HEVC_HEV_NAL_CON		0x0d4
#define HEVC_HEV_ERR_MASK		0x0e0
#define HEVC_HEV_ERR_STAT0		0x0e4
#define HEVC_HEV_ERR_STAT1		0x0e8
#define HEVC_HEV_SHDR4			0x0f4
#define HEVC_HEV_LCU_XY			0x12c
#define HEVC_HEV_TILE_COL		0x140
#define HEVC_HEV_TILE_COL_OVF		0x1c0
#define HEVC_HEV_TILE_ROW		0x180
#define HEVC_HEV_TILE_ROW_OVF		0x1d0

#define HEVC_MC_REF0_Y			0x45c
#define HEVC_MC_REF1_Y			0x4dc
#define HEVC_MC_REF0_C			0xbe0
#define HEVC_MC_REF1_C			0xc60
#define HEVC_MC_PIC_W			0x208
#define HEVC_MC_PIC_H			0x20c
#define HEVC_MC_OUT_EN			0x220
#define HEVC_MC_OUT_Y			0x224
#define HEVC_MC_OUT_C			0x228
#define HEVC_MC_OUT_STRIDE		0x22c
#define HEVC_MC_FMT			0x238
#define HEVC_MC_OUT_CON			0x250
#define HEVC_MC_OUT_W			0x260
#define HEVC_MC_OUT_H			0x264
#define HEVC_MC_C_OFFSET		0x934
#define HEVC_MC_STRIDE			0x980
#define HEVC_MC_UFO_CON			0xa60
#define HEVC_MC_PIC_CON			0xaf8
#define HEVC_MC_REF_EN			0xb5c

#define HEVC_MV_REF0			0x000
#define HEVC_MV_REF1			0x040
#define HEVC_MV_OUT			0x20c
#define HEVC_MV_EC			0x210
#define HEVC_MV_POC_BASE		0x320
#define HEVC_MV_LIST0			0x338
#define HEVC_MV_LIST1			0x378

#define HEVC_PP_REF_CON			0x040
#define HEVC_PP_PIC_CON			0x630

/* Session constants the vendor writes verbatim on every frame. */
#define HEVC_VLD_BS_CON_VAL		0x10000000
#define HEVC_HEV_NAL_CON_VAL		0x04011d01
#define HEVC_PP_REF_CON_VAL		0x00007011
#define HEVC_MC_PIC_CON_SET		0x00000100

#define HEVC_REF_CNT			16
#define HEVC_DPB_CNT			17
#define HEVC_BS_SLACK			0x200

struct vdec_hevc_hw_reg_base {
	void __iomem *misc;
	void __iomem *vld;
	void __iomem *top;	/* VLDTOP: VLD + 0x800, a separate DT region */
	void __iomem *mc;
	void __iomem *mv;	/* HEVCMV */
	void __iomem *pp;
	void __iomem *hev;	/* HEVCVLD */
};

/* One decoded picture buffer slot, in the shape the register program reads. */
struct vdec_hevc_fb {
	dma_addr_t y;
	dma_addr_t mv;
	u32 c_offset;
	int poc;
	bool used;
};

/*
 * Everything the register program is told about the stream. The geometry and
 * the addresses are computed; the four packed configuration words are the
 * vendor's bit-packed SPS/PPS/slice-header summaries, whose field mapping is
 * recorded but not yet decomposed -- see the comment on hevc_parse_headers().
 */
struct vdec_hevc_hdr {
	unsigned int width;
	unsigned int height;
	unsigned int log2_ctb_size;
	unsigned int ctb_cols;
	unsigned int ctb_rows;
	unsigned int nal_len;
	bool tiles_enabled;

	u32 sps[3];		/* HEVCVLD +0xa0, +0xa4, +0xa8 */
	u32 pps[4];		/* HEVCVLD +0xac .. +0xb8 */
	u32 shdr[5];		/* HEVCVLD +0xc0, +0xc4, +0xc8, +0xcc, +0xf4 */
	u32 vldtop[4];		/* VLDTOP +0x68, +0x70, +0x94, +0x100 */
	u32 tile_cols[17];	/* HEVCVLD +0x140.. and the +0x1c0 overflow word */
	u32 tile_rows[17];	/* HEVCVLD +0x180.. and the +0x1d0 overflow word */

	u8 ref_idx0[HEVC_REF_CNT];
	u8 ref_idx1[HEVC_REF_CNT];
	u8 ref_poc0[HEVC_REF_CNT];
	u8 ref_poc1[HEVC_REF_CNT];
	u8 ec_ref_idx;
};

struct vdec_hevc_inst {
	struct vdec_hevc_hw_reg_base reg_base;
	struct vdec_pic_info pic_info;
	struct mtk_vcodec_dec_ctx *ctx;
	struct vdec_hevc_hdr hdr;
	struct vdec_hevc_fb dpb[HEVC_DPB_CNT];
	struct vdec_fb *disp_fb;
	struct mtk_vcodec_mem bs_buf;
	struct mtk_vcodec_mem mv_buf[HEVC_DPB_CNT];
	bool bufs_valid;
	unsigned int cur_slot;
	unsigned int frm_cnt;
};

static void hevc_w(void __iomem *base, unsigned int reg, u32 val)
{
	writel(val, base + reg);
}

/*
 * The bitstream reader. These land ahead of the slice-header parser that will
 * use them; the interface they wrap is settled from the vendor disassembly.
 */
static u32 __maybe_unused hevc_bs_peek(struct vdec_hevc_inst *inst)
{
	return readl(inst->reg_base.hev + HEVC_HEV_BS_WIN);
}

static void __maybe_unused hevc_bs_skip(struct vdec_hevc_inst *inst,
					unsigned int n)
{
	void __iomem *hev = inst->reg_base.hev;
	unsigned int i;

	for (i = 0; i < n >> 5; i++)
		readl(hev + HEVC_HEV_BS_SKIP32);

	readl(hev + ((n & 0x1f) << 2));
}

/* u(n): the top n bits of the window, then consume them. */
static u32 __maybe_unused hevc_bs_u(struct vdec_hevc_inst *inst, unsigned int n)
{
	u32 val = hevc_bs_peek(inst) >> (32 - n);

	hevc_bs_skip(inst, n);

	return val;
}

static bool __maybe_unused hevc_bs_flag(struct vdec_hevc_inst *inst)
{
	return hevc_bs_u(inst, 1);
}

static u32 __maybe_unused hevc_bs_ue(struct vdec_hevc_inst *inst)
{
	return readl(inst->reg_base.hev + HEVC_HEV_BS_UE);
}

static s32 __maybe_unused hevc_bs_se(struct vdec_hevc_inst *inst)
{
	return readl(inst->reg_base.hev + HEVC_HEV_BS_SE);
}

/* rbsp_trailing_bits: consume up to the next byte boundary. */
static void __maybe_unused hevc_bs_byte_align(struct vdec_hevc_inst *inst)
{
	void __iomem *hev = inst->reg_base.hev;
	u32 pos = (readl(hev + HEVC_HEV_BS_CTRL) & HEVC_HEV_BS_BITPOS) >> 8;

	if (pos)
		hevc_bs_skip(inst, 8 - pos);
	else
		readl(hev + 0x020);
}

static void __maybe_unused hevc_bs_reset_count(struct vdec_hevc_inst *inst)
{
	void __iomem *hev = inst->reg_base.hev;
	u32 v = readl(hev + HEVC_HEV_BS_CNT);

	hevc_w(hev, HEVC_HEV_BS_CNT, v | HEVC_HEV_BS_CNT_RST);
	hevc_w(hev, HEVC_HEV_BS_CNT, v & ~HEVC_HEV_BS_CNT_RST);
}

/* Advance the reader to the next start code; the scan bit clears when done. */
static bool __maybe_unused hevc_bs_next_start_code(struct vdec_hevc_inst *inst)
{
	void __iomem *hev = inst->reg_base.hev;
	unsigned int i;

	hevc_w(hev, HEVC_HEV_BS_CTRL,
	       readl(hev + HEVC_HEV_BS_CTRL) | HEVC_HEV_BS_CTRL_SCAN);
	hevc_w(hev, HEVC_HEV_SCAN, HEVC_HEV_SCAN_BUSY);

	for (i = 0; i < 100000; i++) {
		if (!(readl(hev + HEVC_HEV_SCAN) & HEVC_HEV_SCAN_BUSY))
			return true;
		cpu_relax();
	}

	return false;
}

/*
 * The vendor's two bitstream-engine handshakes. Both spin on bit 0 with the
 * vendor's own iteration caps; a timeout is reported and the caller carries
 * on, exactly as the library does.
 */
static bool hevc_poll_bit0(void __iomem *base, unsigned int reg,
			   unsigned int limit)
{
	unsigned int i;

	for (i = 0; i < limit; i++) {
		if (readl(base + reg) & 1)
			return true;
		cpu_relax();
	}

	return false;
}

/*
 * mtk_vcodec_get_reg_addr() only range-checks the index, and the device struct
 * is zero-allocated, so a window the devicetree never populated returns NULL.
 * HEVCVLD is the one that has to be added to the node; fail here, named.
 */
static int vdec_hevc_get_hw_reg_base(struct vdec_hevc_inst *inst)
{
	void __iomem **reg_base = inst->ctx->dev->reg_base;

	inst->reg_base.misc = mtk_vcodec_get_reg_addr(reg_base, VDEC_MISC);
	inst->reg_base.vld = mtk_vcodec_get_reg_addr(reg_base, VDEC_LD);
	inst->reg_base.top = mtk_vcodec_get_reg_addr(reg_base, VDEC_TOP);
	inst->reg_base.mc = mtk_vcodec_get_reg_addr(reg_base, VDEC_CM);
	inst->reg_base.mv = mtk_vcodec_get_reg_addr(reg_base, VDEC_AV);
	inst->reg_base.pp = mtk_vcodec_get_reg_addr(reg_base, VDEC_PP);
	inst->reg_base.hev = mtk_vcodec_get_reg_addr(reg_base, VDEC_HEV);

	if (!inst->reg_base.misc || !inst->reg_base.vld ||
	    !inst->reg_base.top || !inst->reg_base.mc || !inst->reg_base.mv ||
	    !inst->reg_base.pp || !inst->reg_base.hev) {
		mtk_v4l2_vdec_err(inst->ctx, "vdec: missing register window for HEVC");
		return -ENODEV;
	}

	return 0;
}

/* H265_HAL_ResetHW. Runs twice per picture, with identical values. */
static void hevc_reset_hw(struct vdec_hevc_inst *inst)
{
	void __iomem *misc = inst->reg_base.misc;
	void __iomem *vld = inst->reg_base.vld;
	u32 stat = readl(vld + HEVC_VLD_PROC_STAT);

	/* if (VDEC_PROCESS_FLAG) wait (VDEC_BITS_PROC_NOP) -- the vendor's own note. */
	if (stat & 0x100)
		hevc_poll_bit0(vld, HEVC_VLD_PROC_STAT, 50000);

	hevc_w(vld, HEVC_VLD_SRST, 0x00000101);
	hevc_w(misc, HEVC_MISC_SRST, 0x00000000);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000101);
	hevc_w(misc, HEVC_MISC_SPEC_CON, HEVC_PDN_SPEC_CON);
	hevc_w(misc, HEVC_MISC_FUNC_CON, HEVC_PDN_FUNC_CON);
	hevc_w(misc, HEVC_MISC_IRQ_CON, HEVC_PDN_IRQ_CON);
	hevc_w(misc, HEVC_MISC_SYS_SEL, HEVC_PDN_SYS_SEL);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000000);
	mtk_vcodec_write_vdecsys(inst->ctx, HEVC_SYS_SRST, 0x00000001);
	hevc_w(misc, HEVC_MISC_DCM_CON, 0x00000001);
	hevc_w(misc, HEVC_MISC_CRC_CON, 0x00000100);
}

/*
 * H265_HAL_InitH265BarrelShift(er). The window is handed over twice in both
 * unit scales: the 64-byte form and the byte form, which the traces show are
 * always the same address.
 */
static void hevc_init_bs(struct vdec_hevc_inst *inst, unsigned int consumed)
{
	void __iomem *vld = inst->reg_base.vld;
	void __iomem *hev = inst->reg_base.hev;
	u32 base = (u32)inst->bs_buf.dma_addr;
	u32 end = base + inst->bs_buf.size;

	hevc_w(hev, HEVC_HEV_BS_CTRL, 0x00000001);
	hevc_w(vld, HEVC_VLD_BS_CON, HEVC_VLD_BS_CON_VAL);
	hevc_w(vld, HEVC_VLD_BS_BASE64, base >> 6);
	hevc_w(vld, HEVC_VLD_BS_END64, end >> 6);

	hevc_poll_bit0(vld, HEVC_VLD_PROC_STAT, 50000);

	hevc_w(vld, HEVC_VLD_BS_BASE, base + consumed);
	hevc_w(vld, HEVC_VLD_BS_END, end & ~0x3fU);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000100);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000000);
	hevc_w(vld, HEVC_VLD_FETCH, HEVC_VLD_FETCH_INIT);

	if (!hevc_poll_bit0(vld, HEVC_VLD_FETCH_STAT, 50000))
		mtk_vdec_err(inst->ctx, "HEVC INI_FETCH timeout");

	hevc_w(vld, HEVC_VLD_FETCH, HEVC_VLD_FETCH_SHIFT);
}

/*
 * H265_HAL_SetRefPicListReg. Two mirrored passes over the sixteen reference
 * slots, preceded by the error-concealment pass, which the vendor runs on
 * every picture and not only on a missing reference.
 */
static void hevc_set_ref_pic_list_reg(struct vdec_hevc_inst *inst)
{
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	void __iomem *mc = inst->reg_base.mc;
	void __iomem *mv = inst->reg_base.mv;
	void __iomem *hev = inst->reg_base.hev;
	struct vdec_hevc_fb *ec = &inst->dpb[hdr->ec_ref_idx];
	unsigned int i;

	hevc_w(mc, HEVC_MC_UFO_CON, 0x00000000);

	/* Error-concealment reference: one slot, written into every slot's first word. */
	hevc_w(mc, HEVC_MC_REF1_Y, (u32)ec->y);
	hevc_w(mc, HEVC_MC_REF0_Y, (u32)ec->y);
	hevc_w(mc, HEVC_MC_REF0_C, (u32)ec->y + ec->c_offset);
	hevc_w(mc, HEVC_MC_REF1_C, (u32)ec->y + ec->c_offset);
	hevc_w(mv, HEVC_MV_REF0, (u32)ec->mv >> 4);
	hevc_w(mv, HEVC_MV_REF1, (u32)ec->mv >> 4);

	hevc_w(hev, HEVC_HEV_ERR_MASK, 0xfffefffb);
	hevc_w(hev, HEVC_HEV_NAL_LEN, hdr->nal_len + 5);
	hevc_w(hev, HEVC_HEV_NAL_CON, HEVC_HEV_NAL_CON_VAL);
	hevc_w(inst->reg_base.pp, HEVC_PP_REF_CON, HEVC_PP_REF_CON_VAL);
	hevc_w(mv, HEVC_MV_EC, (u32)ec->mv >> 4);

	hevc_w(mv, HEVC_MV_POC_BASE, inst->dpb[inst->cur_slot].poc);
	hevc_w(mv, HEVC_MV_OUT, (u32)inst->dpb[inst->cur_slot].mv >> 4);
	hevc_w(mc, HEVC_MC_REF_EN, 0x00000001);

	for (i = 0; i < HEVC_REF_CNT; i++) {
		struct vdec_hevc_fb *fb = &inst->dpb[hdr->ref_idx0[i]];

		hevc_w(mv, HEVC_MV_REF0 + 4 * i, (u32)fb->mv >> 4);
		hevc_w(mc, HEVC_MC_REF0_Y + 4 * i, (u32)fb->y);
		hevc_w(mc, HEVC_MC_REF0_C + 4 * i, (u32)fb->y + fb->c_offset);
		/* bits[12:8] = slot + 1, bits[7:0] = POC lsb. */
		hevc_w(mv, HEVC_MV_LIST0 + 4 * i,
		       (((hdr->ref_idx0[i] + 1) << 8) & 0x1f00) | hdr->ref_poc0[i]);
	}

	for (i = 0; i < HEVC_REF_CNT; i++) {
		struct vdec_hevc_fb *fb = &inst->dpb[hdr->ref_idx1[i]];

		hevc_w(mv, HEVC_MV_REF1 + 4 * i, (u32)fb->mv >> 4);
		hevc_w(mc, HEVC_MC_REF1_Y + 4 * i, (u32)fb->y);
		hevc_w(mc, HEVC_MC_REF1_C + 4 * i, (u32)fb->y + fb->c_offset);
		hevc_w(mv, HEVC_MV_LIST1 + 4 * i,
		       (((hdr->ref_idx1[i] + 1) << 8) & 0x1f00) | hdr->ref_poc1[i]);
	}
}

/*
 * H265_HAL_SetPicInfoReg. The output Y address goes out twice at two different
 * scales: alone shifted by 9, and combined with the chroma offset shifted by 8.
 */
static void hevc_set_pic_info_reg(struct vdec_hevc_inst *inst,
				  struct vdec_fb *fb)
{
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	void __iomem *mc = inst->reg_base.mc;
	unsigned int ctb = 1U << hdr->log2_ctb_size;
	u32 y = (u32)fb->base_y.dma_addr;
	u32 c_off = inst->pic_info.fb_sz[0];
	u32 stride = ALIGN(hdr->width, 64) >> 4;

	hevc_w(mc, HEVC_MC_PIC_CON,
	       readl(mc + HEVC_MC_PIC_CON) | HEVC_MC_PIC_CON_SET);
	hevc_w(mc, HEVC_MC_PIC_W, hdr->width);
	hevc_w(mc, HEVC_MC_PIC_H, hdr->height);
	hevc_w(mc, HEVC_MC_STRIDE, stride);
	hevc_w(mc, HEVC_MC_C_OFFSET, c_off);
	hevc_w(mc, HEVC_MC_OUT_EN, 0x00000001);
	hevc_w(mc, HEVC_MC_OUT_Y, y >> 9);
	hevc_w(mc, HEVC_MC_OUT_C, (y + c_off) >> 8);
	hevc_w(mc, HEVC_MC_OUT_STRIDE, ALIGN(hdr->width, ctb) >> 4);
	hevc_w(mc, HEVC_MC_FMT, 0x00000003);
	hevc_w(mc, HEVC_MC_OUT_CON, 0x00000001);
	hevc_w(mc, HEVC_MC_OUT_W, stride - 1);
	hevc_w(mc, HEVC_MC_OUT_H, (ALIGN(hdr->height, ctb) >> 4) - 1);
}

/*
 * H265_HAL_SetTilesInfo. Thirty-four words of column and row bitmaps, written
 * in the vendor's interleaved order: the column overflow bucket sits between
 * the column block and the row block, not after them.
 */
static void hevc_set_tiles_info(struct vdec_hevc_inst *inst)
{
	const u32 *cols = inst->hdr.tile_cols;
	const u32 *rows = inst->hdr.tile_rows;
	void __iomem *hev = inst->reg_base.hev;
	unsigned int i;

	for (i = 0; i < 16; i++)
		hevc_w(hev, HEVC_HEV_TILE_COL + 4 * i, cols[i]);
	hevc_w(hev, HEVC_HEV_TILE_COL_OVF, cols[16]);
	for (i = 0; i < 16; i++)
		hevc_w(hev, HEVC_HEV_TILE_ROW + 4 * i, rows[i]);
	hevc_w(hev, HEVC_HEV_TILE_ROW_OVF, rows[16]);
}

/*
 * The four parameter-set writers, in the vendor's order. Each word is packed
 * by the parser; the register offsets and their order are what this reproduces.
 */
static void hevc_set_param_regs(struct vdec_hevc_inst *inst)
{
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	void __iomem *hev = inst->reg_base.hev;
	void __iomem *top = inst->reg_base.top;

	hevc_w(inst->reg_base.pp, HEVC_PP_PIC_CON, 0x00000000);

	hevc_w(hev, HEVC_HEV_SHDR0, hdr->shdr[0]);
	hevc_w(hev, HEVC_HEV_SHDR1, hdr->shdr[1]);
	hevc_w(hev, HEVC_HEV_SHDR2, hdr->shdr[2]);
	hevc_w(hev, HEVC_HEV_SHDR3, hdr->shdr[3]);
	hevc_w(hev, HEVC_HEV_SHDR4, hdr->shdr[4]);

	hevc_w(top, 0x068, hdr->vldtop[0]);
	hevc_w(top, 0x070, hdr->vldtop[1]);
	hevc_w(top, 0x094, hdr->vldtop[2]);
	hevc_w(top, 0x100, hdr->vldtop[3]);
	hevc_w(hev, HEVC_HEV_SPS0, hdr->sps[0]);
	hevc_w(hev, HEVC_HEV_SPS1, hdr->sps[1]);
	hevc_w(hev, HEVC_HEV_SPS2, hdr->sps[2]);

	hevc_w(hev, HEVC_HEV_PPS0, hdr->pps[0]);
	hevc_w(hev, HEVC_HEV_PPS1, hdr->pps[1]);
	hevc_w(hev, HEVC_HEV_PPS2, hdr->pps[2]);
	hevc_w(hev, HEVC_HEV_PPS3, hdr->pps[3]);

	if (hdr->tiles_enabled)
		hevc_set_tiles_info(inst);
}

/* (e8 | e4) & e0 -- e0 is the enable mask, the other two are status. */
static u32 hevc_err_msg(struct vdec_hevc_inst *inst)
{
	void __iomem *hev = inst->reg_base.hev;

	return (readl(hev + HEVC_HEV_ERR_STAT1) |
		readl(hev + HEVC_HEV_ERR_STAT0)) &
	       readl(hev + HEVC_HEV_ERR_MASK);
}

/* Complete iff the last decoded CTB is the bottom-right one. */
static bool hevc_is_complete(struct vdec_hevc_inst *inst)
{
	u32 xy = readl(inst->reg_base.hev + HEVC_HEV_LCU_XY);

	return (xy & 0xffff) >= inst->hdr.ctb_cols - 1 &&
	       (xy >> 16) >= inst->hdr.ctb_rows - 1;
}

/*
 * The vendor's hardware break, issued only when the block is still marked
 * active after the wait. The 20 ms cap on the status poll is the vendor's.
 */
static void hevc_break_hw(struct vdec_hevc_inst *inst)
{
	unsigned int cg = 0, i;

	regmap_read(inst->ctx->dev->vdecsys_regmap, HEVC_SYS_CG, &cg);
	if (!(cg & HEVC_SYS_CG_ACTIVE))
		return;

	hevc_w(inst->reg_base.misc, HEVC_MISC_BREAK, 0x00000001);
	for (i = 0; i < 20; i++) {
		u32 st = readl(inst->reg_base.misc + HEVC_MISC_BREAK_STAT);

		if ((st & HEVC_MISC_BREAK_DONE) == HEVC_MISC_BREAK_DONE)
			return;
		udelay(1000);
	}
	mtk_vdec_err(inst->ctx, "HEVC HW break did not complete");
}

static void vdec_hevc_plane_sizes(struct vdec_hevc_inst *inst,
				  unsigned int w, unsigned int h)
{
	struct vdec_pic_info *pi = &inst->pic_info;

	pi->pic_w = w;
	pi->pic_h = h;
	pi->buf_w = ALIGN(w, 64);
	pi->buf_h = ALIGN(h, 64);
	pi->cap_fourcc = V4L2_PIX_FMT_MT21C;

	/* Plain two-plane 4:2:0: the compressed mode is never enabled here. */
	pi->fb_sz[0] = pi->buf_w * pi->buf_h;
	pi->fb_sz[1] = pi->fb_sz[0] / 2;
}

/*
 * The per-slot colocated motion-vector buffer, at the vendor's size and
 * alignment. One per DPB slot, allocated once the geometry is known.
 */
static int vdec_hevc_alloc_bufs(struct vdec_hevc_inst *inst,
				unsigned int w, unsigned int h)
{
	unsigned int bw = ALIGN(w, 64), bh = ALIGN(h, 64);
	unsigned int sz = (bw >> 4) * (bh >> 4) * 64 + 0x200;
	int i, ret;

	vdec_hevc_plane_sizes(inst, w, h);

	for (i = 0; i < HEVC_DPB_CNT; i++) {
		if (inst->mv_buf[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);
		inst->mv_buf[i].size = ALIGN(sz, 0x1000);
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->mv_buf[i]);
		if (ret)
			return ret;
		inst->dpb[i].mv = inst->mv_buf[i].dma_addr;
		inst->dpb[i].c_offset = inst->pic_info.fb_sz[0];
	}

	inst->bufs_valid = true;

	return 0;
}

static void vdec_hevc_free_bufs(struct vdec_hevc_inst *inst)
{
	int i;

	mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	for (i = 0; i < HEVC_DPB_CNT; i++)
		mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);

	inst->bufs_valid = false;
}

static int hevc_stage_bitstream(struct vdec_hevc_inst *inst,
				struct mtk_vcodec_mem *bs)
{
	int ret;

	if (inst->bs_buf.va && inst->bs_buf.size < bs->size + HEVC_BS_SLACK) {
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
		inst->bs_buf.va = NULL;
	}
	if (!inst->bs_buf.va) {
		inst->bs_buf.size = bs->size + HEVC_BS_SLACK;
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->bs_buf);
		if (ret)
			return ret;
	}

	memcpy(inst->bs_buf.va, bs->va, bs->size);
	memset(inst->bs_buf.va + bs->size, 0, HEVC_BS_SLACK);

	return 0;
}

/*
 * The one piece the captures do not supply. The reader above is the vendor's
 * and is settled; what is missing is the walk over the parameter sets and the
 * slice header that fills the packed words this program writes. Until that
 * exists the decoder programs nothing and says so, rather than presenting a
 * frame it never decoded.
 */
static int hevc_parse_headers(struct vdec_hevc_inst *inst,
			      struct mtk_vcodec_mem *bs)
{
	return -EOPNOTSUPP;
}

static int vdec_hevc_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_hevc_inst *inst;
	int ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	ctx->ap_driven = true;

	ret = vdec_hevc_get_hw_reg_base(inst);
	if (ret) {
		kfree(inst);
		return ret;
	}

	ctx->drv_handle = inst;

	return 0;
}

static int vdec_hevc_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			    struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_hevc_inst *inst = h_vdec;
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	void __iomem *hev = inst->reg_base.hev;
	u32 err;
	int ret;

	*res_chg = false;

	/* bs NULL means flush; nothing is queued behind this decoder. */
	if (!bs)
		return 0;

	ret = hevc_stage_bitstream(inst, bs);
	if (ret)
		return ret;

	ret = hevc_parse_headers(inst, bs);
	if (ret)
		return ret;

	if (hdr->width != inst->pic_info.pic_w ||
	    hdr->height != inst->pic_info.pic_h || !inst->bufs_valid) {
		ret = vdec_hevc_alloc_bufs(inst, hdr->width, hdr->height);
		if (ret)
			return ret;
		*res_chg = true;
		if (!fb)
			return 0;
	}

	if (!fb)
		return 0;

	inst->dpb[inst->cur_slot].y = fb->base_y.dma_addr;

	/*
	 * Twice, and not as a precaution: the NAL dispatcher arms the hardware
	 * and the slice handler arms it again with the same values.
	 */
	hevc_reset_hw(inst);
	hevc_init_bs(inst, 0);
	hevc_reset_hw(inst);
	hevc_init_bs(inst, 0);

	hevc_set_ref_pic_list_reg(inst);
	hevc_set_pic_info_reg(inst, fb);
	hevc_set_param_regs(inst);

	readl(hev + HEVC_HEV_BS_WIN);
	hevc_w(hev, HEVC_HEV_START, 0x00000001);

	if (mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
					 WAIT_INTR_TIMEOUT_MS, 0))
		mtk_vdec_err(inst->ctx, "HEVC decode timed out");

	/* Post-decode, in the vendor's order. None of it may precede the wait. */
	hevc_w(inst->reg_base.misc, HEVC_MISC_SPEC_CON, HEVC_PDN_SPEC_CON);
	hevc_w(inst->reg_base.misc, HEVC_MISC_FUNC_CON, HEVC_PDN_FUNC_CON);
	mtk_vcodec_write_vdecsys(inst->ctx, HEVC_SYS_CG, HEVC_SYS_CG_POST);

	err = hevc_err_msg(inst);
	if (err || !hevc_is_complete(inst))
		mtk_vdec_err(inst->ctx, "HEVC picture incomplete, err=0x%08x", err);

	readl(inst->reg_base.vld + HEVC_VLD_SLICE_CNT);

	hevc_break_hw(inst);

	inst->frm_cnt++;
	inst->disp_fb = fb;
	inst->cur_slot = (inst->cur_slot + 1) % HEVC_DPB_CNT;

	return 0;
}

static int vdec_hevc_get_param(void *h_vdec, enum vdec_get_param_type type,
			       void *out)
{
	struct vdec_hevc_inst *inst = h_vdec;

	switch (type) {
	case GET_PARAM_DISP_FRAME_BUFFER:
		*(struct vdec_fb **)out = inst->disp_fb;
		inst->disp_fb = NULL;
		break;
	case GET_PARAM_FREE_FRAME_BUFFER:
		*(struct vdec_fb **)out = NULL;
		break;
	case GET_PARAM_PIC_INFO:
		*(struct vdec_pic_info *)out = inst->pic_info;
		break;
	case GET_PARAM_CROP_INFO: {
		struct v4l2_rect *cr = out;

		cr->left = 0;
		cr->top = 0;
		cr->width = inst->pic_info.pic_w;
		cr->height = inst->pic_info.pic_h;
		break;
	}
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = HEVC_DPB_CNT;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void vdec_hevc_deinit(void *h_vdec)
{
	struct vdec_hevc_inst *inst = h_vdec;

	if (!inst)
		return;

	vdec_hevc_free_bufs(inst);
	kfree(inst);
}

const struct vdec_common_if vdec_hevc_if = {
	.init		= vdec_hevc_init,
	.decode		= vdec_hevc_decode,
	.get_param	= vdec_hevc_get_param,
	.deinit		= vdec_hevc_deinit,
};
