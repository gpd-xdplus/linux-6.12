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
 * Output is two-plane 4:2:0 in 16x32 blocks over align(w,64) * align(h,64).
 * By default it is the compressed (UFO) form, the MT21C the H.264 firmware
 * writes and the MDP converts: each plane's data is followed by its table of
 * per-block lengths. The vendor built this path but never enabled it for
 * HEVC; hevc_ufo=0 gives the plain MM21 layout instead.
 */

#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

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
#define HEVC_MISC_IRQ_CFG		0x0a4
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
/* The same branch with UFO on: its units are no longer powered down. */
#define HEVC_PDN_FUNC_CON_UFO		0x35e30182
#define HEVC_PDN_IRQ_CON_UFO		0xfffffa20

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
#define HEVC_HEV_SCAN_PRED_W		0x00000001
#define HEVC_HEV_SCAN_RPL_MOD		0x00000010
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
#define HEVC_MC_UFO_Y_TAB		0xae8
#define HEVC_MC_UFO_C_TAB		0xaec
#define HEVC_MC_UFO_Y_OFF		0xce4
#define HEVC_MC_UFO_C_OFF		0xce8
#define HEVC_MC_UFO_ON			0x00000011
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
#define HEVC_PP_PIC_CON			0x630	/* scaling_list_enabled_flag */
#define HEVC_PP_SL_DC0			0x634
#define HEVC_PP_SL_DC1			0x638
#define HEVC_PP_SL_LOAD			0x504
#define HEVC_VLD_SL_IDX			0x260
#define HEVC_VLD_SL_DATA		0x264
#define HEVC_PP_UFO_EN			0xc8c

/* Session constants the vendor writes verbatim on every frame. */
#define HEVC_VLD_BS_CON_VAL		0x10000000
#define HEVC_HEV_NAL_CON_VAL		0x04011d01
#define HEVC_PP_REF_CON_VAL		0x00007011
#define HEVC_MC_PIC_CON_SET		0x00000100

#define HEVC_REF_CNT			16
#define HEVC_DPB_CNT			17
#define HEVC_BS_MIN_SIZE		(1024 * 1024)
/* Microseconds to let the bits processor return to NOP before the reader. */
#define HEVC_BS_IDLE_US			200
#define HEVC_BS_SLACK			0x200

#define HEVC_SLICE_B			0
#define HEVC_SLICE_P			1
#define HEVC_SLICE_I			2

#define HEVC_MAX_REFS			16
#define HEVC_MAX_RPS			64
#define HEVC_MAX_TILE_COLS		20
#define HEVC_MAX_TILE_ROWS		22
#define HEVC_MAX_LT			32
#define HEVC_MAX_DIM			4096
#define HEVC_MAX_SPS			16
#define HEVC_MAX_PPS			64
#define HEVC_MV_LT_FLAGS		0x324
#define HEVC_MV_LT_SLOTS		0x328

/* Scaling factors in raster order (8x8 base for 16x16 and 32x32), and their DC. */
struct hevc_scaling_list {
	u8 coef[4][6][64];
	u8 dc[4][6];
};

/* Lists per size: 4x4, 8x8, 16x16, 32x32 (two, intra and inter). */
static const unsigned int hevc_sl_num[4] = { 6, 6, 6, 2 };

/* One short-term reference picture set, in the spec's ordering. */
struct hevc_rps {
	s32 delta_poc[HEVC_MAX_REFS];
	u8 used[HEVC_MAX_REFS];
	u8 num_negative;
	u8 num_positive;
	u8 ref_total;		/* predicted sets: NumDeltaPocs of the reference set */
};

struct hevc_sps {
	bool valid;
	unsigned int chroma_format_idc;
	unsigned int width;
	unsigned int height;
	unsigned int bit_depth_luma_minus8;
	unsigned int bit_depth_chroma_minus8;
	unsigned int crop_w;
	unsigned int crop_h;
	unsigned int crop_left;
	unsigned int crop_top;
	unsigned int log2_max_poc_lsb;
	unsigned int max_dec_pic_buffering;
	unsigned int max_num_reorder;
	unsigned int log2_min_cb;
	unsigned int log2_ctb;
	unsigned int log2_min_tb;
	unsigned int log2_max_tb;
	unsigned int max_tr_depth_inter;
	unsigned int max_tr_depth_intra;
	unsigned int pcm_bd_luma_minus1;
	unsigned int pcm_bd_chroma_minus1;
	unsigned int log2_min_pcm_cb;
	unsigned int log2_max_pcm_cb;
	unsigned int log2_diff_pcm_cb;
	unsigned int num_st_rps;
	unsigned int num_lt_sps;
	u32 lt_poc_lsb_sps[HEVC_MAX_LT];
	bool lt_used_sps[HEVC_MAX_LT];
	bool scaling_list_enabled;
	bool scaling_list_present;
	struct hevc_scaling_list sl;
	bool amp_enabled;
	bool sao_enabled;
	bool pcm_enabled;
	bool pcm_loop_filter_disabled;
	bool long_term_present;
	bool temporal_mvp_enabled;
	bool strong_intra_smoothing;
	struct hevc_rps st_rps[HEVC_MAX_RPS];
};

struct hevc_pps {
	bool valid;
	unsigned int sps_id;
	bool scaling_list_present;
	struct hevc_scaling_list sl;
	bool dependent_slice_segments;
	bool output_flag_present;
	unsigned int num_extra_slice_header_bits;
	bool sign_data_hiding;
	bool cabac_init_present;
	unsigned int num_ref_idx_l0_default;
	unsigned int num_ref_idx_l1_default;
	s32 init_qp_minus26;
	bool constrained_intra_pred;
	bool transform_skip_enabled;
	bool cu_qp_delta_enabled;
	unsigned int diff_cu_qp_delta_depth;
	s32 cb_qp_offset;
	s32 cr_qp_offset;
	bool slice_chroma_qp_offsets_present;
	bool weighted_pred;
	bool weighted_bipred;
	bool transquant_bypass_enabled;
	bool tiles_enabled;
	bool entropy_coding_sync_enabled;
	unsigned int num_tile_cols;
	unsigned int num_tile_rows;
	bool uniform_spacing;
	unsigned int column_width[HEVC_MAX_TILE_COLS];
	unsigned int row_height[HEVC_MAX_TILE_ROWS];
	bool loop_filter_across_tiles;
	bool loop_filter_across_slices;
	bool deblocking_filter_control_present;
	bool deblocking_filter_override_enabled;
	bool deblocking_filter_disabled;
	s32 beta_offset_div2;
	s32 tc_offset_div2;
	bool lists_modification_present;
	unsigned int log2_parallel_merge_level;
	bool slice_header_extension_present;
};

struct hevc_slice {
	u8 nal_type;
	bool first_slice_in_pic;
	bool dependent;
	unsigned int segment_address;
	unsigned int slice_type;
	unsigned int poc_lsb;
	struct hevc_rps rps;
	bool temporal_mvp;
	bool sao_luma;
	bool sao_chroma;
	unsigned int num_ref_idx_l0;
	unsigned int num_ref_idx_l1;
	bool mvd_l1_zero;
	bool cabac_init;
	bool collocated_from_l0;
	unsigned int collocated_ref_idx;
	unsigned int five_minus_max_num_merge_cand;
	s32 qp;
	s32 cb_qp_offset;
	s32 cr_qp_offset;
	bool deblocking_disabled;
	s32 beta_offset_div2;
	s32 tc_offset_div2;
	bool loop_filter_across_slices;
	/* Long-term entries: POC lsb, or the full POC when msb_present. */
	unsigned int num_lt;
	s32 lt_poc[HEVC_MAX_LT];
	bool lt_used[HEVC_MAX_LT];
	bool lt_msb_present[HEVC_MAX_LT];
	u32 lt_msb_cycle[HEVC_MAX_LT];
	unsigned int num_pic_total_curr;
	unsigned int num_lt_sps;
	bool rps_in_slice;
	bool no_output_of_prior_pics;
	bool pic_output;
};

/*
 * SPS and PPS are parsed in software over the RBSP, the slice header through
 * the hardware. Everything the two share -- the reference picture sets, the
 * reference list modification, the weight table -- is written once against
 * this reader instead of twice.
 */
struct hevc_reader {
	u32 (*u)(void *ctx, unsigned int n);
	u32 (*ue)(void *ctx);
	s32 (*se)(void *ctx);
	void *ctx;
};

static u32 hevc_rd_bit(const struct hevc_reader *rd)
{
	return rd->u(rd->ctx, 1);
}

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
	struct vdec_fb *fb;
	dma_addr_t y;
	dma_addr_t mv;
	u32 c_offset;
	int poc;
	bool used;
	bool lt;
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
	u32 lt_flags;		/* HEVCMV +0x324: bit i list 0 entry i, bit 16+i list 1 */
	u8 lt_slots[HEVC_DPB_CNT];
	unsigned int num_lt_slots;
	u8 ec_ref_idx;
	u8 ec_list_idx;
	u8 num_refs;
	bool low_delay;
};

struct vdec_hevc_inst {
	struct vdec_hevc_hw_reg_base reg_base;
	u8 *scan;		/* cached copy of the source the parser reads */
	size_t scan_size;
	struct vdec_pic_info pic_info;
	struct mtk_vcodec_dec_ctx *ctx;
	struct vdec_hevc_hdr hdr;
	/* Every parameter set received; sps and pps are the active pair. */
	struct hevc_sps sps_tab[HEVC_MAX_SPS];
	struct hevc_pps pps_tab[HEVC_MAX_PPS];
	struct hevc_sps sps;
	struct hevc_pps pps;
	struct hevc_slice slice;
	struct vdec_hevc_fb dpb[HEVC_DPB_CNT];
	int poc;
	int prev_poc;
	unsigned int vcl_offset;
	unsigned int nal_len;
	u8 vcl_type;
	u8 vcl_tid;
	/* Decoded pictures not yet output, and the output order already decided. */
	struct {
		struct vdec_fb *fb;
		int poc;
		bool free_after;
	} pend[HEVC_DPB_CNT + 1];
	unsigned int npend;
	struct vdec_fb *disp_q[2 * HEVC_DPB_CNT];
	unsigned int disp_head;
	unsigned int disp_tail;
	/* Buffers the DPB has finished with, waiting to be handed back. */
	struct vdec_fb *free_q[2 * HEVC_DPB_CNT];
	unsigned int free_head;
	unsigned int free_tail;
	struct mtk_vcodec_mem bs_buf;
	struct mtk_vcodec_mem mv_buf[HEVC_DPB_CNT];
	bool bufs_valid;
	/* Latched with the geometry, so a stream never changes layout midway. */
	bool ufo;
	u32 ufo_y_len;
	u32 ufo_c_len;
	unsigned int cur_slot;
	unsigned int rps_last_cnt;
	unsigned int crop_left;
	unsigned int crop_top;
	/* NoRaslOutputFlag of the last IRAP, and an end of sequence seen since. */
	bool no_rasl;
	bool after_eos;
	bool eos_pending;
	unsigned int frm_cnt;
	unsigned int bs_idle_waits;
	unsigned int bs_idle_timeouts;
};

static void hevc_w(void __iomem *base, unsigned int reg, u32 val)
{
	writel(val, base + reg);
}

/*
 * The bitstream reader. These land ahead of the slice-header parser that will
 * use them; the interface they wrap is settled from the vendor disassembly.
 */
static u32 hevc_bs_peek(struct vdec_hevc_inst *inst)
{
	return readl(inst->reg_base.hev + HEVC_HEV_BS_WIN);
}

static void hevc_bs_skip(struct vdec_hevc_inst *inst,
					unsigned int n)
{
	void __iomem *hev = inst->reg_base.hev;
	unsigned int i;

	for (i = 0; i < n >> 5; i++)
		readl(hev + HEVC_HEV_BS_SKIP32);

	readl(hev + ((n & 0x1f) << 2));
}

/* u(n): the top n bits of the window, then consume them. */
static u32 hevc_bs_u(struct vdec_hevc_inst *inst, unsigned int n)
{
	u32 val;

	if (!n)
		return 0;

	val = hevc_bs_peek(inst) >> (32 - n);
	hevc_bs_skip(inst, n);

	return val;
}

static u32 hevc_bs_ue(struct vdec_hevc_inst *inst)
{
	return readl(inst->reg_base.hev + HEVC_HEV_BS_UE);
}

static s32 hevc_bs_se(struct vdec_hevc_inst *inst)
{
	return readl(inst->reg_base.hev + HEVC_HEV_BS_SE);
}

/* rbsp_trailing_bits: consume up to the next byte boundary. */
static void hevc_bs_byte_align(struct vdec_hevc_inst *inst)
{
	void __iomem *hev = inst->reg_base.hev;
	u32 pos = (readl(hev + HEVC_HEV_BS_CTRL) & HEVC_HEV_BS_BITPOS) >> 8;

	if (pos)
		hevc_bs_skip(inst, 8 - pos);
	else
		readl(hev + 0x020);
}

static void hevc_bs_reset_count(struct vdec_hevc_inst *inst)
{
	void __iomem *hev = inst->reg_base.hev;
	u32 v = readl(hev + HEVC_HEV_BS_CNT);

	hevc_w(hev, HEVC_HEV_BS_CNT, v | HEVC_HEV_BS_CNT_RST);
	hevc_w(hev, HEVC_HEV_BS_CNT, v & ~HEVC_HEV_BS_CNT_RST);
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
		if (!hevc_poll_bit0(vld, HEVC_VLD_PROC_STAT, 50000))
		mtk_vdec_err(inst->ctx, "HEVC bits processor busy before the window moved");

	hevc_w(vld, HEVC_VLD_SRST, 0x00000101);
	hevc_w(misc, HEVC_MISC_SRST, 0x00000000);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000101);
	hevc_w(misc, HEVC_MISC_SPEC_CON, HEVC_PDN_SPEC_CON);
	hevc_w(misc, HEVC_MISC_FUNC_CON,
	       inst->ufo ? HEVC_PDN_FUNC_CON_UFO : HEVC_PDN_FUNC_CON);
	hevc_w(misc, HEVC_MISC_IRQ_CON,
	       inst->ufo ? HEVC_PDN_IRQ_CON_UFO : HEVC_PDN_IRQ_CON);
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
static bool hevc_diag;
module_param_named(hevc_diag, hevc_diag, bool, 0644);
MODULE_PARM_DESC(hevc_diag, "log HEVC per-picture DPB and reference state");

/*
 * XDPLUS-DEBUG: the whole VLD window either side of the fetch, for comparing
 * a codec whose fetch arms against one whose does not.
 * Reading below +0x84 consumes bitstream through the GetBits port; start above it.
 */
static void vld_dump(void __iomem *vld, const char *tag)
{
	unsigned int r;

	for (r = 0x84; r < 0x400; r += 32) {
		pr_info("XDVLD %s +%03x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			tag, r,
			readl(vld + r), readl(vld + r + 4),
			readl(vld + r + 8), readl(vld + r + 12),
			readl(vld + r + 16), readl(vld + r + 20),
			readl(vld + r + 24), readl(vld + r + 28));
	}
}

static void hevc_init_bs(struct vdec_hevc_inst *inst, unsigned int consumed)
{
	void __iomem *vld = inst->reg_base.vld;
	void __iomem *hev = inst->reg_base.hev;
	unsigned int i;
	u32 base = (u32)inst->bs_buf.dma_addr;
	u32 end = base + inst->bs_buf.size;

	hevc_w(hev, HEVC_HEV_BS_CTRL, 0x00000001);
	hevc_w(vld, HEVC_VLD_BS_CON, HEVC_VLD_BS_CON_VAL);
	hevc_w(vld, HEVC_VLD_BS_BASE64, base >> 6);
	hevc_w(vld, HEVC_VLD_BS_END64, end >> 6);

	/* Never reports NOP here, so the vendor's long spin is only lost time. */
	hevc_poll_bit0(vld, HEVC_VLD_PROC_STAT, 32);

	hevc_w(vld, HEVC_VLD_BS_BASE, base + consumed);
	hevc_w(vld, HEVC_VLD_BS_END, end & ~0x3fU);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000100);
	hevc_w(vld, HEVC_VLD_SRST, 0x00000000);
	if (hevc_diag)
		vld_dump(vld, "HEV-pre ");
	hevc_w(vld, HEVC_VLD_FETCH, HEVC_VLD_FETCH_INIT);
	if (hevc_diag)
		vld_dump(vld, "HEV-post");

	if (hevc_diag)
		pr_info("XDHEVCBS pre  stat=0x%08x proc=0x%08x con=0x%08x\n",
			readl(vld + HEVC_VLD_FETCH_STAT),
			readl(vld + HEVC_VLD_PROC_STAT),
			readl(vld + HEVC_VLD_BS_CON));

	if (!hevc_poll_bit0(vld, HEVC_VLD_FETCH_STAT, 50000))
		mtk_vdec_err(inst->ctx, "HEVC INI_FETCH timeout");

	if (hevc_diag)
		pr_info("XDHEVCBS post stat=0x%08x base=0x%08x end=0x%08x\n",
			readl(vld + HEVC_VLD_FETCH_STAT), base + consumed,
			end & ~0x3fU);

	hevc_w(vld, HEVC_VLD_FETCH, HEVC_VLD_FETCH_SHIFT);

	/*
	 * The reader may not be touched until the bits processor is back at
	 * NOP. Reading it while the fetch is still landing returns bits that
	 * are not the slice header, and the picture is dropped on a parse
	 * error -- which costs every later picture that referenced it.
	 *
	 * The bound is in microseconds, not iterations: this runs twice per
	 * picture, so a spin long enough to matter would outlast the hardware
	 * watchdog over a whole clip.
	 */
	for (i = 0; i < HEVC_BS_IDLE_US; i++) {
		if (readl(vld + HEVC_VLD_PROC_STAT) & 1)
			break;
		udelay(1);
	}
	if (i)
		inst->bs_idle_waits++;
	if (i == HEVC_BS_IDLE_US)
		inst->bs_idle_timeouts++;

	/*
	 * The fetch lands on the 16-byte block containing the start address,
	 * not on the address itself, so the remainder is consumed through the
	 * reader. Without this the first bit read is not the first bit of the
	 * slice header.
	 */
	hevc_bs_skip(inst, ((base + consumed) & 0xf) * 8);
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

	if (inst->ufo) {
		struct vdec_hevc_fb *cur = &inst->dpb[inst->cur_slot];

		/* The offsets locate every reference's tables, not just this one's. */
		hevc_w(mc, HEVC_MC_UFO_Y_TAB, (u32)cur->y + inst->ufo_y_len);
		hevc_w(mc, HEVC_MC_UFO_C_TAB,
		       (u32)cur->y + cur->c_offset + inst->ufo_c_len);
		hevc_w(mc, HEVC_MC_UFO_Y_OFF, inst->ufo_y_len);
		hevc_w(mc, HEVC_MC_UFO_C_OFF, inst->ufo_c_len);
		hevc_w(inst->reg_base.pp, HEVC_PP_UFO_EN, 0x00000001);
	}
	hevc_w(mc, HEVC_MC_UFO_CON, inst->ufo ? HEVC_MC_UFO_ON : 0x00000000);

	/* Error-concealment reference: one slot, written into every slot's first word. */
	hevc_w(mc, HEVC_MC_REF1_Y, (u32)ec->y);
	hevc_w(mc, HEVC_MC_REF0_Y, (u32)ec->y);
	hevc_w(mc, HEVC_MC_REF0_C, (u32)ec->y + ec->c_offset);
	hevc_w(mc, HEVC_MC_REF1_C, (u32)ec->y + ec->c_offset);
	hevc_w(mv, HEVC_MV_REF0, (u32)ec->mv >> 4);
	hevc_w(mv, HEVC_MV_REF1, (u32)ec->mv >> 4);

	hevc_w(hev, HEVC_HEV_ERR_MASK, 0xfffefffb);
	hevc_w(hev, HEVC_HEV_NAL_LEN, hdr->nal_len + 10);
	hevc_w(hev, HEVC_HEV_NAL_CON, HEVC_HEV_NAL_CON_VAL);
	hevc_w(inst->reg_base.pp, HEVC_PP_REF_CON, HEVC_PP_REF_CON_VAL);
	hevc_w(mv, HEVC_MV_EC, hdr->ec_list_idx << 4);

	hevc_w(mv, HEVC_MV_POC_BASE, hdr->low_delay);
	if (hdr->num_refs)
		hevc_w(mv, HEVC_MV_LT_FLAGS, hdr->lt_flags);
	/* The slots marked long-term, slot + 1 per byte. */
	for (i = 0; i < hdr->num_lt_slots; i += 4) {
		u32 w = 0;
		unsigned int k;

		for (k = 0; k < 4 && i + k < hdr->num_lt_slots; k++)
			w |= ((hdr->lt_slots[i + k] + 1) & 0x1f) << (8 * k);
		hevc_w(mv, HEVC_MV_LT_SLOTS + i, w);
	}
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
	u32 c_off = (u32)fb->base_c.dma_addr - y;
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
	/* Whole CTBs, not the 64-aligned pitch: they differ at an odd count of 32-pixel CTBs. */
	hevc_w(mc, HEVC_MC_OUT_W, (ALIGN(hdr->width, ctb) >> 4) - 1);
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
 * H265_HAL_WriteScalingListPP/VLD: the 16x16 and 32x32 DCs, then every matrix
 * in raster order, four coefficients of a column per word.
 */
static void hevc_set_scaling_list(struct vdec_hevc_inst *inst,
				  const struct hevc_scaling_list *sl)
{
	void __iomem *pp = inst->reg_base.pp, *vld = inst->reg_base.vld;
	unsigned int size, id, k, idx = 0;

	hevc_w(pp, HEVC_PP_SL_DC0, sl->dc[2][0] | sl->dc[2][1] << 8 |
	       sl->dc[2][2] << 16 | sl->dc[2][3] << 24);
	hevc_w(pp, HEVC_PP_SL_DC1, sl->dc[2][4] | sl->dc[2][5] << 8 |
	       sl->dc[3][0] << 16 | sl->dc[3][1] << 24);
	hevc_w(pp, HEVC_PP_SL_LOAD, 1);
	for (size = 0; size < 4; size++)
		for (id = 0; id < hevc_sl_num[size]; id++) {
			const u8 *c = sl->coef[size][id];
			unsigned int w = size ? 8 : 4, half;

			for (k = 0; k < w; k++)
				for (half = 0; half < (size ? 2 : 1); half++) {
					const u8 *q = c + k + half * 32;

					hevc_w(vld, HEVC_VLD_SL_IDX, idx++);
					hevc_w(vld, HEVC_VLD_SL_DATA, q[0] | q[w] << 8 |
					       q[2 * w] << 16 | (u32)q[3 * w] << 24);
				}
		}
	hevc_w(pp, HEVC_PP_SL_LOAD, 0);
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

	hevc_w(inst->reg_base.pp, HEVC_PP_PIC_CON, inst->sps.scaling_list_enabled);
	if (inst->sps.scaling_list_enabled)
		hevc_set_scaling_list(inst, inst->pps.scaling_list_present ?
				      &inst->pps.sl : &inst->sps.sl);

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
 * Poll the CTB counter until the picture is finished, or give up.
 *
 * The counter reaching the bottom-right CTB says that CTB has been started,
 * not that its reconstruction has reached memory. Waiting for the block to go
 * idle as well is what keeps the last CTB rows from coming back stale.
 */
static bool hevc_irq_wait = true;
module_param(hevc_irq_wait, bool, 0644);
MODULE_PARM_DESC(hevc_irq_wait, "End a picture on the decode-done interrupt, then the CTB counter (0: counter only)");

#define HEVC_IRQ_TIMEOUT_MS		200

static bool hevc_wait_complete(struct vdec_hevc_inst *inst)
{
	unsigned int i = 0, settle;
	bool done = false;

	/* The CTB counter reaches the last CTB before decode-done fires. */
	if (hevc_irq_wait &&
	    !mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
					  HEVC_IRQ_TIMEOUT_MS, MTK_VDEC_CORE))
		done = hevc_is_complete(inst);

	/* Sleep in short steps: a busy wait here holds a core for the whole picture. */
	for (; !done && i < 1000; i++) {
		if (hevc_is_complete(inst)) {
			done = true;
			break;
		}
		usleep_range(100, 150);
	}

	if (!done)
		return false;

	for (settle = 0; settle < 2000; settle++) {
		u32 cg = 0;

		regmap_read(inst->ctx->dev->vdecsys_regmap, HEVC_SYS_CG, &cg);
		if (!(cg & HEVC_SYS_CG_ACTIVE))
			break;
		udelay(10);
	}

	if (hevc_diag)
		pr_info("XDHEVC d%u ctb_polls=%u settle=%u bsw=%u bst=%u\n",
			inst->frm_cnt, i, settle, inst->bs_idle_waits,
			inst->bs_idle_timeouts);

	return true;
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

static bool hevc_ufo = true;
module_param_named(hevc_ufo, hevc_ufo, bool, 0644);
MODULE_PARM_DESC(hevc_ufo, "HEVC decode writes compressed MT21C (1) or plain MM21 (0)");

static void vdec_hevc_plane_sizes(struct vdec_hevc_inst *inst,
				  unsigned int w, unsigned int h)
{
	struct vdec_pic_info *pi = &inst->pic_info;

	/* The picture presented is the conformance window, not the coded size. */
	pi->pic_w = inst->sps.crop_w ? inst->sps.crop_w : w;
	pi->pic_h = inst->sps.crop_h ? inst->sps.crop_h : h;
	inst->crop_left = inst->sps.crop_left;
	inst->crop_top = inst->sps.crop_top;
	pi->buf_w = ALIGN(w, 64);
	pi->buf_h = ALIGN(h, 64);
	inst->ufo = hevc_ufo;

	if (inst->ufo) {
		u32 y = pi->buf_w * pi->buf_h, ytab, ctab;

		/* H265_AllocateFBuf's table sizes, split per plane as MT21C is. */
		ytab = (((y + 0xff) >> 8) + 0xbf) & ~0x3fU;
		ctab = (((ytab >> 1) | 0xf) + 0x80) & ~0x1fU;
		inst->ufo_y_len = y;
		inst->ufo_c_len = y / 2;
		pi->cap_fourcc = V4L2_PIX_FMT_MT21C;
		pi->fb_sz[0] = y + ytab;
		pi->fb_sz[1] = y / 2 + ctab;
		return;
	}

	/*
	 * Plain MM21. Each plane carries one spare block row: a consumer that
	 * fetches past the last block faults the M4U on an exact-size plane.
	 */
	pi->cap_fourcc = V4L2_PIX_FMT_MM21;
	pi->fb_sz[0] = pi->buf_w * (pi->buf_h + 32);
	pi->fb_sz[1] = pi->buf_w * (pi->buf_h / 2 + 32);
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
	}

	inst->bufs_valid = true;

	return 0;
}

static void vdec_hevc_free_bufs(struct vdec_hevc_inst *inst)
{
	int i;

	mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	kvfree(inst->scan);
	inst->scan = NULL;
	inst->scan_size = 0;
	for (i = 0; i < HEVC_DPB_CNT; i++)
		mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);

	inst->bufs_valid = false;
}

static int hevc_stage_bitstream(struct vdec_hevc_inst *inst,
				struct mtk_vcodec_mem *bs)
{
	int ret;

	/*
	 * One buffer for the whole sequence, grown but never shrunk: a realloc
	 * mid-stream unmaps an address the fetch unit has already read ahead
	 * into, which faults the M4U and corrupts the picture being decoded.
	 */
	if (inst->bs_buf.va && inst->bs_buf.size < bs->size + HEVC_BS_SLACK) {
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
		inst->bs_buf.va = NULL;
	}
	if (!inst->bs_buf.va) {
		inst->bs_buf.size = max_t(size_t, bs->size + HEVC_BS_SLACK,
					  HEVC_BS_MIN_SIZE);
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->bs_buf);
		if (ret)
			return ret;
	}

	/* Both buffers are mapped uncached: parse a cached copy. */
	if (inst->scan_size < bs->size) {
		kvfree(inst->scan);
		inst->scan_size = ALIGN(bs->size, SZ_64K);
		inst->scan = kvmalloc(inst->scan_size, GFP_KERNEL);
		if (!inst->scan) {
			inst->scan_size = 0;
			return -ENOMEM;
		}
	}
	memcpy(inst->scan, bs->va, bs->size);
	memcpy(inst->bs_buf.va, inst->scan, bs->size);
	memset(inst->bs_buf.va + bs->size, 0,
	       inst->bs_buf.size - bs->size);

	return 0;
}

/*
 * Parameter sets and the slice header.
 *
 * SPS and PPS arrive in their own NAL units and are parsed in software, over
 * the RBSP with its emulation-prevention bytes removed -- the vendor does the
 * same, and the hardware reader is not armed at that point. The slice header
 * is parsed through the hardware reader, because the decode continues from the
 * position that parse leaves behind.
 */

struct hevc_rbsp {
	const u8 *data;
	unsigned int size;
	unsigned int pos;
	unsigned int zeros;
};

static u32 hevc_rbsp_bit(struct hevc_rbsp *r)
{
	unsigned int byte = r->pos >> 3;
	u32 bit;

	if (byte >= r->size)
		return 0;

	bit = (r->data[byte] >> (7 - (r->pos & 7))) & 1;
	r->pos++;

	/* Skip the emulation-prevention byte after two zero bytes. */
	if ((r->pos & 7) == 0) {
		unsigned int next = r->pos >> 3;

		if (r->data[byte] == 0) {
			r->zeros++;
		} else {
			r->zeros = 0;
		}
		if (r->zeros == 2 && next < r->size && r->data[next] == 3) {
			r->pos += 8;
			r->zeros = 0;
		}
	}

	return bit;
}

static u32 hevc_rbsp_u(struct hevc_rbsp *r, unsigned int n)
{
	u32 val = 0;

	while (n--)
		val = (val << 1) | hevc_rbsp_bit(r);

	return val;
}

static u32 hevc_rbsp_ue(struct hevc_rbsp *r)
{
	unsigned int lead = 0;

	while (lead < 32 && !hevc_rbsp_bit(r)) {
		if ((r->pos >> 3) >= r->size)
			return 0;
		lead++;
	}

	if (!lead)
		return 0;

	return (1U << lead) - 1 + hevc_rbsp_u(r, lead);
}

static s32 hevc_rbsp_se(struct hevc_rbsp *r)
{
	u32 k = hevc_rbsp_ue(r);

	return (k & 1) ? (s32)((k + 1) >> 1) : -(s32)(k >> 1);
}

/* Reader adapters over the software RBSP. */
static u32 hevc_sw_u(void *ctx, unsigned int n) { return hevc_rbsp_u(ctx, n); }
static u32 hevc_sw_ue(void *ctx) { return hevc_rbsp_ue(ctx); }
static s32 hevc_sw_se(void *ctx) { return hevc_rbsp_se(ctx); }

/*
 * st_ref_pic_set, 7.3.7. The inter-set prediction case rebuilds the list from
 * a previous set, which is why the previously parsed sets have to be passed in
 * even when only the current one is wanted.
 */
static int hevc_parse_rps(const struct hevc_reader *rd, struct hevc_rps *rps,
			  const struct hevc_rps *sets, unsigned int idx,
			  unsigned int num_sets, unsigned int *last_cnt)
{
	u8 used[HEVC_MAX_REFS + 1], present[HEVC_MAX_REFS + 1];
	unsigned int i, j, k = 0, delta_idx = 1, total;
	const struct hevc_rps *ref;
	s32 delta_rps, prev = 0;

	memset(rps, 0, sizeof(*rps));

	if (!idx || !hevc_rd_bit(rd)) {
		rps->num_negative = rd->ue(rd->ctx);
		rps->num_positive = rd->ue(rd->ctx);
		if (rps->num_negative + rps->num_positive > HEVC_MAX_REFS)
			return -EINVAL;
		/* The hardware's count is the last explicitly coded set's, wherever it was. */
		*last_cnt = rps->num_negative + rps->num_positive;

		for (i = 0; i < rps->num_negative; i++) {
			prev -= (s32)rd->ue(rd->ctx) + 1;
			rps->delta_poc[i] = prev;
			rps->used[i] = hevc_rd_bit(rd);
		}
		prev = 0;
		for (i = 0; i < rps->num_positive; i++) {
			prev += (s32)rd->ue(rd->ctx) + 1;
			rps->delta_poc[rps->num_negative + i] = prev;
			rps->used[rps->num_negative + i] = hevc_rd_bit(rd);
		}

		return 0;
	}

	if (idx == num_sets)
		delta_idx = rd->ue(rd->ctx) + 1;
	if (delta_idx > idx)
		return -EINVAL;

	ref = &sets[idx - delta_idx];
	delta_rps = (1 - 2 * (s32)hevc_rd_bit(rd)) * ((s32)rd->ue(rd->ctx) + 1);
	total = ref->num_negative + ref->num_positive;
	rps->ref_total = total;

	/* An entry stays in the set when used_by_curr_pic or use_delta is set. */
	for (j = 0; j <= total; j++) {
		used[j] = hevc_rd_bit(rd);
		present[j] = used[j] || hevc_rd_bit(rd);
	}

	/* Negatives first, in increasing distance from the current picture. */
	for (j = ref->num_positive; j > 0; j--) {
		s32 d = ref->delta_poc[ref->num_negative + j - 1] + delta_rps;

		if (d < 0 && present[ref->num_negative + j - 1]) {
			rps->delta_poc[k] = d;
			rps->used[k++] = used[ref->num_negative + j - 1];
		}
	}
	if (delta_rps < 0 && present[total]) {
		rps->delta_poc[k] = delta_rps;
		rps->used[k++] = used[total];
	}
	for (j = 0; j < ref->num_negative; j++) {
		s32 d = ref->delta_poc[j] + delta_rps;

		if (d < 0 && present[j]) {
			rps->delta_poc[k] = d;
			rps->used[k++] = used[j];
		}
	}
	rps->num_negative = k;

	for (j = ref->num_negative; j > 0; j--) {
		s32 d = ref->delta_poc[j - 1] + delta_rps;

		if (d > 0 && present[j - 1]) {
			rps->delta_poc[k] = d;
			rps->used[k++] = used[j - 1];
		}
	}
	if (delta_rps > 0 && present[total]) {
		rps->delta_poc[k] = delta_rps;
		rps->used[k++] = used[total];
	}
	for (j = 0; j < ref->num_positive; j++) {
		s32 d = ref->delta_poc[ref->num_negative + j] + delta_rps;

		if (d > 0 && present[ref->num_negative + j]) {
			rps->delta_poc[k] = d;
			rps->used[k++] = used[ref->num_negative + j];
		}
	}
	rps->num_positive = k - rps->num_negative;

	return 0;
}

/*
 * Syntax the hardware parses into its own store: pred_weight_table (7.3.6.3)
 * and ref_pic_lists_modification (7.3.6.2), as it must for later slices.
 */
static void hevc_hw_scan(struct vdec_hevc_inst *inst, u32 op, const char *what)
{
	void __iomem *hev = inst->reg_base.hev;
	unsigned int i;

	hevc_w(hev, HEVC_HEV_SCAN, op);

	for (i = 0; i < 50000; i++)
		if (!(readl(hev + HEVC_HEV_SCAN) & op))
			return;

	mtk_vdec_err(inst->ctx, "HEVC %s timeout", what);
}

/* NumPicTotalCurr and the bits of one list_entry. */
static u32 hevc_shdr3(const struct hevc_slice *sh)
{
	unsigned int n = sh->num_pic_total_curr;

	return ((order_base_2(n ? n : 1) << 4) & 0x70) | (n & 0xf);
}

/* profile_tier_level; skipped, but it has to be skipped exactly. */
static void hevc_skip_ptl(struct hevc_rbsp *r, unsigned int max_sub_layers)
{
	u8 profile_present[8], level_present[8];
	unsigned int i;

	hevc_rbsp_u(r, 8);		/* general profile space, tier, idc */
	for (i = 0; i < 32; i++)
		hevc_rbsp_bit(r);	/* compatibility flags */
	hevc_rbsp_u(r, 24);		/* constraint flags, 48 bits total */
	hevc_rbsp_u(r, 24);
	hevc_rbsp_u(r, 8);		/* general_level_idc */

	for (i = 0; i < max_sub_layers; i++) {
		profile_present[i] = hevc_rbsp_bit(r);
		level_present[i] = hevc_rbsp_bit(r);
	}
	if (max_sub_layers)
		for (i = max_sub_layers; i < 8; i++)
			hevc_rbsp_u(r, 2);

	for (i = 0; i < max_sub_layers; i++) {
		if (profile_present[i]) {
			hevc_rbsp_u(r, 32);
			hevc_rbsp_u(r, 32);
			hevc_rbsp_u(r, 24);
		}
		if (level_present[i])
			hevc_rbsp_u(r, 8);
	}
}

/* Table 7-6, in raster order. */
static const u8 hevc_sl_default[2][64] = {
	{ 16, 16, 16, 16, 17, 18, 21, 24, 16, 16, 16, 16, 17, 19, 22, 25,
	  16, 16, 17, 18, 20, 22, 25, 29, 16, 16, 18, 21, 24, 27, 31, 36,
	  17, 17, 20, 24, 30, 35, 41, 47, 18, 19, 22, 27, 35, 44, 54, 65,
	  21, 22, 25, 31, 41, 54, 70, 88, 24, 25, 29, 36, 47, 65, 88, 115 },
	{ 16, 16, 16, 16, 17, 18, 20, 24, 16, 16, 16, 17, 18, 20, 24, 25,
	  16, 16, 17, 18, 20, 24, 25, 28, 16, 17, 18, 20, 24, 25, 28, 33,
	  17, 18, 20, 24, 25, 28, 33, 41, 18, 20, 24, 25, 28, 33, 41, 54,
	  20, 24, 25, 28, 33, 41, 54, 71, 24, 25, 28, 33, 41, 54, 71, 91 },
};

static void hevc_sl_set_default(struct hevc_scaling_list *sl, unsigned int size,
				unsigned int id)
{
	bool inter = size == 3 ? id : id >= 3;

	if (!size)
		memset(sl->coef[0][id], 16, 16);
	else
		memcpy(sl->coef[size][id], hevc_sl_default[inter], 64);
	sl->dc[size][id] = 16;
}

static void hevc_sl_defaults(struct hevc_scaling_list *sl)
{
	unsigned int size, id;

	for (size = 0; size < 4; size++)
		for (id = 0; id < hevc_sl_num[size]; id++)
			hevc_sl_set_default(sl, size, id);
}

/* Raster position of each up-right diagonal scan index, 6.5.3. */
static void hevc_diag_scan(u8 *pos, unsigned int blk)
{
	int x = 0, y = 0;
	unsigned int i = 0;

	while (i < blk * blk) {
		while (y >= 0) {
			if (x < (int)blk && y < (int)blk)
				pos[i++] = y * blk + x;
			y--;
			x++;
		}
		y = x;
		x = 0;
	}
}

/* scaling_list_data, 7.3.4. */
static int hevc_parse_scaling_list(struct hevc_rbsp *r, struct hevc_scaling_list *sl)
{
	u8 scan4[16], scan8[64];
	unsigned int size, id, i;
	int next;

	hevc_diag_scan(scan4, 4);
	hevc_diag_scan(scan8, 8);
	for (size = 0; size < 4; size++) {
		unsigned int n = size ? 64 : 16;

		for (id = 0; id < hevc_sl_num[size]; id++) {
			if (!hevc_rbsp_bit(r)) {
				unsigned int delta = hevc_rbsp_ue(r);

				if (delta > id)
					return -EINVAL;
				if (!delta) {
					hevc_sl_set_default(sl, size, id);
				} else {
					memcpy(sl->coef[size][id], sl->coef[size][id - delta], n);
					sl->dc[size][id] = sl->dc[size][id - delta];
				}
				continue;
			}
			next = 8;
			sl->dc[size][id] = 16;
			if (size > 1) {
				next = hevc_rbsp_se(r) + 8;
				sl->dc[size][id] = next;
			}
			for (i = 0; i < n; i++) {
				next = (next + hevc_rbsp_se(r) + 256) % 256;
				sl->coef[size][id][size ? scan8[i] : scan4[i]] = next;
			}
		}
	}
	return 0;
}

static int hevc_parse_sps(struct vdec_hevc_inst *inst, const u8 *nal,
			  unsigned int len)
{
	struct hevc_rbsp r = { .data = nal + 2, .size = len - 2 };
	const struct hevc_reader rd = {
		.u = hevc_sw_u, .ue = hevc_sw_ue, .se = hevc_sw_se, .ctx = &r,
	};
	struct hevc_sps *sps;
	unsigned int i, id, sub_layers, log2_ctb;

	hevc_rbsp_u(&r, 4);			/* sps_video_parameter_set_id */
	sub_layers = hevc_rbsp_u(&r, 3);
	hevc_rbsp_bit(&r);			/* temporal_id_nesting_flag */
	hevc_skip_ptl(&r, sub_layers);

	id = hevc_rbsp_ue(&r);			/* sps_seq_parameter_set_id */
	if (id >= HEVC_MAX_SPS)
		return -EINVAL;
	sps = &inst->sps_tab[id];
	memset(sps, 0, sizeof(*sps));

	sps->chroma_format_idc = hevc_rbsp_ue(&r);
	if (sps->chroma_format_idc == 3)
		hevc_rbsp_bit(&r);
	sps->width = hevc_rbsp_ue(&r);
	sps->height = hevc_rbsp_ue(&r);
	sps->crop_w = sps->width;
	sps->crop_h = sps->height;
	sps->crop_left = 0;
	sps->crop_top = 0;
	if (hevc_rbsp_bit(&r)) {		/* conformance_window_flag */
		unsigned int l = hevc_rbsp_ue(&r), rt = hevc_rbsp_ue(&r);
		unsigned int t = hevc_rbsp_ue(&r), b = hevc_rbsp_ue(&r);
		/* Offsets are in chroma samples; 4:2:0 is the only format here. */
		unsigned int sx = sps->chroma_format_idc == 3 ? 1 : 2;
		unsigned int sy = sps->chroma_format_idc == 1 ? 2 : 1;

		if ((l + rt) * sx < sps->width && (t + b) * sy < sps->height) {
			sps->crop_w = sps->width - (l + rt) * sx;
			sps->crop_h = sps->height - (t + b) * sy;
			sps->crop_left = l * sx;
			sps->crop_top = t * sy;
		}
	}
	sps->bit_depth_luma_minus8 = hevc_rbsp_ue(&r);
	sps->bit_depth_chroma_minus8 = hevc_rbsp_ue(&r);
	sps->log2_max_poc_lsb = hevc_rbsp_ue(&r) + 4;

	if (hevc_rbsp_bit(&r)) {		/* sub_layer_ordering_info */
		for (i = 0; i <= sub_layers; i++) {
			sps->max_dec_pic_buffering = hevc_rbsp_ue(&r) + 1;
			sps->max_num_reorder = hevc_rbsp_ue(&r);
			hevc_rbsp_ue(&r);
		}
	} else {
		sps->max_dec_pic_buffering = hevc_rbsp_ue(&r) + 1;
		sps->max_num_reorder = hevc_rbsp_ue(&r);
		hevc_rbsp_ue(&r);
	}

	sps->log2_min_cb = hevc_rbsp_ue(&r) + 3;
	log2_ctb = sps->log2_min_cb + hevc_rbsp_ue(&r);
	sps->log2_ctb = log2_ctb;
	sps->log2_min_tb = hevc_rbsp_ue(&r) + 2;
	sps->log2_max_tb = sps->log2_min_tb + hevc_rbsp_ue(&r);
	sps->max_tr_depth_inter = hevc_rbsp_ue(&r);
	sps->max_tr_depth_intra = hevc_rbsp_ue(&r);

	sps->scaling_list_enabled = hevc_rbsp_bit(&r);
	hevc_sl_defaults(&sps->sl);
	if (sps->scaling_list_enabled) {
		sps->scaling_list_present = hevc_rbsp_bit(&r);
		if (sps->scaling_list_present && hevc_parse_scaling_list(&r, &sps->sl))
			return -EINVAL;
	}

	sps->amp_enabled = hevc_rbsp_bit(&r);
	sps->sao_enabled = hevc_rbsp_bit(&r);
	sps->pcm_enabled = hevc_rbsp_bit(&r);
	if (sps->pcm_enabled) {
		sps->pcm_bd_luma_minus1 = hevc_rbsp_u(&r, 4);
		sps->pcm_bd_chroma_minus1 = hevc_rbsp_u(&r, 4);
		sps->log2_min_pcm_cb = hevc_rbsp_ue(&r) + 3;
		sps->log2_diff_pcm_cb = hevc_rbsp_ue(&r);
		sps->log2_max_pcm_cb = sps->log2_min_pcm_cb + sps->log2_diff_pcm_cb;
		sps->pcm_loop_filter_disabled = hevc_rbsp_bit(&r);
	} else {
		/*
		 * The vendor leaves these at their reset values when PCM is
		 * off, and the traced words carry them. Reproduce that: the
		 * hardware ignores the fields, but the register must match.
		 */
		sps->pcm_bd_luma_minus1 = 7;
		sps->pcm_bd_chroma_minus1 = 7;
		sps->log2_min_pcm_cb = 7;
		sps->log2_max_pcm_cb = 5;
		sps->log2_diff_pcm_cb = 5;
	}

	sps->num_st_rps = hevc_rbsp_ue(&r);
	if (sps->num_st_rps > HEVC_MAX_RPS)
		return -EINVAL;
	for (i = 0; i < sps->num_st_rps; i++)
		if (hevc_parse_rps(&rd, &sps->st_rps[i], sps->st_rps, i,
				   sps->num_st_rps, &inst->rps_last_cnt))
			return -EINVAL;

	sps->long_term_present = hevc_rbsp_bit(&r);
	if (sps->long_term_present) {
		sps->num_lt_sps = hevc_rbsp_ue(&r);
		if (sps->num_lt_sps > HEVC_MAX_LT)
			return -EINVAL;
		for (i = 0; i < sps->num_lt_sps; i++) {
			sps->lt_poc_lsb_sps[i] = hevc_rbsp_u(&r, sps->log2_max_poc_lsb);
			sps->lt_used_sps[i] = hevc_rbsp_bit(&r);
		}
	}

	sps->temporal_mvp_enabled = hevc_rbsp_bit(&r);
	sps->strong_intra_smoothing = hevc_rbsp_bit(&r);

	sps->valid = true;

	return 0;
}

static int hevc_parse_pps(struct vdec_hevc_inst *inst, const u8 *nal,
			  unsigned int len)
{
	struct hevc_rbsp r = { .data = nal + 2, .size = len - 2 };
	struct hevc_pps *pps;
	unsigned int i, id;

	id = hevc_rbsp_ue(&r);			/* pps_pic_parameter_set_id */
	if (id >= HEVC_MAX_PPS)
		return -EINVAL;
	pps = &inst->pps_tab[id];
	memset(pps, 0, sizeof(*pps));
	pps->sps_id = hevc_rbsp_ue(&r);
	if (pps->sps_id >= HEVC_MAX_SPS)
		return -EINVAL;

	pps->dependent_slice_segments = hevc_rbsp_bit(&r);
	pps->output_flag_present = hevc_rbsp_bit(&r);
	pps->num_extra_slice_header_bits = hevc_rbsp_u(&r, 3);
	pps->sign_data_hiding = hevc_rbsp_bit(&r);
	pps->cabac_init_present = hevc_rbsp_bit(&r);
	pps->num_ref_idx_l0_default = hevc_rbsp_ue(&r) + 1;
	pps->num_ref_idx_l1_default = hevc_rbsp_ue(&r) + 1;
	pps->init_qp_minus26 = hevc_rbsp_se(&r);
	pps->constrained_intra_pred = hevc_rbsp_bit(&r);
	pps->transform_skip_enabled = hevc_rbsp_bit(&r);
	pps->cu_qp_delta_enabled = hevc_rbsp_bit(&r);
	if (pps->cu_qp_delta_enabled)
		pps->diff_cu_qp_delta_depth = hevc_rbsp_ue(&r);
	pps->cb_qp_offset = hevc_rbsp_se(&r);
	pps->cr_qp_offset = hevc_rbsp_se(&r);
	pps->slice_chroma_qp_offsets_present = hevc_rbsp_bit(&r);
	pps->weighted_pred = hevc_rbsp_bit(&r);
	pps->weighted_bipred = hevc_rbsp_bit(&r);
	pps->transquant_bypass_enabled = hevc_rbsp_bit(&r);
	pps->tiles_enabled = hevc_rbsp_bit(&r);
	pps->entropy_coding_sync_enabled = hevc_rbsp_bit(&r);

	if (pps->tiles_enabled) {
		pps->num_tile_cols = hevc_rbsp_ue(&r) + 1;
		pps->num_tile_rows = hevc_rbsp_ue(&r) + 1;
		pps->uniform_spacing = hevc_rbsp_bit(&r);
		if (pps->num_tile_cols > HEVC_MAX_TILE_COLS ||
		    pps->num_tile_rows > HEVC_MAX_TILE_ROWS)
			return -EINVAL;
		if (!pps->uniform_spacing) {
			for (i = 0; i + 1 < pps->num_tile_cols; i++)
				pps->column_width[i] = hevc_rbsp_ue(&r) + 1;
			for (i = 0; i + 1 < pps->num_tile_rows; i++)
				pps->row_height[i] = hevc_rbsp_ue(&r) + 1;
		}
		pps->loop_filter_across_tiles = hevc_rbsp_bit(&r);
	} else {
		pps->num_tile_cols = 1;
		pps->num_tile_rows = 1;
		pps->uniform_spacing = true;
		pps->loop_filter_across_tiles = true;
	}

	pps->loop_filter_across_slices = hevc_rbsp_bit(&r);
	pps->deblocking_filter_control_present = hevc_rbsp_bit(&r);
	if (pps->deblocking_filter_control_present) {
		pps->deblocking_filter_override_enabled = hevc_rbsp_bit(&r);
		pps->deblocking_filter_disabled = hevc_rbsp_bit(&r);
		if (!pps->deblocking_filter_disabled) {
			pps->beta_offset_div2 = hevc_rbsp_se(&r);
			pps->tc_offset_div2 = hevc_rbsp_se(&r);
		}
	}
	pps->scaling_list_present = hevc_rbsp_bit(&r);
	if (pps->scaling_list_present) {
		hevc_sl_defaults(&pps->sl);
		if (hevc_parse_scaling_list(&r, &pps->sl))
			return -EINVAL;
	}
	pps->lists_modification_present = hevc_rbsp_bit(&r);
	pps->log2_parallel_merge_level = hevc_rbsp_ue(&r) + 2;
	pps->slice_header_extension_present = hevc_rbsp_bit(&r);

	pps->valid = true;

	return 0;
}

/* Bits needed to hold n, never fewer than one -- the vendor's own loop. */
static unsigned int hevc_bits_for(unsigned int n)
{
	unsigned int bits = 0;

	do {
		bits++;
		n >>= 1;
	} while (n);

	return bits;
}

/* Index width for a choice among n, never fewer than one bit: the vendor's loop. */
static unsigned int hevc_idx_bits(unsigned int n)
{
	return n > 2 ? order_base_2(n) : 1;
}

/*
 * Pack the words the register program writes. Every field position here is
 * from the vendor's four parameter-set writers; the traced words for a
 * 1280x720 Main stream are reproduced exactly by these expressions.
 */
static void hevc_pack_regs(struct vdec_hevc_inst *inst)
{
	const struct hevc_sps *sps = &inst->sps;
	const struct hevc_pps *pps = &inst->pps;
	const struct hevc_slice *sh = &inst->slice;
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	unsigned int ctb = 1U << sps->log2_ctb;
	unsigned int cols = DIV_ROUND_UP(sps->width, ctb);
	unsigned int rows = DIV_ROUND_UP(sps->height, ctb);

	hdr->width = sps->width;
	hdr->height = sps->height;
	hdr->log2_ctb_size = sps->log2_ctb;
	hdr->ctb_cols = cols;
	hdr->ctb_rows = rows;
	hdr->tiles_enabled = pps->tiles_enabled;

	/* VLDTOP: the CTB grid in two forms, then the geometry. */
	hdr->vldtop[0] = (((rows - 1) << 16) & 0xfff0000) | ((cols - 1) & 0xfff);
	hdr->vldtop[1] = (sps->width & 0xffff) | (sps->height << 16);
	hdr->vldtop[2] = (cols & 0xfff) | ((rows & 0xfff) << 16);
	hdr->vldtop[3] = (pps->num_tile_cols - 1 > 0 ? 0 : 0);

	hdr->sps[0] = (sps->chroma_format_idc & 3) |
		      ((u32)sps->pcm_enabled << 2) |
		      ((u32)pps->lists_modification_present << 3) |
		      ((u32)sps->amp_enabled << 4) |
		      ((u32)sps->sao_enabled << 5) |
		      ((u32)sps->pcm_loop_filter_disabled << 6) |
		      ((u32)sps->temporal_mvp_enabled << 7) |
		      ((sps->pcm_bd_luma_minus1 & 0xf) << 8) |
		      ((sps->pcm_bd_chroma_minus1 & 0xf) << 12) |
		      ((sps->num_lt_sps & 0x3f) << 16) |
		      ((u32)sps->long_term_present << 22) |
		      ((sps->num_st_rps & 0x7f) << 24);

	hdr->sps[1] = ((sps->log2_max_poc_lsb) & 0x1f) |
		      ((hevc_idx_bits(sps->num_st_rps) << 8) & 0x700) |
		      ((hevc_idx_bits(sps->num_lt_sps) << 12) & 0x7000) |
		      ((u32)sps->strong_intra_smoothing << 16);

	hdr->sps[2] = (sps->log2_min_cb & 7) |
		      ((sps->log2_ctb << 4) & 0x70) |
		      ((sps->log2_min_tb << 8) & 0x700) |
		      ((sps->log2_max_tb << 12) & 0x7000) |
		      ((sps->log2_min_pcm_cb << 16) & 0x70000) |
		      ((sps->log2_max_pcm_cb & 7) << 20) |
		      ((sps->max_tr_depth_inter << 24) & 0x7000000) |
		      ((sps->max_tr_depth_intra << 28) & 0x70000000);

	hdr->pps[0] = ((u32)pps->sign_data_hiding) |
		      ((u32)pps->cabac_init_present << 1) |
		      ((u32)pps->constrained_intra_pred << 2) |
		      ((u32)pps->transform_skip_enabled << 3) |
		      ((u32)pps->weighted_pred << 4) |
		      ((u32)pps->weighted_bipred << 5) |
		      ((u32)pps->output_flag_present << 6) |
		      ((u32)pps->transquant_bypass_enabled << 7) |
		      ((u32)pps->dependent_slice_segments << 8) |
		      ((u32)pps->entropy_coding_sync_enabled << 9) |
		      ((u32)pps->slice_header_extension_present << 11) |
		      (((pps->num_ref_idx_l0_default - 1) & 0xf) << 16) |
		      (((pps->num_ref_idx_l1_default - 1) & 0xf) << 20) |
		      (((pps->log2_parallel_merge_level) << 24) & 0x7000000) |
		      ((pps->num_extra_slice_header_bits & 7) << 28);

	hdr->pps[1] = ((u32)pps->cu_qp_delta_enabled) |
		      ((u32)pps->slice_chroma_qp_offsets_present << 1) |
		      (((sps->log2_ctb - pps->diff_cu_qp_delta_depth) & 7) << 4) |
		      (((pps->init_qp_minus26 + 26) << 8) & 0x7f00) |
		      ((pps->cb_qp_offset & 0x1f) << 16) |
		      ((pps->cr_qp_offset & 0x1f) << 24);

	hdr->pps[2] = ((u32)pps->tiles_enabled) |
		      (((pps->num_tile_cols - 1) & 0x1f) << 8) |
		      (((pps->num_tile_rows - 1) & 0x1f) << 16) |
		      ((u32)pps->loop_filter_across_tiles << 24);

	hdr->pps[3] = ((u32)pps->loop_filter_across_slices) |
		      ((u32)pps->deblocking_filter_control_present << 1) |
		      ((u32)pps->deblocking_filter_override_enabled << 2) |
		      ((u32)pps->deblocking_filter_disabled << 3) |
		      ((pps->beta_offset_div2 & 0x1f) << 4) |
		      ((pps->tc_offset_div2 & 0x1f) << 9);

	hdr->shdr[0] = ((u32)(sh->sao_luma && sps->sao_enabled) << 5) |
		       ((u32)(sh->sao_chroma && sps->sao_enabled) << 6) |
		       ((u32)sh->cabac_init << 7) |
		       ((sh->qp & 0x7f) << 8) |
		       (((sh->cb_qp_offset + pps->cb_qp_offset) << 16) & 0x1f0000) |
		       (((sh->cr_qp_offset + pps->cr_qp_offset) << 24) & 0x1f000000);

	hdr->shdr[1] = ((sh->num_ref_idx_l0 + 0xf) & 0xf) |
		       (((sh->num_ref_idx_l1 << 4) + 0xf0) & 0xff) |
		       ((sh->collocated_ref_idx & 0xf) << 8) |
		       (((5 - sh->five_minus_max_num_merge_cand) << 12) & 0x7000) |
		       ((sh->beta_offset_div2 & 0x1f) << 16) |
		       ((sh->tc_offset_div2 & 0x1f) << 21) |
		       ((u32)sh->temporal_mvp << 26) |
		       ((u32)sh->collocated_from_l0 << 27) |
		       ((u32)sh->mvd_l1_zero << 28) |
		       ((u32)sh->loop_filter_across_slices << 29) |
		       ((u32)sh->deblocking_disabled << 30);

	hdr->shdr[4] = 0xffff0015 | (sh->nal_type << 8);

	hdr->nal_len = inst->nal_len;
}

/*
 * Tile column and row bitmaps: one bit per CTB boundary, 32 buckets of 32,
 * plus the overflow word for boundaries at or past 512.
 */
static void hevc_pack_tiles(struct vdec_hevc_inst *inst)
{
	const struct hevc_pps *pps = &inst->pps;
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	unsigned int i, pos = 0;

	memset(hdr->tile_cols, 0, sizeof(hdr->tile_cols));
	memset(hdr->tile_rows, 0, sizeof(hdr->tile_rows));

	/* One bit on the last CTB of every tile, the final tile included. */
	for (i = 0; i < pps->num_tile_cols; i++) {
		if (i + 1 == pps->num_tile_cols)
			pos = hdr->ctb_cols;
		else if (pps->uniform_spacing)
			pos = ((i + 1) * hdr->ctb_cols) / pps->num_tile_cols;
		else
			pos += pps->column_width[i];
		if (pos - 1 >= 512)
			hdr->tile_cols[16] |= 1U << ((pos - 1 - 512) & 31);
		else
			hdr->tile_cols[(pos - 1) >> 5] |= 1U << ((pos - 1) & 31);
	}

	pos = 0;
	for (i = 0; i < pps->num_tile_rows; i++) {
		if (i + 1 == pps->num_tile_rows)
			pos = hdr->ctb_rows;
		else if (pps->uniform_spacing)
			pos = ((i + 1) * hdr->ctb_rows) / pps->num_tile_rows;
		else
			pos += pps->row_height[i];
		if (pos - 1 >= 512)
			hdr->tile_rows[16] |= 1U << ((pos - 1 - 512) & 31);
		else
			hdr->tile_rows[(pos - 1) >> 5] |= 1U << ((pos - 1) & 31);
	}
}

/* The DPB slot holding a long-term entry: by full POC, or by its lsb alone. */
static int hevc_find_lt(struct vdec_hevc_inst *inst, unsigned int i)
{
	const struct hevc_slice *sh = &inst->slice;
	u32 max_lsb = 1U << inst->sps.log2_max_poc_lsb;
	int poc = sh->lt_poc[i];
	unsigned int j;

	if (sh->lt_msb_present[i])
		poc += inst->poc - (int)(sh->lt_msb_cycle[i] * max_lsb) -
		       (int)sh->poc_lsb;
	for (j = 0; j < HEVC_DPB_CNT; j++) {
		if (!inst->dpb[j].used || j == inst->cur_slot)
			continue;
		if (sh->lt_msb_present[i] ? inst->dpb[j].poc == poc :
		    (u32)(inst->dpb[j].poc & (max_lsb - 1)) == (u32)poc)
			return j;
	}
	return -1;
}

/*
 * The reference lists the register program hands to the hardware, 8.3.4:
 * StCurrBefore, StCurrAfter, LtCurr repeated to the list length, list 1 with
 * the two short-term groups swapped, then the modification. A reference the
 * DPB does not hold falls back to the error-concealment slot.
 */
static void hevc_build_ref_lists(struct vdec_hevc_inst *inst)
{
	struct vdec_hevc_hdr *hdr = &inst->hdr;
	struct hevc_slice *sh = &inst->slice;
	const struct hevc_rps *rps = &sh->rps;
	unsigned int i, n = 0, nb = 0, na = 0, best = 0, best_d = ~0U;
	u8 slot[HEVC_MAX_REFS], lt[HEVC_MAX_REFS], l0[HEVC_MAX_REFS], l1[HEVC_MAX_REFS];
	s8 diff[HEVC_MAX_REFS];

	for (i = 0; i < HEVC_DPB_CNT; i++)
		inst->dpb[i].lt = false;
	hdr->num_lt_slots = 0;

	/* slot[] holds the pictures before the current one, after it, then long-term. */
	for (i = 0; i < rps->num_negative + rps->num_positive &&
		    n < HEVC_MAX_REFS; i++) {
		int poc = inst->poc + rps->delta_poc[i];
		unsigned int j;

		if (!rps->used[i])
			continue;

		for (j = 0; j < HEVC_DPB_CNT; j++)
			if (inst->dpb[j].used && j != inst->cur_slot &&
			    inst->dpb[j].poc == poc)
				break;
		if (j == HEVC_DPB_CNT) {
			mtk_vdec_err(inst->ctx,
				     "HEVC poc %d wants absent ref poc %d",
				     inst->poc, poc);
			continue;
		}

		slot[n] = j;
		lt[n] = 0;
		diff[n] = inst->poc - poc;
		if (i < rps->num_negative)
			nb++;
		else
			na++;
		n++;
	}
	for (i = 0; i < sh->num_lt; i++) {
		int j = hevc_find_lt(inst, i);

		if (j < 0) {
			mtk_vdec_err(inst->ctx, "HEVC poc %d wants absent long-term ref %d",
				     inst->poc, sh->lt_poc[i]);
			continue;
		}
		if (!inst->dpb[j].lt && hdr->num_lt_slots < HEVC_DPB_CNT)
			hdr->lt_slots[hdr->num_lt_slots++] = j;
		inst->dpb[j].lt = true;
		if (!sh->lt_used[i] || n >= HEVC_MAX_REFS)
			continue;
		slot[n] = j;
		lt[n] = 1;
		diff[n] = inst->poc - inst->dpb[j].poc;
		n++;
	}

	hdr->num_refs = n;
	hdr->low_delay = n && !na;
	hdr->ec_ref_idx = n ? slot[0] : inst->cur_slot;

	/* List 0 runs before, after, long-term; list 1 after, before, long-term. */
	for (i = 0; i < n; i++) {
		l0[i] = i;
		if (i < na)
			l1[i] = nb + i;
		else if (i < na + nb)
			l1[i] = i - na;
		else
			l1[i] = i;
	}

	hdr->lt_flags = 0;
	for (i = 0; i < HEVC_MAX_REFS; i++) {
		unsigned int k0 = n ? l0[i % n] : 0, k1 = n ? l1[i % n] : 0;

		hdr->ref_idx0[i] = n ? slot[k0] : hdr->ec_ref_idx;
		hdr->ref_poc0[i] = n ? (u8)diff[k0] : 0;
		hdr->ref_idx1[i] = n ? slot[k1] : hdr->ec_ref_idx;
		hdr->ref_poc1[i] = n ? (u8)diff[k1] : 0;
		if (n && lt[k0])
			hdr->lt_flags |= BIT(i);
		if (n && lt[k1])
			hdr->lt_flags |= BIT(16 + i);
	}

	/* The list 0 entry nearest in time is the concealment source. */
	for (i = 0; i < n; i++) {
		unsigned int d = abs((s8)hdr->ref_poc0[i]);

		if (d < best_d) {
			best_d = d;
			best = i;
		}
	}
	hdr->ec_list_idx = best;

	hdr->shdr[2] = ((sh->rps_in_slice ? rps->ref_total : 0) & 0x1f) |
		       ((inst->rps_last_cnt & 0x3f) << 8) |
		       ((sh->num_lt & 0x1f) << 16) |
		       ((sh->num_lt_sps & 0x1f) << 24);
	hdr->shdr[3] = hevc_shdr3(sh);
}

static u32 hevc_hw_u(void *ctx, unsigned int n) { return hevc_bs_u(ctx, n); }
static u32 hevc_hw_ue(void *ctx) { return hevc_bs_ue(ctx); }
static s32 hevc_hw_se(void *ctx) { return hevc_bs_se(ctx); }

/*
 * POC, 8.3.1. The msb carries across pictures, and an IRAP with no leading
 * pictures resets it.
 */
static void hevc_compute_poc(struct vdec_hevc_inst *inst)
{
	const struct hevc_slice *sh = &inst->slice;
	unsigned int max_lsb = 1U << inst->sps.log2_max_poc_lsb;
	int prev_lsb = inst->prev_poc & (max_lsb - 1);
	int prev_msb = inst->prev_poc - prev_lsb;
	int msb = prev_msb;

	/* An IDR carries no poc_lsb at all: its POC is zero by definition. */
	if (sh->nal_type == 19 || sh->nal_type == 20) {
		inst->poc = 0;
		inst->prev_poc = 0;
		return;
	}

	/*
	 * A BLA, and a CRA that opens the stream, discard their leading
	 * pictures: the msb is zero but the poc_lsb still counts. A CRA
	 * mid-stream must fall through — its RASL pictures reference across it.
	 */
	if ((sh->nal_type >= 16 && sh->nal_type <= 18) ||
	    (sh->nal_type >= 21 && sh->nal_type <= 23 && inst->no_rasl)) {
		inst->poc = sh->poc_lsb;
		inst->prev_poc = inst->poc;
		return;
	}

	if ((int)sh->poc_lsb < prev_lsb &&
	    prev_lsb - (int)sh->poc_lsb >= (int)max_lsb / 2)
		msb = prev_msb + max_lsb;
	else if ((int)sh->poc_lsb > prev_lsb &&
		 (int)sh->poc_lsb - prev_lsb > (int)max_lsb / 2)
		msb = prev_msb - max_lsb;

	inst->poc = msb + sh->poc_lsb;
	/* prevTid0Pic: TemporalId 0, and not RASL, RADL or a sub-layer non-reference. */
	if (!inst->vcl_tid && !(sh->nal_type >= 6 && sh->nal_type <= 9) &&
	    !(sh->nal_type <= 14 && !(sh->nal_type & 1)))
		inst->prev_poc = inst->poc;
}

/* The parameter sets the picture's slice_pic_parameter_set_id names. */
static int hevc_activate(struct vdec_hevc_inst *inst, const u8 *nal, unsigned int len)
{
	struct hevc_rbsp r = { .data = nal + 2, .size = len - 2 };
	u8 type = (nal[0] >> 1) & 0x3f;
	unsigned int id;

	hevc_rbsp_bit(&r);			/* first_slice_segment_in_pic_flag */
	if (type >= 16 && type <= 23)
		hevc_rbsp_bit(&r);		/* no_output_of_prior_pics_flag */
	id = hevc_rbsp_ue(&r);
	if (id >= HEVC_MAX_PPS || !inst->pps_tab[id].valid ||
	    !inst->sps_tab[inst->pps_tab[id].sps_id].valid)
		return -EINVAL;
	inst->pps = inst->pps_tab[id];
	inst->sps = inst->sps_tab[inst->pps.sps_id];
	return 0;
}

/*
 * Walk the access unit. Parameter sets are parsed in software as they are
 * met; the first VCL NAL is the one the hardware then decodes, so the
 * bitstream window is armed on it and its slice header is read back out of
 * the hardware.
 */
static int hevc_parse_headers(struct vdec_hevc_inst *inst,
			      struct mtk_vcodec_mem *bs)
{
	const u8 *buf = inst->scan;
	unsigned int size = bs->size;
	unsigned int i, nal_start = 0;
	int ret;

	inst->vcl_offset = 0;
	inst->nal_len = 0;

	for (i = 0; i + 3 < size; i++) {
		unsigned int end, len;
		u8 type;

		if (buf[i] || buf[i + 1] || buf[i + 2] != 1)
			continue;

		nal_start = i + 3;
		for (end = nal_start; end + 3 < size; end++)
			if (!buf[end] && !buf[end + 1] && buf[end + 2] == 1)
				break;
		if (end + 3 >= size)
			end = size;
		len = end - nal_start;
		if (len < 2)
			continue;

		type = (buf[nal_start] >> 1) & 0x3f;

		/* End of sequence or bitstream (header only): the next picture starts afresh. */
		if (type == 36 || type == 37)
			inst->after_eos = true;
		if (len < 3)
			continue;
		if (type == 33) {
			ret = hevc_parse_sps(inst, buf + nal_start, len);
			if (ret)
				return ret;
		} else if (type == 34) {
			ret = hevc_parse_pps(inst, buf + nal_start, len);
			if (ret)
				return ret;
		} else if (type <= 21) {
			unsigned int k;

			/* The hardware reads every slice segment of the picture itself. */
			for (k = end; k + 5 < size; k++)
				if (!buf[k] && !buf[k + 1] && buf[k + 2] == 1 &&
				    ((buf[k + 3] >> 1) & 0x3f) < 32 && (buf[k + 5] & 0x80))
					break;
			inst->vcl_offset = nal_start + 2;
			inst->nal_len = (k + 5 < size ? k : size) - nal_start;
			inst->vcl_type = type;
			inst->vcl_tid = (buf[nal_start + 1] & 7) - 1;
			/* One closing this access unit applies to the next picture. */
			for (k = end; k + 3 < size; k++)
				if (!buf[k] && !buf[k + 1] && buf[k + 2] == 1 &&
				    (((buf[k + 3] >> 1) & 0x3f) == 36 ||
				     ((buf[k + 3] >> 1) & 0x3f) == 37))
					inst->eos_pending = true;
			break;
		}

		i = end - 1;
	}

	if (!inst->nal_len)
		return -EAGAIN;
	ret = hevc_activate(inst, buf + inst->vcl_offset - 2, inst->nal_len);
	if (ret) {
		mtk_vdec_err(inst->ctx, "HEVC slice before its parameter sets");
		return -EINVAL;
	}

	return 0;
}

/*
 * The slice header, through the hardware reader. Called after the barrel
 * shifter has been armed at the VCL NAL's first payload bit, because the
 * decode continues from where this leaves the reader.
 */
static int hevc_parse_slice(struct vdec_hevc_inst *inst)
{
	const struct hevc_reader rd = {
		.u = hevc_hw_u, .ue = hevc_hw_ue, .se = hevc_hw_se,
		.ctx = inst,
	};
	struct hevc_slice *sh = &inst->slice;
	const struct hevc_sps *sps = &inst->sps;
	const struct hevc_pps *pps = &inst->pps;
	u8 type = inst->vcl_type;
	bool irap = type >= 16 && type <= 23;
	bool idr = type == 19 || type == 20;
	unsigned int i;
	int ret;

	memset(sh, 0, sizeof(*sh));
	sh->nal_type = type;

	sh->first_slice_in_pic = hevc_rd_bit(&rd);
	if (irap)
		sh->no_output_of_prior_pics = hevc_rd_bit(&rd);
	rd.ue(rd.ctx);				/* slice_pic_parameter_set_id */

	if (!sh->first_slice_in_pic) {
		unsigned int cols = DIV_ROUND_UP(sps->width, 1U << sps->log2_ctb);
		unsigned int rows = DIV_ROUND_UP(sps->height, 1U << sps->log2_ctb);

		if (pps->dependent_slice_segments)
			sh->dependent = hevc_rd_bit(&rd);
		sh->segment_address = rd.u(rd.ctx, hevc_bits_for(cols * rows - 1));
	}

	if (sh->dependent)
		return 0;

	for (i = 0; i < pps->num_extra_slice_header_bits; i++)
		hevc_rd_bit(&rd);

	sh->slice_type = rd.ue(rd.ctx);
	sh->pic_output = true;
	if (pps->output_flag_present)
		sh->pic_output = hevc_rd_bit(&rd);
	if (sps->chroma_format_idc == 0)
		rd.u(rd.ctx, 2);

	/* The vendor arms the parse control here, once, on the first segment. */
	if (sh->first_slice_in_pic)
		hevc_w(inst->reg_base.hev, HEVC_HEV_PARSE_CON,
		       ((sh->slice_type & 3) << 28) | ((u32)idr << 31) |
		       ((u32)sh->dependent << 30) |
		       ((order_base_2(DIV_ROUND_UP(sps->width, 1U << sps->log2_ctb) *
				      DIV_ROUND_UP(sps->height, 1U << sps->log2_ctb)) << 20) &
			0x1f00000));

	if (!idr) {
		sh->poc_lsb = rd.u(rd.ctx, sps->log2_max_poc_lsb);

		if (hevc_rd_bit(&rd)) {
			unsigned int idx = 0;

			if (sps->num_st_rps > 1)
				idx = rd.u(rd.ctx,
					   hevc_bits_for(sps->num_st_rps - 1));
			if (idx >= sps->num_st_rps)
				return -EINVAL;
			sh->rps = sps->st_rps[idx];
		} else {
			ret = hevc_parse_rps(&rd, &sh->rps, sps->st_rps,
					     sps->num_st_rps, sps->num_st_rps,
					     &inst->rps_last_cnt);
			sh->rps_in_slice = true;
			if (ret)
				return ret;
		}

		if (sps->long_term_present) {
			unsigned int nr_sps = 0, nr_pics;

			if (sps->num_lt_sps)
				nr_sps = rd.ue(rd.ctx);
			nr_pics = rd.ue(rd.ctx);
			if (nr_sps + nr_pics > HEVC_MAX_LT)
				return -EINVAL;
			sh->num_lt = nr_sps + nr_pics;
			sh->num_lt_sps = nr_sps;
			for (i = 0; i < nr_sps + nr_pics; i++) {
				if (i < nr_sps) {
					unsigned int k = 0;

					if (sps->num_lt_sps > 1)
						k = rd.u(rd.ctx,
							 hevc_bits_for(sps->num_lt_sps - 1));
					if (k >= sps->num_lt_sps)
						return -EINVAL;
					sh->lt_poc[i] = sps->lt_poc_lsb_sps[k];
					sh->lt_used[i] = sps->lt_used_sps[k];
				} else {
					sh->lt_poc[i] = rd.u(rd.ctx, sps->log2_max_poc_lsb);
					sh->lt_used[i] = hevc_rd_bit(&rd);
				}
				sh->lt_msb_present[i] = hevc_rd_bit(&rd);
				if (sh->lt_msb_present[i])
					sh->lt_msb_cycle[i] = rd.ue(rd.ctx);
				/* DeltaPocMsbCycleLt accumulates, restarting with the explicit entries. */
				if (i && i != nr_sps)
					sh->lt_msb_cycle[i] += sh->lt_msb_cycle[i - 1];
			}
		}

		if (sps->temporal_mvp_enabled)
			sh->temporal_mvp = hevc_rd_bit(&rd);
	}

	if (sps->sao_enabled) {
		sh->sao_luma = hevc_rd_bit(&rd);
		if (sps->chroma_format_idc)
			sh->sao_chroma = hevc_rd_bit(&rd);
	}

	sh->num_ref_idx_l0 = 0;
	sh->num_ref_idx_l1 = 0;
	sh->collocated_from_l0 = true;
	sh->five_minus_max_num_merge_cand = 5;

	if (sh->slice_type != HEVC_SLICE_I) {
		sh->num_ref_idx_l0 = pps->num_ref_idx_l0_default;
		if (sh->slice_type == HEVC_SLICE_B)
			sh->num_ref_idx_l1 = pps->num_ref_idx_l1_default;
		if (hevc_rd_bit(&rd)) {
			sh->num_ref_idx_l0 = rd.ue(rd.ctx) + 1;
			if (sh->slice_type == HEVC_SLICE_B)
				sh->num_ref_idx_l1 = rd.ue(rd.ctx) + 1;
		}
		if (sh->num_ref_idx_l0 > HEVC_MAX_REFS ||
		    sh->num_ref_idx_l1 > HEVC_MAX_REFS)
			return -EINVAL;

		for (i = 0; i < sh->rps.num_negative + sh->rps.num_positive; i++)
			sh->num_pic_total_curr += sh->rps.used[i];
		for (i = 0; i < sh->num_lt; i++)
			sh->num_pic_total_curr += sh->lt_used[i];

		/*
		 * The hardware parses and applies the list modification itself,
		 * as it must for the later slices of the picture: the registers
		 * carry the initial lists.
		 */
		hevc_w(inst->reg_base.hev, HEVC_HEV_SHDR1,
		       ((sh->num_ref_idx_l0 + 0xf) & 0xf) |
		       (((sh->num_ref_idx_l1 << 4) + 0xf0) & 0xff));
		if (pps->lists_modification_present && sh->num_pic_total_curr > 1) {
			hevc_w(inst->reg_base.hev, HEVC_HEV_SHDR3, hevc_shdr3(sh));
			hevc_hw_scan(inst, HEVC_HEV_SCAN_RPL_MOD, "ref_pic_lists_modification");
		}

		if (sh->slice_type == HEVC_SLICE_B)
			sh->mvd_l1_zero = hevc_rd_bit(&rd);
		if (pps->cabac_init_present)
			sh->cabac_init = hevc_rd_bit(&rd);
		if (sh->temporal_mvp) {
			sh->collocated_from_l0 = true;
			if (sh->slice_type == HEVC_SLICE_B)
				sh->collocated_from_l0 = hevc_rd_bit(&rd);
			if ((sh->collocated_from_l0 && sh->num_ref_idx_l0 > 1) ||
			    (!sh->collocated_from_l0 && sh->num_ref_idx_l1 > 1))
				sh->collocated_ref_idx = rd.ue(rd.ctx);
		}
		if ((pps->weighted_pred && sh->slice_type == HEVC_SLICE_P) ||
		    (pps->weighted_bipred && sh->slice_type == HEVC_SLICE_B)) {
			hevc_hw_scan(inst, HEVC_HEV_SCAN_PRED_W, "pred_weight_table");
		}
		sh->five_minus_max_num_merge_cand = rd.ue(rd.ctx);
	}

	sh->qp = pps->init_qp_minus26 + rd.se(rd.ctx) + 26;

	if (pps->slice_chroma_qp_offsets_present) {
		sh->cb_qp_offset = rd.se(rd.ctx);
		sh->cr_qp_offset = rd.se(rd.ctx);
	}

	sh->deblocking_disabled = pps->deblocking_filter_disabled;
	sh->beta_offset_div2 = pps->beta_offset_div2;
	sh->tc_offset_div2 = pps->tc_offset_div2;
	if (pps->deblocking_filter_override_enabled && hevc_rd_bit(&rd)) {
		sh->deblocking_disabled = hevc_rd_bit(&rd);
		if (!sh->deblocking_disabled) {
			sh->beta_offset_div2 = rd.se(rd.ctx);
			sh->tc_offset_div2 = rd.se(rd.ctx);
		}
	}

	sh->loop_filter_across_slices = pps->loop_filter_across_slices;
	if (pps->loop_filter_across_slices &&
	    (sh->sao_luma || sh->sao_chroma || !sh->deblocking_disabled))
		sh->loop_filter_across_slices = hevc_rd_bit(&rd);

	if (pps->tiles_enabled || pps->entropy_coding_sync_enabled) {
		unsigned int n = rd.ue(rd.ctx);

		if (n) {
			unsigned int len = rd.ue(rd.ctx) + 1;

			for (i = 0; i < n; i++)
				rd.u(rd.ctx, len);
		}
	}

	if (pps->slice_header_extension_present) {
		unsigned int n = rd.ue(rd.ctx);

		for (i = 0; i < n; i++)
			rd.u(rd.ctx, 8);
	}

	hevc_bs_byte_align(inst);

	/* NoRaslOutputFlag: IDR, BLA, and a CRA that starts decoding. */
	if (irap)
		inst->no_rasl = type <= 20 || inst->after_eos;
	hevc_compute_poc(inst);
	hevc_pack_regs(inst);
	hevc_pack_tiles(inst);
	hevc_build_ref_lists(inst);

	return 0;
}

static int vdec_hevc_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_hevc_inst *inst;
	int ret;

	inst = kvzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->after_eos = true;
	ctx->ap_driven = true;

	ret = vdec_hevc_get_hw_reg_base(inst);
	if (ret) {
		kvfree(inst);
		return ret;
	}

	ctx->drv_handle = inst;

	return 0;
}


/*
 * The stateful layer hands a capture buffer over once and will not offer it
 * again until the decoder says it is done with it. Every buffer must come
 * back through here: the ones a parameter-set-only access unit never wrote,
 * and the ones a later picture evicts from the DPB.
 */
static void hevc_push_free(struct vdec_hevc_inst *inst, struct vdec_fb *fb)
{
	unsigned int next = (inst->free_tail + 1) % ARRAY_SIZE(inst->free_q);
	unsigned int i;

	if (!fb || next == inst->free_head)
		return;

	/*
	 * Handing one buffer back twice queues it twice and corrupts the
	 * layer's buffer list.
	 */
	for (i = inst->free_head; i != inst->free_tail;
	     i = (i + 1) % ARRAY_SIZE(inst->free_q))
		if (inst->free_q[i] == fb)
			return;

	fb->status |= FB_ST_FREE;
	inst->free_q[inst->free_tail] = fb;
	inst->free_tail = next;
}

static struct vdec_fb *hevc_pop_free(struct vdec_hevc_inst *inst)
{
	struct vdec_fb *fb;

	if (inst->free_head == inst->free_tail)
		return NULL;

	fb = inst->free_q[inst->free_head];
	inst->free_head = (inst->free_head + 1) % ARRAY_SIZE(inst->free_q);

	return fb;
}

/*
 * A picture leaves the DPB when nothing references it, but its buffer goes
 * back only once it has also been output; FB_ST_DISPLAY tells the layer the
 * app owns it.
 */
static void hevc_release_slot(struct vdec_hevc_inst *inst, unsigned int j)
{
	struct vdec_fb *fb = inst->dpb[j].fb;
	bool used = inst->dpb[j].used;
	unsigned int i;

	inst->dpb[j].used = false;
	inst->dpb[j].fb = NULL;
	/* An unused slot's pointer is stale: that buffer went back already. */
	if (!fb || !used)
		return;
	for (i = 0; i < inst->npend; i++)
		if (inst->pend[i].fb == fb) {
			inst->pend[i].free_after = true;
			return;
		}
	hevc_push_free(inst, fb);
}

/* Output the pending picture with the lowest POC (C.5.2 "bumping"). */
static void hevc_bump(struct vdec_hevc_inst *inst)
{
	unsigned int i, min = 0, next;
	struct vdec_fb *fb;
	bool free_after;

	if (!inst->npend)
		return;
	for (i = 1; i < inst->npend; i++)
		if (inst->pend[i].poc < inst->pend[min].poc)
			min = i;
	fb = inst->pend[min].fb;
	free_after = inst->pend[min].free_after;
	inst->pend[min] = inst->pend[--inst->npend];

	next = (inst->disp_tail + 1) % ARRAY_SIZE(inst->disp_q);
	if (next == inst->disp_head) {
		mtk_vdec_err(inst->ctx, "HEVC output queue full, dropping a picture");
		hevc_push_free(inst, fb);
		return;
	}
	fb->status |= FB_ST_DISPLAY;
	inst->disp_q[inst->disp_tail] = fb;
	inst->disp_tail = next;
	if (free_after)
		hevc_push_free(inst, fb);
}

static void hevc_bump_all(struct vdec_hevc_inst *inst)
{
	while (inst->npend)
		hevc_bump(inst);
}

/*
 * A slot is free once no picture the stream still lists needs it. Freeing a
 * slot on a round robin instead hands a live reference back to the layer,
 * which recycles the buffer under the decoder and contaminates every picture
 * that predicts from it.
 */
static void hevc_dpb_prune(struct vdec_hevc_inst *inst)
{
	const struct hevc_rps *rps = &inst->slice.rps;
	unsigned int i, j, n = rps->num_negative + rps->num_positive;

	for (i = 0; i < HEVC_DPB_CNT; i++) {
		bool keep = false;

		if (!inst->dpb[i].used || i == inst->cur_slot)
			continue;

		for (j = 0; j < n; j++)
			if (inst->dpb[i].poc == inst->poc + rps->delta_poc[j]) {
				keep = true;
				break;
			}
		if (keep || inst->dpb[i].lt)
			continue;

		hevc_release_slot(inst, i);
	}
}

/* Pictures held for reference or for output, the current one aside. */
static unsigned int hevc_dpb_fullness(struct vdec_hevc_inst *inst)
{
	unsigned int i, j, n = 0;

	for (i = 0; i < HEVC_DPB_CNT; i++)
		if (inst->dpb[i].used && i != inst->cur_slot)
			n++;
	for (i = 0; i < inst->npend; i++) {
		for (j = 0; j < HEVC_DPB_CNT; j++)
			if (inst->dpb[j].used && j != inst->cur_slot &&
			    inst->dpb[j].fb == inst->pend[i].fb)
				break;
		if (j == HEVC_DPB_CNT)
			n++;
	}
	return n;
}

static unsigned int hevc_pick_slot(struct vdec_hevc_inst *inst)
{
	unsigned int i, oldest = 0;
	int oldest_poc = INT_MAX;

	for (i = 0; i < HEVC_DPB_CNT; i++)
		if (!inst->dpb[i].used)
			return i;

	/* Full means a reference is about to be lost; say so and take the
	 * picture the stream is least likely to still want.
	 */
	for (i = 0; i < HEVC_DPB_CNT; i++)
		if (inst->dpb[i].poc < oldest_poc) {
			oldest_poc = inst->dpb[i].poc;
			oldest = i;
		}

	mtk_vdec_err(inst->ctx, "HEVC DPB full, dropping poc %d", oldest_poc);

	return oldest;
}

static int hevc_release_fb(struct vdec_hevc_inst *inst, struct vdec_fb *fb,
			   int ret)
{
	hevc_push_free(inst, fb);

	return ret;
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

	/* bs NULL means flush: output everything held, then give every buffer back. */
	if (!bs) {
		unsigned int j;

		hevc_bump_all(inst);
		for (j = 0; j < HEVC_DPB_CNT; j++)
			hevc_release_slot(inst, j);
		inst->after_eos = true;
		return 0;
	}

	ret = hevc_stage_bitstream(inst, bs);
	if (ret)
		return ret;

	ret = hevc_parse_headers(inst, bs);
	if (ret == -EAGAIN)
		return hevc_release_fb(inst, fb, 0);
	if (ret)
		return hevc_release_fb(inst, fb, ret);

	hdr->width = inst->sps.width;
	hdr->height = inst->sps.height;
	/* The core stops past 4096 in either direction; refuse rather than time out. */
	if (hdr->width > HEVC_MAX_DIM || hdr->height > HEVC_MAX_DIM) {
		mtk_vdec_err(inst->ctx, "HEVC %ux%u is beyond the hardware",
			     hdr->width, hdr->height);
		return hevc_release_fb(inst, fb, -EINVAL);
	}

	if (ALIGN(hdr->width, 64) != inst->pic_info.buf_w ||
	    ALIGN(hdr->height, 64) != inst->pic_info.buf_h || !inst->bufs_valid) {
		ret = vdec_hevc_alloc_bufs(inst, hdr->width, hdr->height);
		if (ret)
			return ret;
		*res_chg = true;
		/* The picture is decoded again once CAPTURE has the new size. */
		return hevc_release_fb(inst, fb, 0);
	}

	if (!fb)
		return 0;

	/*
	 * The picture goes in a slot no other picture still needs. A buffer
	 * that came back to us is dropped from every slot that still names
	 * it: handing the same one back twice corrupts the layer's list.
	 */
	inst->cur_slot = hevc_pick_slot(inst);
	hevc_release_slot(inst, inst->cur_slot);
	inst->dpb[inst->cur_slot].fb = fb;

	/* The chroma plane is its own allocation, not the tail of the luma one. */
	inst->dpb[inst->cur_slot].y = fb->base_y.dma_addr;
	inst->dpb[inst->cur_slot].c_offset =
		(u32)fb->base_c.dma_addr - (u32)fb->base_y.dma_addr;

	/*
	 * Twice, and not as a precaution: the NAL dispatcher arms the hardware
	 * and the slice handler arms it again with the same values.
	 */
	hevc_reset_hw(inst);
	hevc_init_bs(inst, inst->vcl_offset);
	hevc_reset_hw(inst);
	hevc_init_bs(inst, inst->vcl_offset);
	hevc_bs_reset_count(inst);

	/* The slice header is read out of the window the decode continues in. */
	ret = hevc_parse_slice(inst);
	if (ret) {
		mtk_vdec_err(inst->ctx, "HEVC slice header parse failed (%d)", ret);
		return hevc_release_fb(inst, fb, ret);
	}

	/* RASL pictures of an IRAP that starts afresh reference what was never decoded. */
	if ((inst->slice.nal_type == 8 || inst->slice.nal_type == 9) && inst->no_rasl) {
		hevc_break_hw(inst);
		return hevc_release_fb(inst, fb, 0);
	}

	/* An IRAP that starts afresh restarts the POC space: nothing older may match. */
	if (inst->slice.nal_type >= 16 && inst->slice.nal_type <= 23 && inst->no_rasl) {
		unsigned int j;

		/* C.5.2.2: a CRA here discards what is still waiting, whatever its flag. */
		if (inst->slice.no_output_of_prior_pics || inst->slice.nal_type == 21) {
			while (inst->npend)
				hevc_push_free(inst, inst->pend[--inst->npend].fb);
		} else {
			hevc_bump_all(inst);
		}
		for (j = 0; j < HEVC_DPB_CNT; j++) {
			if (j == inst->cur_slot)
				continue;
			hevc_release_slot(inst, j);
		}
	}
	inst->after_eos = inst->eos_pending;
	inst->eos_pending = false;

	inst->dpb[inst->cur_slot].poc = inst->poc;
	inst->dpb[inst->cur_slot].used = true;
	hevc_dpb_prune(inst);
	/* C.5.2.2: a full DPB outputs before the picture is decoded. */
	while (inst->npend && hevc_dpb_fullness(inst) >= inst->sps.max_dec_pic_buffering)
		hevc_bump(inst);

	if (hevc_diag) {
		char r[96];
		int k, o = 0;

		for (k = 0; k < 4 && k < (int)inst->hdr.num_refs; k++)
			o += scnprintf(r + o, sizeof(r) - o, " %u/p%d",
				       inst->hdr.ref_idx0[k],
				       (int)inst->hdr.ref_poc0[k]);
		pr_info("XDHEVC d%u nal%u poc%d slot%u tmvp%u cidx%u nref%u ld%u l0:%s\n",
			inst->frm_cnt, inst->slice.nal_type, inst->poc,
			inst->cur_slot, inst->slice.temporal_mvp,
			inst->slice.collocated_ref_idx, inst->hdr.num_refs,
			inst->hdr.low_delay, o ? r : " -");
	}

	hevc_set_ref_pic_list_reg(inst);
	hevc_set_pic_info_reg(inst, fb);
	hevc_set_param_regs(inst);

	readl(hev + HEVC_HEV_BS_WIN);
	/* Pictures decoded without the wait leave the flag set. */
	WRITE_ONCE(inst->ctx->int_cond[MTK_VDEC_CORE], 0);
	hevc_w(hev, HEVC_HEV_START, 0x00000001);

	/*
	 * Completion is the last decoded CTB reaching the bottom-right one,
	 * which is the vendor's own predicate. The shared interrupt never
	 * arrives on this path: MISC+0xa4 bit 16, the H.264 done bit the
	 * handler tests, is not the bit this block sets.
	 */
	if (!hevc_wait_complete(inst))
		mtk_vdec_err(inst->ctx, "HEVC decode did not finish, lcu=0x%08x",
			     readl(hev + HEVC_HEV_LCU_XY));

	/* Post-decode, in the vendor's order. None of it may precede the wait. */
	hevc_w(inst->reg_base.misc, HEVC_MISC_SPEC_CON, HEVC_PDN_SPEC_CON);
	hevc_w(inst->reg_base.misc, HEVC_MISC_FUNC_CON,
	       inst->ufo ? HEVC_PDN_FUNC_CON_UFO : HEVC_PDN_FUNC_CON);
	mtk_vcodec_write_vdecsys(inst->ctx, HEVC_SYS_CG, HEVC_SYS_CG_POST);

	err = hevc_err_msg(inst);
	if (err)
		mtk_vdec_err(inst->ctx, "HEVC err=0x%08x lcu=0x%08x",
			     err, readl(hev + HEVC_HEV_LCU_XY));

	readl(inst->reg_base.vld + HEVC_VLD_SLICE_CNT);

	hevc_break_hw(inst);

	inst->frm_cnt++;
	if (!inst->slice.pic_output)
		return 0;
	inst->pend[inst->npend].fb = fb;
	inst->pend[inst->npend].poc = inst->poc;
	inst->pend[inst->npend].free_after = false;
	inst->npend++;
	while (inst->npend > inst->sps.max_num_reorder ||
	       inst->npend > HEVC_DPB_CNT)
		hevc_bump(inst);

	return 0;
}

static int vdec_hevc_get_param(void *h_vdec, enum vdec_get_param_type type,
			       void *out)
{
	struct vdec_hevc_inst *inst = h_vdec;

	switch (type) {
	case GET_PARAM_DISP_FRAME_BUFFER:
		if (inst->disp_head == inst->disp_tail) {
			*(struct vdec_fb **)out = NULL;
			break;
		}
		*(struct vdec_fb **)out = inst->disp_q[inst->disp_head];
		inst->disp_head = (inst->disp_head + 1) % ARRAY_SIZE(inst->disp_q);
		break;
	case GET_PARAM_FREE_FRAME_BUFFER:
		*(struct vdec_fb **)out = hevc_pop_free(inst);
		break;
	case GET_PARAM_PIC_INFO:
		*(struct vdec_pic_info *)out = inst->pic_info;
		break;
	case GET_PARAM_CROP_INFO: {
		struct v4l2_rect *cr = out;

		cr->left = inst->crop_left;
		cr->top = inst->crop_top;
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
	kvfree(inst);
}

const struct vdec_common_if vdec_hevc_if = {
	.init		= vdec_hevc_init,
	.decode		= vdec_hevc_decode,
	.get_param	= vdec_hevc_get_param,
	.deinit		= vdec_hevc_deinit,
};
