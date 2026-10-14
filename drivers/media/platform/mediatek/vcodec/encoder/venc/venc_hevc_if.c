// SPDX-License-Identifier: GPL-2.0
/*
 * HEVC encoder for MT8173/MT8176, driven from the AP.
 *
 * The VENC block at 0x18002000 that the H.264 path reaches through the VPU
 * also encodes HEVC, but no firmware on this SoC knows how to program it for
 * HEVC. This backend issues the vendor's per-frame register program directly,
 * in the vendor's order:
 *
 *   session:  reset, sequence block, SPS (software), VPS job, PPS job
 *   frame:    reset, sequence block, frame block, buffers, mode select,
 *             job enable, start, wait, read length, clear, job disable
 *
 * Rate control runs in the engine's RC processing unit, which needs the
 * vendor's microcode (firmware venc_hevc_rc.bin, carved from libvcodecdrv.so)
 * at +0x08c and a state buffer at +0x090; the AP only moves the max-QP bound
 * against the target bitrate. Without the firmware the AP runs frame-level
 * rate control itself, choosing the fixed QP in +0x004 for each frame; with
 * frame RC off that QP stays the requested one.
 *
 * The source pitch is whole 32-pixel CTBs; other sizes are cropped by the
 * SPS conformance window. The reference is kept compressed (UFO) as the
 * vendor does, unless hevce_ufo=0; NBM mode is off. Input is the three
 * plane 4:2:0 layout the vendor used (YUV420M, YVU420M with the chroma
 * addresses swapped); two-plane NV12M is accepted as the vendor's scan
 * type 0, which no capture has exercised.
 */

#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "../mtk_vcodec_enc_drv.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../mtk_vcodec_enc.h"
#include "../mtk_vcodec_enc_pm.h"
#include "../venc_drv_base.h"

#define HEVCE_MODE_SEL		0x000
#define HEVCE_QP_PERIOD		0x004
#define HEVCE_QP_SEARCH		0x008
#define HEVCE_R00C		0x00c
#define HEVCE_FRM_TYPE		0x010
#define HEVCE_POC		0x014
#define HEVCE_FRM_NUM		0x018
#define HEVCE_LAST_IRAP		0x01c
#define HEVCE_MB_SIZE		0x024
#define HEVCE_SRC_FMT		0x028
#define HEVCE_CTB_COUNT		0x02c
#define HEVCE_PROFILE_LEVEL	0x030
#define HEVCE_TOOLS		0x038
#define HEVCE_SAO_STAT		0x03c
#define HEVCE_BITRATE		0x048
#define HEVCE_FPS_QLIMIT	0x04c
#define HEVCE_QP_BOUNDS		0x050
#define HEVCE_R054		0x054
#define HEVCE_START		0x058
#define HEVCE_IRQ_STATUS	0x05c
#define HEVCE_IRQ_ACK		0x060
#define HEVCE_BS_ADDR		0x064
#define HEVCE_BS_SIZE		0x068
#define HEVCE_SRC_Y		0x06c
#define HEVCE_SRC_U		0x070
#define HEVCE_REC_Y		0x074
#define HEVCE_REC_C		0x078
#define HEVCE_REF_Y		0x07c
#define HEVCE_REF_C		0x080
#define HEVCE_MV_OUT		0x084
#define HEVCE_MV_IN		0x088
#define HEVCE_RC_CODE		0x08c
#define HEVCE_RC_INFO		0x090
#define HEVCE_SRC_V		0x094
#define HEVCE_BS_BYTES		0x098
#define HEVCE_IRQ_EN		0x0a4
#define HEVCE_SW_RST		0x0a8
#define HEVCE_STAT0		0x0bc
#define HEVCE_STAT7		0x0d8
#define HEVCE_JOB_EN		0x0ec
#define HEVCE_R128		0x128
#define HEVCE_PREULTRA		0x12c
#define HEVCE_UFO_NBM		0x1c0
#define HEVCE_UFO_PITCH		0x1c4
#define HEVCE_UFO_NBM_OFF	0x1f0

#define HEVCE_START_SPS		0x01
#define HEVCE_START_PPS		0x02
#define HEVCE_START_FRAME	0x04
#define HEVCE_START_VPS		0x20

#define HEVCE_IRQ_SPS		0x01
#define HEVCE_IRQ_PPS		0x02
#define HEVCE_IRQ_FRAME		0x04
#define HEVCE_IRQ_VPS		0x80
#define HEVCE_IRQ_ALL		0xbf

/* Written into the trace lines only, so they diff against the vendor's. */
#define HEVCE_TRACE_PHYS	0x18002000

#define HEVCE_TIMEOUT_MS	1000
#define HEVCE_HDR_JOB_SIZE	SZ_1M
#define HEVCE_HDR_MAX		512
#define HEVCE_MAX_INTRA_PERIOD	0xfff
#define HEVCE_DEFAULT_FPS	30
#define HEVCE_DEFAULT_MAX_QP	38
#define HEVCE_DEFAULT_MIN_QP	8

#define HEVCE_RC_FW		"mediatek/mt8173/venc_hevc_rc.bin"
#define HEVCE_RC_FW_SIZE	0x4040
#define HEVCE_RC_INFO_SIZE	0x400

/* HEVC_BitRateAdjustment defaults (mtk.venc.hevc.* properties). */
#define HEVCE_GOV_START		15
#define HEVCE_RC_MIN_QP		10
#define HEVCE_GOV_QP_UPPER	51
#define HEVCE_GOV_QP_LOWER	22

/* HEVC_GetSourceScanType index: 0 two-plane, 3/4 three-plane. */
static const u32 hevce_scan_tbl[] = { 0, 2, 4, 6, 6, 8 };

static int hevce_trace;
module_param_named(hevce_trace, hevce_trace, int, 0644);
MODULE_PARM_DESC(hevce_trace, "HEVC encode register trace: 1 writes, 2 writes and reads");

static bool hevce_ufo = true;
module_param_named(hevce_ufo, hevce_ufo, bool, 0644);
MODULE_PARM_DESC(hevce_ufo, "HEVC encode: keep the reference frame compressed (UFO), as the vendor");

static bool hevce_poll;
module_param_named(hevce_poll, hevce_poll, bool, 0644);
MODULE_PARM_DESC(hevce_poll, "HEVC encode: poll +0x05c for completion instead of the IRQ");

enum hevce_buf {
	HEVCE_BUF_REC0_Y,
	HEVCE_BUF_REC0_C,
	HEVCE_BUF_REC1_Y,
	HEVCE_BUF_REC1_C,
	HEVCE_BUF_MV0,
	HEVCE_BUF_MV1,
	HEVCE_BUF_HDR,
	HEVCE_BUF_RC_CODE,
	HEVCE_BUF_RC_INFO,
	HEVCE_BUF_MAX,
};

struct venc_hevc_inst {
	struct mtk_vcodec_enc_ctx *ctx;
	void __iomem *base;
	struct mtk_vcodec_mem buf[HEVCE_BUF_MAX];
	bool buf_allocated;
	const struct firmware *rc_fw;

	/* sequence parameters */
	u32 width, height;
	u32 buf_w, buf_h;
	u32 mb_cols, mb_rows;
	u32 ctb_count;
	u32 pad_w, pad_h;
	u32 scan;
	bool three_plane;
	bool swap_uv;
	u32 level;		/* level * 10, as +0x030 takes it */
	u32 bitrate_kbps;
	u32 fps;
	u32 intra_period;
	u32 idr_period;
	u32 qp;
	u32 max_qp, min_qp;
	u32 config;
	bool preultra;
	u32 alt_ref;
	bool rc_hw;
	bool rc_sw;
	bool ufo;
	u32 ufo_luma, ufo_total;

	/* session state */
	bool first;
	bool hdr_done;
	bool prepend_hdr;
	u8 hdr[HEVCE_HDR_MAX];
	u32 hdr_len;

	/* frame state, HEVC_SetFrmInfo and HEVC_SliceSAOInfo */
	u32 frame;
	u32 last_intra;
	bool idr_toggle;
	bool idr;
	bool key;
	bool prev_p;
	u32 slice_type;
	u32 sao_luma, sao_chroma;
	u32 sao_slot;
	u32 sao_stat_l[3], sao_stat_c[3];

	/* max-QP governor */
	u32 rc_frame;
	u32 avg_bits;

	/* AP rate control: complexity = bits * 2^(QP/6), x1000, per slice type */
	u64 cplx_i, cplx_p;
	s64 rc_debt;		/* bits spent beyond the budget so far */
};

static void hevce_w(struct venc_hevc_inst *inst, u32 reg, u32 val)
{
	if (hevce_trace)
		pr_info("XDHEVCE W   0x%08x +0x%05x 0x%08x\n", HEVCE_TRACE_PHYS, reg, val);
	writel(val, inst->base + reg);
}

static u32 hevce_r(struct venc_hevc_inst *inst, u32 reg)
{
	u32 val = readl(inst->base + reg);

	if (hevce_trace > 1)
		pr_info("XDHEVCE R   0x%08x +0x%05x 0x%08x\n", HEVCE_TRACE_PHYS, reg, val);
	return val;
}

/* ---- bitstream helpers for the software SPS ---- */

struct hevce_bw {
	u8 *buf;
	u32 size;
	u32 bit;
};

static void hevce_put(struct hevce_bw *bw, u32 val, u32 n)
{
	while (n--) {
		u32 byte = bw->bit >> 3;

		if (byte >= bw->size)
			return;
		if (!(bw->bit & 7))
			bw->buf[byte] = 0;
		if ((val >> n) & 1)
			bw->buf[byte] |= 0x80 >> (bw->bit & 7);
		bw->bit++;
	}
}

static void hevce_put_ue(struct hevce_bw *bw, u32 val)
{
	u32 len = fls(val + 1);

	hevce_put(bw, 0, len - 1);
	hevce_put(bw, val + 1, len);
}

static void hevce_put_trailing(struct hevce_bw *bw)
{
	hevce_put(bw, 1, 1);
	while (bw->bit & 7)
		hevce_put(bw, 0, 1);
}

/* RBSP -> NAL payload with emulation prevention; returns bytes written. */
static u32 hevce_escape(u8 *dst, u32 dst_size, const u8 *src, u32 len)
{
	u32 i, o = 0, zeros = 0;

	for (i = 0; i < len && o < dst_size; i++) {
		if (zeros >= 2 && src[i] <= 3) {
			dst[o++] = 3;
			zeros = 0;
			if (o >= dst_size)
				break;
		}
		zeros = src[i] ? 0 : zeros + 1;
		dst[o++] = src[i];
	}
	return o;
}

static u32 hevce_unescape(u8 *dst, const u8 *src, u32 len)
{
	u32 i, o = 0, zeros = 0;

	for (i = 0; i < len; i++) {
		if (zeros >= 2 && src[i] == 3) {
			zeros = 0;
			continue;
		}
		zeros = src[i] ? 0 : zeros + 1;
		dst[o++] = src[i];
	}
	return o;
}

static u32 hevce_start_code_len(const u8 *p, u32 len)
{
	if (len >= 4 && !p[0] && !p[1] && !p[2] && p[3] == 1)
		return 4;
	if (len >= 3 && !p[0] && !p[1] && p[2] == 1)
		return 3;
	return 0;
}

/* general_profile_tier_level: High tier, Main profile, as the vendor patches it. */
static void hevce_put_ptl(struct hevce_bw *bw, u32 level)
{
	hevce_put(bw, 0x21, 8);
	hevce_put(bw, 0x60000000, 32);
	hevce_put(bw, 0, 16);
	hevce_put(bw, 0, 32);
	hevce_put(bw, level * 3, 8);
}

/*
 * HEVC_EncodeSPS_SW. Every constant here is what the vendor writes; the
 * frame and PPS jobs assume exactly these coding tools.
 */
static u32 hevce_write_sps(struct venc_hevc_inst *inst, u8 *out, u32 size)
{
	u8 rbsp[64];
	struct hevce_bw bw = { .buf = rbsp, .size = sizeof(rbsp) };
	static const u8 hdr[] = { 0, 0, 0, 1, 0x42, 0x01 };
	u32 n;

	hevce_put(&bw, 0, 4);			/* sps_video_parameter_set_id */
	hevce_put(&bw, 0, 3);			/* sps_max_sub_layers_minus1 */
	hevce_put(&bw, 1, 1);			/* sps_temporal_id_nesting_flag */
	hevce_put_ptl(&bw, inst->level);
	hevce_put_ue(&bw, 0);			/* sps_seq_parameter_set_id */
	hevce_put_ue(&bw, 1);			/* chroma_format_idc 4:2:0 */
	hevce_put_ue(&bw, inst->buf_w);
	hevce_put_ue(&bw, inst->buf_h);
	hevce_put(&bw, 1, 1);			/* conformance_window_flag */
	hevce_put_ue(&bw, 0);
	hevce_put_ue(&bw, inst->pad_w >> 1);
	hevce_put_ue(&bw, 0);
	hevce_put_ue(&bw, inst->pad_h >> 1);
	hevce_put_ue(&bw, 0);			/* bit_depth_luma_minus8 */
	hevce_put_ue(&bw, 0);			/* bit_depth_chroma_minus8 */
	hevce_put_ue(&bw, 4);			/* log2_max_pic_order_cnt_lsb_minus4 */
	hevce_put(&bw, 1, 1);			/* sub_layer_ordering_info_present */
	hevce_put_ue(&bw, 1);			/* max_dec_pic_buffering_minus1 */
	hevce_put_ue(&bw, 0);			/* max_num_reorder_pics */
	hevce_put_ue(&bw, 0);			/* max_latency_increase_plus1 */
	hevce_put_ue(&bw, 1);			/* min CB 16 */
	hevce_put_ue(&bw, 1);			/* CTB 32 */
	hevce_put_ue(&bw, 1);			/* min TB 8 */
	hevce_put_ue(&bw, 1);			/* max TB 16 */
	hevce_put_ue(&bw, 1);			/* max_transform_hierarchy_depth_inter */
	hevce_put_ue(&bw, 0);			/* max_transform_hierarchy_depth_intra */
	hevce_put(&bw, 0, 1);			/* scaling_list_enabled_flag */
	hevce_put(&bw, 0, 1);			/* amp_enabled_flag */
	hevce_put(&bw, 1, 1);			/* sample_adaptive_offset_enabled_flag */
	hevce_put(&bw, 0, 1);			/* pcm_enabled_flag */
	hevce_put_ue(&bw, inst->alt_ref);	/* num_short_term_ref_pic_sets */
	hevce_put_ue(&bw, 1);			/* num_negative_pics */
	hevce_put_ue(&bw, 0);			/* num_positive_pics */
	hevce_put_ue(&bw, 0);			/* delta_poc_s0_minus1 */
	hevce_put(&bw, 1, 1);			/* used_by_curr_pic_s0_flag */
	hevce_put(&bw, 0, 1);			/* long_term_ref_pics_present_flag */
	hevce_put(&bw, 1, 1);			/* sps_temporal_mvp_enabled_flag */
	hevce_put(&bw, 1, 1);			/* strong_intra_smoothing_enabled_flag */
	hevce_put(&bw, 0, 1);			/* vui_parameters_present_flag */
	hevce_put(&bw, 0, 1);			/* sps_extension_present_flag */
	hevce_put_trailing(&bw);

	if (size < sizeof(hdr))
		return 0;
	memcpy(out, hdr, sizeof(hdr));
	n = hevce_escape(out + sizeof(hdr), size - sizeof(hdr), rbsp, bw.bit >> 3);
	return sizeof(hdr) + n;
}

/*
 * HEVC_ModifyProfileLevel: the VPS job leaves profile, compatibility flags
 * and level zero. Patch them to match the SPS.
 */
static u32 hevce_fix_vps(struct venc_hevc_inst *inst, u8 *out, u32 size,
			 const u8 *vps, u32 len)
{
	u8 rbsp[HEVCE_HDR_MAX];
	u32 sc = hevce_start_code_len(vps, len);
	u32 n, ptl = 2 + 4;	/* NAL header, then 32 bits of VPS fields */

	if (!sc || len - sc > sizeof(rbsp) || size < sc)
		return 0;
	n = hevce_unescape(rbsp, vps + sc, len - sc);
	if (n < ptl + 12)
		return 0;
	if (rbsp[ptl] || rbsp[ptl + 1] != 0x80 || rbsp[ptl + 11])
		mtk_venc_err(inst->ctx, "VPS PTL not the expected blank: %02x %02x %02x",
			     rbsp[ptl], rbsp[ptl + 1], rbsp[ptl + 11]);
	rbsp[ptl] = 0x21;
	rbsp[ptl + 1] = 0x60;
	rbsp[ptl + 11] = inst->level * 3;
	memcpy(out, vps, sc);
	return sc + hevce_escape(out + sc, size - sc, rbsp, n);
}

/* ---- register program ---- */

static void hevce_reset(struct venc_hevc_inst *inst)
{
	hevce_w(inst, HEVCE_SW_RST, 0);
	hevce_w(inst, HEVCE_SW_RST, 0);
	hevce_r(inst, HEVCE_SW_RST);
	hevce_w(inst, HEVCE_SW_RST, 1);
	hevce_r(inst, HEVCE_SW_RST);
}

static u32 hevce_qp_period(struct venc_hevc_inst *inst)
{
	return (inst->qp << 26) + (inst->intra_period << 14) + inst->idr_period;
}

static u32 hevce_qp_search(struct venc_hevc_inst *inst)
{
	return ((inst->qp << 10) + (3 << 8)) | 0xa0;
}

static u32 hevce_tools(struct venc_hevc_inst *inst)
{
	return (1 << 13) + (inst->config << 10) + (1 << 8) + (1 << 5) + 3;
}

static u32 hevce_fps_qlimit(struct venc_hevc_inst *inst)
{
	return (inst->fps << 16) | 0x300 | 6;
}

static u32 hevce_qp_bounds(struct venc_hevc_inst *inst)
{
	return (inst->max_qp << 8) + inst->min_qp;
}

/* HEVC_SeqLvlMMRSetting, NBM off. */
static void hevce_seq(struct venc_hevc_inst *inst)
{
	hevce_w(inst, HEVCE_QP_PERIOD, hevce_qp_period(inst));
	hevce_w(inst, HEVCE_QP_SEARCH, hevce_qp_search(inst));
	hevce_w(inst, HEVCE_R00C, 0);
	hevce_w(inst, HEVCE_MB_SIZE, (inst->mb_rows << 16) | inst->mb_cols);
	hevce_w(inst, HEVCE_SRC_FMT, (hevce_scan_tbl[inst->scan] << 28) +
		(inst->mb_cols << 20) + (inst->mb_cols << 11) +
		(inst->pad_w << 5) + inst->pad_h);
	hevce_w(inst, HEVCE_CTB_COUNT, inst->ctb_count);
	hevce_w(inst, HEVCE_PROFILE_LEVEL, (1 << 29) + (inst->level << 22));
	hevce_w(inst, HEVCE_TOOLS, hevce_tools(inst));
	hevce_w(inst, HEVCE_R128, 0);
	hevce_w(inst, HEVCE_BITRATE, inst->bitrate_kbps + 0x60000);
	hevce_w(inst, HEVCE_FPS_QLIMIT, hevce_fps_qlimit(inst));
	hevce_w(inst, HEVCE_QP_BOUNDS, hevce_qp_bounds(inst));
	hevce_w(inst, HEVCE_R054, 0);
	hevce_w(inst, HEVCE_UFO_NBM, 0x10 | inst->ufo);
	if (inst->ufo)
		hevce_w(inst, HEVCE_UFO_PITCH, inst->ufo_luma | (inst->ufo_total << 16));
	if (inst->preultra)
		hevce_w(inst, HEVCE_PREULTRA, 0x600);
	hevce_w(inst, HEVCE_UFO_NBM_OFF, inst->ufo ? 0 : 2);
}

/* HEVC_SetFrmInfo, with intra and IDR period equal as the vendor sets them. */
static void hevce_plan_frame(struct venc_hevc_inst *inst)
{
	u32 f = inst->frame;

	if (f % inst->intra_period == 0) {
		inst->prev_p = false;
		if (f % inst->idr_period == 0) {
			inst->last_intra = f;
			inst->idr_toggle = !inst->idr_toggle;
			inst->idr = true;
		} else {
			inst->idr_toggle = false;
			inst->idr = false;
		}
		inst->slice_type = 2;
		inst->key = true;
	} else {
		inst->idr = false;
		inst->prev_p = (f - 1) % inst->intra_period != 0;
		inst->slice_type = 0;
		inst->key = false;
	}
	if (inst->alt_ref != 1)
		inst->prev_p = false;
}

/*
 * HEVC_SliceSAOInfo: SAO per frame from the statistics of the frame two
 * or one back in a period-4 pattern, thresholds 1/4 luma, 1/2 chroma.
 */
static void hevce_sao_decide(struct venc_hevc_inst *inst)
{
	u32 f = inst->frame, ctb = inst->ctb_count, src;
	bool no_chroma = (inst->config & ~1U) == 6;
	int i;

	if (f == 0) {
		for (i = 0; i < 3; i++) {
			inst->sao_stat_l[i] = ctb;
			inst->sao_stat_c[i] = ctb;
		}
		inst->sao_slot = 0;
		inst->sao_luma = 1;
		inst->sao_chroma = !no_chroma;
		return;
	}
	if (inst->slice_type == 2 || (f & 3) == 0) {
		inst->sao_slot = 0;
		inst->sao_luma = 1;
		inst->sao_chroma = 1;
	} else {
		inst->sao_slot = (f & 1) ? 2 : 1;
		src = inst->sao_slot - 1;
		inst->sao_luma = inst->sao_stat_l[src] * 4 >= ctb;
		inst->sao_chroma = inst->sao_stat_c[src] * 2 >= ctb;
	}
	if (no_chroma)
		inst->sao_chroma = 0;
}

/* HEVC_FrmLvlMMRSetting */
static void hevce_frm(struct venc_hevc_inst *inst)
{
	hevce_w(inst, HEVCE_QP_PERIOD, hevce_qp_period(inst));
	hevce_w(inst, HEVCE_QP_SEARCH, hevce_qp_search(inst));
	hevce_w(inst, HEVCE_R00C, 0);
	hevce_w(inst, HEVCE_FRM_TYPE, 0x8000 + (inst->prev_p << 8) +
		(inst->idr_toggle << 3) + (inst->idr << 2) + inst->slice_type);
	hevce_w(inst, HEVCE_POC, inst->frame);
	hevce_w(inst, HEVCE_FRM_NUM, inst->frame);
	hevce_w(inst, HEVCE_LAST_IRAP, inst->last_intra);
	hevce_sao_decide(inst);
	hevce_w(inst, HEVCE_TOOLS, hevce_tools(inst) +
		(inst->alt_ref == 1 ? 0x80 : 0) +
		(inst->sao_luma << 4) + (inst->sao_chroma << 3));
	hevce_w(inst, HEVCE_BITRATE, inst->bitrate_kbps + 0x40000);
	hevce_w(inst, HEVCE_FPS_QLIMIT, hevce_fps_qlimit(inst));
	hevce_w(inst, HEVCE_QP_BOUNDS, hevce_qp_bounds(inst));
	hevce_w(inst, HEVCE_R054, 0);
}

/* HEVC_SetHWModeSel: without RC, frames use the header base too. */
static void hevce_mode_sel(struct venc_hevc_inst *inst, bool frame_job)
{
	u32 v = 0x2000000 | 4;

	if (frame_job && inst->rc_hw)
		v = 0xf200004 | (inst->frame ? 0x800000 : 0x400000);
	v += (inst->first << 19) + (inst->rc_hw << 4) + 1;
	if (inst->preultra)
		v += (1 << 15) + (1 << 14) + (0x1ff << 5);
	inst->first = false;
	hevce_w(inst, HEVCE_MODE_SEL, v);
	hevce_r(inst, HEVCE_MB_SIZE);
	hevce_r(inst, HEVCE_CTB_COUNT);
}

static int hevce_wait(struct venc_hevc_inst *inst, u32 bit)
{
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	u32 st;
	int ret;

	if (hevce_poll) {
		ret = readl_poll_timeout(inst->base + HEVCE_IRQ_STATUS, st, st & bit,
					 20, HEVCE_TIMEOUT_MS * USEC_PER_MSEC);
		if (!ret)
			writel(st & HEVCE_IRQ_ALL, inst->base + HEVCE_IRQ_ACK);
	} else {
		ret = mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
						   HEVCE_TIMEOUT_MS, 0);
		st = ctx->irq_status;
	}
	if (ret) {
		mtk_venc_err(ctx, "job 0x%x timed out, +0x05c=0x%08x +0x098=0x%08x",
			     bit, readl(inst->base + HEVCE_IRQ_STATUS),
			     readl(inst->base + HEVCE_BS_BYTES));
		return -ETIMEDOUT;
	}
	if (!(st & bit)) {
		mtk_venc_err(ctx, "job 0x%x ended with status 0x%08x", bit, st);
		return -EIO;
	}
	return 0;
}

/* HEVC_BitRateAdjustment ratio steps, 2^(k/6) as the vendor rounds them, x1e6. */
static u32 hevce_gov_steps(u64 num, u64 den)
{
	static const u32 thr[] = { 1121658, 1258988, 1413132, 1586148, 1780347, 1998323 };
	int k;

	for (k = 0; k < ARRAY_SIZE(thr); k++)
		if (num * 1000000 < den * thr[k])
			return k + 1;
	return 7;
}

/*
 * HEVC_BitRateAdjustment against the target, not a fixed 55 Mbit/s; starts at 51 so the RC unit
 * lands from frame 0. Under target it steps one less, so within 2^(1/6) the bound holds.
 */
static void hevce_governor(struct venc_hevc_inst *inst, u32 bytes)
{
	u32 f = inst->rc_frame++;
	u64 rate, target = (u64)inst->bitrate_kbps * 1000;
	int qp = inst->max_qp;

	if (!f) {
		inst->avg_bits = bytes * 8;
		return;
	}
	inst->avg_bits = (bytes * 8 + inst->avg_bits * 7) >> 3;
	if (f <= HEVCE_GOV_START || !target)
		return;
	rate = (u64)inst->fps * inst->avg_bits;
	if (rate > target)
		qp += hevce_gov_steps(rate, target);
	else
		qp -= (rate ? hevce_gov_steps(target, rate) : 7) - 1;
	inst->max_qp = clamp(qp, max_t(int, HEVCE_GOV_QP_LOWER, inst->min_qp), HEVCE_GOV_QP_UPPER);
}

/* 2^(k/6) x1000: QP steps of 6 halve the bits. */
static const u16 hevce_pow6[6] = { 1000, 1122, 1260, 1414, 1587, 1782 };

static u64 hevce_qscale(u32 qp)
{
	return (u64)hevce_pow6[qp % 6] << (qp / 6);
}

/*
 * AP rate control: the lowest QP whose predicted GOP fits the budget, the
 * debt repaid over two seconds. Bits are modelled as complexity / 2^(QP/6).
 */
static void hevce_rc_pick(struct venc_hevc_inst *inst)
{
	u64 frame_bits = (u64)inst->bitrate_kbps * 1000 / inst->fps;
	u32 n = inst->intra_period, left = n - inst->frame % n;
	u64 cplx, budget;
	s64 b;
	int qp, lo, hi;

	if (!inst->cplx_i)
		return;
	if (!inst->cplx_p)
		inst->cplx_p = inst->cplx_i / 4;
	/* the rest of this GOP, then a whole one at the same QP */
	cplx = (inst->key ? inst->cplx_i : inst->cplx_p) +
	       (u64)(left - 1 + n - 1) * inst->cplx_p + inst->cplx_i;
	b = (s64)frame_bits * (left + n);
	b -= div_s64(inst->rc_debt * (left + n), 2 * inst->fps);
	budget = max_t(s64, b, frame_bits * (left + n) / 4);

	lo = max_t(int, (int)inst->qp - 4, inst->min_qp);
	hi = min_t(int, (int)inst->qp + 4, 51);
	for (qp = lo; qp < hi; qp++)
		if (div64_u64(cplx * 1000, hevce_qscale(qp)) <= budget)
			break;
	inst->qp = qp;
}

/* First frame: QP 30 codes about 0.072 bits per pixel, 2^(1/6) per step. */
static u32 hevce_rc_start_qp(struct venc_hevc_inst *inst)
{
	u64 mbpp = div64_u64((u64)inst->bitrate_kbps * 1000000,
			     (u64)inst->fps * inst->width * inst->height);
	u32 qp;

	for (qp = HEVCE_RC_MIN_QP; qp < 51; qp++)
		if (hevce_qscale(qp) * mbpp >= hevce_qscale(30) * 72)
			break;
	return qp;
}

static void hevce_rc_update(struct venc_hevc_inst *inst, u32 bytes)
{
	u64 bits = (u64)bytes * 8, c = div64_u64(bits * hevce_qscale(inst->qp), 1000);

	inst->rc_debt += bits - (u64)inst->bitrate_kbps * 1000 / inst->fps;
	if (hevce_trace)
		pr_info("XDHEVCE rc frame %u %c qp %u bits %llu debt %lld\n", inst->frame,
			inst->key ? 'I' : 'P', inst->qp, bits, inst->rc_debt);
	if (inst->key)
		inst->cplx_i = inst->cplx_i ? (inst->cplx_i + c) / 2 : c;
	else
		inst->cplx_p = inst->cplx_p ? (inst->cplx_p * 3 + c) / 4 : c;
}

/* HEVC_EncodeVPS / HEVC_EncodePPS: returns the NAL length in bytes. */
static int hevce_header_job(struct venc_hevc_inst *inst, u32 start, u32 irq,
			    dma_addr_t iova, u32 size)
{
	int ret;
	u32 len;

	hevce_w(inst, HEVCE_BS_SIZE, size >> 7);
	hevce_w(inst, HEVCE_BS_ADDR, iova >> 4);
	hevce_mode_sel(inst, false);
	hevce_w(inst, HEVCE_IRQ_EN, HEVCE_IRQ_ALL);
	hevce_w(inst, HEVCE_JOB_EN, 1);
	hevce_w(inst, HEVCE_START, start);
	ret = hevce_wait(inst, irq);
	len = hevce_r(inst, HEVCE_BS_BYTES);
	hevce_w(inst, HEVCE_TOOLS, 0);
	hevce_w(inst, HEVCE_JOB_EN, 0);
	hevce_r(inst, HEVCE_STAT0);
	if (ret) {
		hevce_w(inst, HEVCE_SW_RST, 0);
		return ret;
	}
	if (!len || len > size) {
		mtk_venc_err(inst->ctx, "header job 0x%x wrote %u bytes", start, len);
		return -EIO;
	}
	return len;
}

/* hevc_enc_encode op 1: VPS, SPS, PPS into inst->hdr in that order. */
static int hevce_encode_headers(struct venc_hevc_inst *inst)
{
	struct mtk_vcodec_mem *hb = &inst->buf[HEVCE_BUF_HDR];
	u32 half = hb->size / 2;
	u8 sps[64];
	u32 sps_len, vps_len, n;
	int vps, pps;

	inst->first = true;
	hevce_reset(inst);
	hevce_seq(inst);
	sps_len = hevce_write_sps(inst, sps, sizeof(sps));
	vps = hevce_header_job(inst, HEVCE_START_VPS, HEVCE_IRQ_VPS,
			       hb->dma_addr, half);
	if (vps < 0)
		return vps;
	pps = hevce_header_job(inst, HEVCE_START_PPS, HEVCE_IRQ_PPS,
			       hb->dma_addr + half, half);
	if (pps < 0)
		return pps;

	vps_len = hevce_fix_vps(inst, inst->hdr, sizeof(inst->hdr), hb->va, vps);
	if (!vps_len || vps_len + sps_len + pps > sizeof(inst->hdr)) {
		mtk_venc_err(inst->ctx, "headers do not fit: vps %d sps %u pps %d",
			     vps, sps_len, pps);
		return -EIO;
	}
	n = vps_len;
	memcpy(inst->hdr + n, sps, sps_len);
	n += sps_len;
	memcpy(inst->hdr + n, hb->va + half, pps);
	n += pps;
	inst->hdr_len = n;
	inst->hdr_done = true;
	mtk_venc_debug(inst->ctx, "headers vps %u sps %u pps %d", vps_len, sps_len, pps);
	return 0;
}

/* hevc_enc_encode op 4 */
static int hevce_encode_frame(struct venc_hevc_inst *inst,
			      struct venc_frm_buf *frm, dma_addr_t bs_iova,
			      u32 bs_size, u32 *bytes)
{
	struct mtk_vcodec_mem *b = inst->buf;
	bool odd = inst->frame & 1;
	dma_addr_t u, v;
	u32 sao;
	int ret;

	u = frm->fb_addr[inst->swap_uv ? 2 : 1].dma_addr;
	v = frm->fb_addr[inst->swap_uv ? 1 : 2].dma_addr;

	hevce_reset(inst);
	hevce_seq(inst);
	hevce_frm(inst);

	hevce_w(inst, HEVCE_BS_SIZE, bs_size >> 7);
	hevce_w(inst, HEVCE_BS_ADDR, bs_iova >> 4);
	hevce_w(inst, HEVCE_SRC_Y, frm->fb_addr[0].dma_addr >> 4);
	hevce_w(inst, HEVCE_SRC_U, u >> 4);
	if (inst->three_plane)
		hevce_w(inst, HEVCE_SRC_V, v >> 4);
	hevce_w(inst, HEVCE_REC_Y, b[odd ? HEVCE_BUF_REC0_Y : HEVCE_BUF_REC1_Y].dma_addr >> 4);
	hevce_w(inst, HEVCE_REC_C, inst->ufo ? 0 :
		b[odd ? HEVCE_BUF_REC0_C : HEVCE_BUF_REC1_C].dma_addr >> 4);
	hevce_w(inst, HEVCE_REF_Y, b[odd ? HEVCE_BUF_REC1_Y : HEVCE_BUF_REC0_Y].dma_addr >> 4);
	hevce_w(inst, HEVCE_REF_C, inst->ufo ? 0 :
		b[odd ? HEVCE_BUF_REC1_C : HEVCE_BUF_REC0_C].dma_addr >> 4);
	hevce_w(inst, HEVCE_MV_OUT, b[odd ? HEVCE_BUF_MV1 : HEVCE_BUF_MV0].dma_addr >> 4);
	hevce_w(inst, HEVCE_MV_IN, b[odd ? HEVCE_BUF_MV0 : HEVCE_BUF_MV1].dma_addr >> 4);
	if (inst->rc_hw) {
		hevce_w(inst, HEVCE_RC_CODE, b[HEVCE_BUF_RC_CODE].dma_addr >> 4);
		hevce_w(inst, HEVCE_RC_INFO, b[HEVCE_BUF_RC_INFO].dma_addr >> 4);
	}
	hevce_w(inst, HEVCE_IRQ_EN, HEVCE_IRQ_ALL);
	hevce_mode_sel(inst, true);
	hevce_w(inst, HEVCE_JOB_EN, 1);
	hevce_w(inst, HEVCE_START, HEVCE_START_FRAME);
	ret = hevce_wait(inst, HEVCE_IRQ_FRAME);

	*bytes = hevce_r(inst, HEVCE_BS_BYTES);
	sao = hevce_r(inst, HEVCE_SAO_STAT);
	inst->sao_stat_l[inst->sao_slot] = sao >> 16;
	inst->sao_stat_c[inst->sao_slot] = sao & 0xffff;
	if (hevce_trace > 1) {
		u32 o;

		for (o = HEVCE_STAT0; o <= HEVCE_STAT7; o += 4)
			hevce_r(inst, o);
	}
	hevce_w(inst, HEVCE_TOOLS, 0);
	hevce_w(inst, HEVCE_JOB_EN, 0);
	if (ret) {
		hevce_w(inst, HEVCE_SW_RST, 0);
		return ret;
	}
	if (!*bytes || *bytes > bs_size) {
		mtk_venc_err(inst->ctx, "frame %u wrote %u bytes of %u",
			     inst->frame, *bytes, bs_size);
		return -EIO;
	}
	if (inst->rc_hw)
		hevce_governor(inst, *bytes);
	else if (inst->rc_sw)
		hevce_rc_update(inst, *bytes);
	inst->frame++;
	return 0;
}

static int hevce_frame_to_bs(struct venc_hevc_inst *inst,
			     struct venc_frm_buf *frm,
			     struct mtk_vcodec_mem *bs,
			     struct venc_done_result *result)
{
	struct device *dev;
	bool with_hdr;
	u32 off, hdr, bytes, sc;
	u8 *p;
	int ret;

	hevce_plan_frame(inst);
	if (inst->rc_sw)
		hevce_rc_pick(inst);
	with_hdr = inst->prepend_hdr || (inst->idr && inst->frame);
	hdr = with_hdr ? inst->hdr_len : 0;
	/*
	 * The engine drops the low bits of +0x064 and writes from the 128-byte
	 * boundary below; one spare byte widens a 3-byte start code.
	 */
	off = hdr ? ALIGN(hdr + 1, 128) : 0;
	if (!bs->va || bs->size <= off + SZ_1K)
		return -EINVAL;

	ret = hevce_encode_frame(inst, frm, bs->dma_addr + off, bs->size - off, &bytes);
	if (ret)
		return ret;

	/* The capture buffer is non-coherent: see the engine's bytes, then publish ours. */
	dev = &inst->ctx->dev->plat_dev->dev;
	dma_sync_single_for_cpu(dev, bs->dma_addr, off + bytes, DMA_FROM_DEVICE);
	p = bs->va;
	if (hevce_trace)
		pr_info("XDHEVCE bs +%u: %*ph\n", off, 16, p + off);
	sc = hevce_start_code_len(p + off, bytes) == 3;
	memmove(p + hdr + sc, p + off, bytes);
	if (sc)
		p[hdr] = 0;
	if (with_hdr)
		memcpy(p, inst->hdr, hdr);
	inst->prepend_hdr = false;
	dma_sync_single_for_device(dev, bs->dma_addr, hdr + sc + bytes, DMA_TO_DEVICE);

	result->bs_size = hdr + sc + bytes;
	result->is_key_frm = inst->key;
	return 0;
}

static int hevc_enc_encode(void *handle, enum venc_start_opt opt,
			   struct venc_frm_buf *frm_buf,
			   struct mtk_vcodec_mem *bs_buf,
			   struct venc_done_result *result)
{
	struct venc_hevc_inst *inst = handle;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	int ret = 0;

	if (!inst->buf_allocated)
		return -EINVAL;

	if (!hevce_poll)
		enable_irq(ctx->dev->enc_irq);

	if (!inst->hdr_done) {
		ret = hevce_encode_headers(inst);
		if (ret)
			goto out;
	}

	switch (opt) {
	case VENC_START_OPT_ENCODE_SEQUENCE_HEADER:
		if (!bs_buf->va || bs_buf->size < inst->hdr_len) {
			ret = -EINVAL;
			break;
		}
		memcpy(bs_buf->va, inst->hdr, inst->hdr_len);
		result->bs_size = inst->hdr_len;
		result->is_key_frm = false;
		break;
	case VENC_START_OPT_ENCODE_FRAME:
		ret = hevce_frame_to_bs(inst, frm_buf, bs_buf, result);
		break;
	default:
		ret = -EINVAL;
		break;
	}

out:
	if (!hevce_poll)
		disable_irq(ctx->dev->enc_irq);
	if (ret)
		mtk_venc_err(ctx, "opt %d failed %d", opt, ret);
	return ret;
}

static void hevce_free_bufs(struct venc_hevc_inst *inst)
{
	int i;

	for (i = 0; i < HEVCE_BUF_MAX; i++)
		if (inst->buf[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->buf[i]);
	inst->buf_allocated = false;
}

/* HEVC_AllocWorkBuf: two recon buffers (luma and chroma share one under UFO), MV, headers, RC. */
static int hevce_alloc_bufs(struct venc_hevc_inst *inst)
{
	u32 rows32 = inst->buf_h / 32;
	size_t rec_y = (size_t)rows32 * inst->mb_cols * 0x200;
	size_t rec_c = rec_y / 2;
	size_t mv = (size_t)rows32 * DIV_ROUND_UP(inst->buf_w, 64) * 32;
	size_t size[HEVCE_BUF_MAX];
	int i, ret;

	if (inst->ufo) {
		rec_y = (size_t)((8 * inst->buf_h + 0x78) & ~0x7fU) * inst->ufo_total + 0x200;
		rec_c = 0;
	}
	size[HEVCE_BUF_REC0_Y] = rec_y;
	size[HEVCE_BUF_REC0_C] = rec_c;
	size[HEVCE_BUF_REC1_Y] = rec_y;
	size[HEVCE_BUF_REC1_C] = rec_c;
	size[HEVCE_BUF_MV0] = mv;
	size[HEVCE_BUF_MV1] = mv;
	size[HEVCE_BUF_HDR] = 2 * HEVCE_HDR_JOB_SIZE;
	size[HEVCE_BUF_RC_CODE] = inst->rc_hw ? HEVCE_RC_FW_SIZE : 0;
	size[HEVCE_BUF_RC_INFO] = inst->rc_hw ? HEVCE_RC_INFO_SIZE : 0;

	for (i = 0; i < HEVCE_BUF_MAX; i++) {
		if (!size[i])
			continue;
		inst->buf[i].size = PAGE_ALIGN(size[i]);
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->buf[i]);
		if (ret) {
			hevce_free_bufs(inst);
			return ret;
		}
		memset(inst->buf[i].va, 0, inst->buf[i].size);
	}
	if (inst->rc_hw)
		memcpy(inst->buf[HEVCE_BUF_RC_CODE].va, inst->rc_fw->data, HEVCE_RC_FW_SIZE);
	inst->buf_allocated = true;
	return 0;
}

/* HEVC_SetEncParam's size- and rate-dependent choice of +0x038 config. */
static u32 hevce_config(u32 w, u32 h, u32 fps)
{
	if (w <= 1920 && h <= 1088 && fps == 30)
		return 0;
	if (w == 1920 && h == 1088 && fps == 60)
		return 2;
	return 7;
}

/* The RC microcode is the vendor's; without it, fall back to fixed QP. */
static bool hevce_rc_available(struct venc_hevc_inst *inst)
{
	struct device *dev = &inst->ctx->dev->plat_dev->dev;

	if (!inst->rc_fw && firmware_request_nowarn(&inst->rc_fw, HEVCE_RC_FW, dev))
		inst->rc_fw = NULL;
	if (inst->rc_fw && inst->rc_fw->size != HEVCE_RC_FW_SIZE) {
		dev_warn_once(dev, "%s is %zu bytes, not %u\n", HEVCE_RC_FW,
			      inst->rc_fw->size, HEVCE_RC_FW_SIZE);
		release_firmware(inst->rc_fw);
		inst->rc_fw = NULL;
	}
	if (!inst->rc_fw)
		dev_info_once(dev, "no %s: HEVC rate control runs on the AP\n", HEVCE_RC_FW);
	return inst->rc_fw;
}

static int hevce_set_enc(struct venc_hevc_inst *inst, struct venc_enc_param *p)
{
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	u32 period;

	switch (p->input_yuv_fmt) {
	case VENC_YUV_FORMAT_I420:
		inst->scan = 3;
		inst->three_plane = true;
		inst->swap_uv = false;
		break;
	case VENC_YUV_FORMAT_YV12:
		inst->scan = 3;
		inst->three_plane = true;
		inst->swap_uv = true;
		break;
	case VENC_YUV_FORMAT_NV12:
		inst->scan = 0;
		inst->three_plane = false;
		inst->swap_uv = false;
		break;
	default:
		mtk_venc_err(ctx, "input format %d not supported", p->input_yuv_fmt);
		return -EINVAL;
	}

	inst->width = p->width;
	inst->height = p->height;
	inst->buf_w = ALIGN(p->width, 32);
	inst->buf_h = ALIGN(p->height, 32);
	/* The hardware takes its pitch from +0x028 in 16-pixel units. */
	if (p->buf_width != inst->buf_w || p->buf_height < inst->buf_h ||
	    (p->width & 1) || (p->height & 1)) {
		mtk_venc_err(ctx, "visible %ux%u needs a %ux%u buffer, got %ux%u",
			     p->width, p->height, inst->buf_w, inst->buf_h,
			     p->buf_width, p->buf_height);
		return -EINVAL;
	}
	inst->mb_cols = inst->buf_w / 16;
	inst->mb_rows = inst->buf_h / 16;
	inst->ctb_count = DIV_ROUND_UP(p->height, 32) * DIV_ROUND_UP(p->width, 32);
	inst->pad_w = inst->buf_w - p->width;
	inst->pad_h = inst->buf_h - p->height;
	inst->ufo = hevce_ufo;
	inst->ufo_luma = (inst->mb_cols * 2331 + 1023) >> 10;
	inst->ufo_total = inst->ufo_luma + ((inst->mb_cols * 777 + 1023) >> 10);

	inst->fps = p->frm_rate ? p->frm_rate : HEVCE_DEFAULT_FPS;
	inst->bitrate_kbps = p->bitrate / 1000;
	period = p->gop_size ? p->gop_size : p->intra_period;
	if (!period)
		period = inst->fps;
	inst->intra_period = min_t(u32, period, HEVCE_MAX_INTRA_PERIOD);
	inst->idr_period = inst->intra_period;
	inst->qp = clamp(p->hevc_qp, 1U, 51U);
	inst->rc_hw = p->rc_frame && inst->bitrate_kbps && hevce_rc_available(inst);
	inst->rc_sw = p->rc_frame && inst->bitrate_kbps && !inst->rc_hw;
	if (inst->rc_hw) {
		inst->max_qp = HEVCE_GOV_QP_UPPER;
		inst->min_qp = HEVCE_DEFAULT_MIN_QP;
	} else if (inst->rc_sw) {
		inst->max_qp = 51;
		inst->min_qp = HEVCE_RC_MIN_QP;
		inst->qp = hevce_rc_start_qp(inst);
		if (hevce_trace)
			pr_info("XDHEVCE rc %u kbit/s %u fps period %u start qp %u\n",
				inst->bitrate_kbps, inst->fps, inst->intra_period, inst->qp);
	} else {
		inst->max_qp = max_t(u32, inst->qp, HEVCE_DEFAULT_MAX_QP);
		inst->min_qp = min_t(u32, inst->qp, HEVCE_DEFAULT_MIN_QP);
	}
	inst->rc_frame = 0;
	inst->avg_bits = 0;
	inst->cplx_i = 0;
	inst->cplx_p = 0;
	inst->rc_debt = 0;
	inst->level = p->hevc_level;
	inst->config = hevce_config(inst->buf_w, inst->buf_h, inst->fps);
	inst->preultra = true;
	inst->alt_ref = 1;

	inst->frame = 0;
	inst->idr_toggle = false;
	inst->hdr_done = false;

	mtk_venc_debug(ctx, "%ux%u buf %ux%u scan %u qp %u period %u fps %u level %u rc %u kbps %u",
		       inst->width, inst->height, inst->buf_w, inst->buf_h,
		       inst->scan, inst->qp, inst->intra_period, inst->fps, inst->level,
		       inst->rc_hw, inst->bitrate_kbps);

	if (inst->buf_allocated)
		hevce_free_bufs(inst);
	return hevce_alloc_bufs(inst);
}

static int hevc_enc_set_param(void *handle, enum venc_set_param_type type,
			      struct venc_enc_param *p)
{
	struct venc_hevc_inst *inst = handle;

	switch (type) {
	case VENC_SET_PARAM_ENC:
		return hevce_set_enc(inst, p);
	case VENC_SET_PARAM_PREPEND_HEADER:
		inst->prepend_hdr = true;
		return 0;
	case VENC_SET_PARAM_FORCE_INTRA:
		inst->frame = 0;
		return 0;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		inst->bitrate_kbps = p->bitrate / 1000;
		if (hevce_trace)
			pr_info("XDHEVCE rc adjust %u kbit/s\n", inst->bitrate_kbps);
		return 0;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		if (p->frm_rate)
			inst->fps = p->frm_rate;
		if (hevce_trace)
			pr_info("XDHEVCE rc adjust %u fps\n", p->frm_rate);
		return 0;
	case VENC_SET_PARAM_GOP_SIZE:
	case VENC_SET_PARAM_INTRA_PERIOD:
		if (p->gop_size || p->intra_period) {
			u32 period = p->gop_size ? p->gop_size : p->intra_period;

			period = min_t(u32, period, HEVCE_MAX_INTRA_PERIOD);
			/* The core re-sends an unchanged period mid-stream. */
			if (period != inst->intra_period) {
				inst->intra_period = period;
				inst->idr_period = period;
				inst->frame = 0;
			}
		}
		return 0;
	default:
		return 0;
	}
}

static int hevc_enc_init(struct mtk_vcodec_enc_ctx *ctx)
{
	struct venc_hevc_inst *inst;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->base = mtk_vcodec_get_reg_addr(ctx->dev->reg_base, VENC_SYS);
	if (!inst->base) {
		kfree(inst);
		return -ENODEV;
	}
	ctx->drv_handle = inst;
	return 0;
}

static int hevc_enc_deinit(void *handle)
{
	struct venc_hevc_inst *inst = handle;

	if (inst->buf_allocated)
		hevce_free_bufs(inst);
	release_firmware(inst->rc_fw);
	kfree(inst);
	return 0;
}

const struct venc_common_if venc_hevc_if = {
	.init = hevc_enc_init,
	.encode = hevc_enc_encode,
	.set_param = hevc_enc_set_param,
	.deinit = hevc_enc_deinit,
};
