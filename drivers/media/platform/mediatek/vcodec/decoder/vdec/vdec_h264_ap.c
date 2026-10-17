// SPDX-License-Identifier: GPL-2.0
/*
 * MT8173 H.264 decode driven from the AP, without the VPU firmware.
 *
 * The register program follows MediaTek's userspace decoder (libvcodecdrv's
 * H264_HAL_* and the slice handler that calls it); where the VPU firmware
 * programs the hardware differently (separate chroma references, the UFO
 * length tables, the prediction buffer) its values were read back from the
 * hardware after firmware decodes. One slice per hardware run, as the
 * firmware does: the CPU reads each slice header through the AVC VLD's own
 * bit reader, so the decode continues from where that parse stops, and the
 * hardware parses ref_pic_list_modification and pred_weight_table itself.
 *
 * Parameter sets, POC, reference marking, list initialisation and output
 * order are done here, per ITU-T H.264 8.2 and C.4. Frame pictures only
 * (progressive and MBAFF); field pictures are refused.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sort.h>

#include "../vdec_drv_if.h"
#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_vpu_if.h"

bool h264_dec_ap;
module_param(h264_dec_ap, bool, 0644);
MODULE_PARM_DESC(h264_dec_ap, "H.264 decode: AP drives the hardware (1) or the VPU firmware (0), new sessions");

static bool h264_ap_trace;
module_param(h264_ap_trace, bool, 0644);
MODULE_PARM_DESC(h264_ap_trace, "Log each AP-decoded H.264 slice and the reference lists");

#define H264_DPB		17	/* 16 references plus the picture being decoded */
#define H264_MAX_SPS		32
#define H264_MAX_PPS		256
#define H264_MAX_LIST		32
#define H264_BS_MIN		(1024 * 1024)
#define H264_BS_SLACK		0x400
#define H264_PRED_SZ		(32 * 1024)
#define H264_NO_REF		0x3ffff

enum { H264_P, H264_B, H264_I, H264_SP, H264_SI };

enum { REF_NONE, REF_SHORT, REF_LONG };

struct h264_sps {
	bool valid;
	u8 profile_idc;
	u8 level_idc;
	u8 chroma_format_idc;
	u8 bit_depth_luma;
	u8 bit_depth_chroma;
	bool scaling_present;
	u8 sl4[6][16];
	u8 sl8[2][64];
	u32 log2_max_frame_num;
	u32 poc_type;
	u32 log2_max_poc_lsb;
	bool delta_pic_order_always_zero;
	s32 offset_for_non_ref_pic;
	s32 offset_for_top_to_bottom;
	u32 num_ref_frames_in_poc_cycle;
	s32 offset_for_ref_frame[256];
	u32 max_num_ref_frames;
	bool gaps_allowed;
	u32 mb_w;
	u32 map_h;
	bool frame_mbs_only;
	bool mbaff;
	bool direct_8x8;
	u32 crop[4];		/* left, right, top, bottom, in pixels */
	int max_reorder;	/* -1 when the VUI does not say */
	int max_dec_buf;
};

struct h264_pps {
	bool valid;
	u8 sps_id;
	bool cabac;
	bool bottom_field_pic_order;
	u32 num_ref_idx_def[2];
	bool weighted_pred;
	u8 weighted_bipred_idc;
	s32 pic_init_qp_minus26;
	s32 chroma_qp_offset;
	bool deblock_ctrl;
	bool constrained_intra;
	bool redundant_pic_cnt;
	bool transform_8x8;
	bool scaling_present;
	u8 sl4[6][16];
	u8 sl8[2][64];
	s32 second_chroma_qp_offset;
};

struct h264_slice {
	u32 nal_ref_idc;
	bool idr;
	u32 first_mb;
	u32 slice_type;		/* raw, 0..9 */
	u32 type;		/* slice_type % 5 */
	u32 pps_id;
	u32 frame_num;
	u32 idr_pic_id;
	u32 poc_lsb;
	s32 delta_poc_bottom;
	s32 delta_poc[2];
	bool direct_spatial;
	u32 num_ref_idx[2];
	bool no_output_of_prior_pics;
	bool long_term_reference;
	bool adaptive;
	u32 nmmco;
	struct { u32 op, a, b; } mmco[66];
	bool mmco5;
	u32 cabac_init_idc;
	s32 qp_delta;
	u32 disable_deblock;
	s32 alpha;
	s32 beta;
};

/* One frame store: a decoded or "non-existing" frame, and its reference state. */
struct h264_pic {
	bool used;
	bool non_existing;
	struct vdec_fb *fb;
	u32 frame_num;
	s32 frame_num_wrap;
	u32 lt_idx;
	u8 ref;
	bool output;		/* still waiting to be output */
	bool mbaff;
	s32 top;
	s32 bot;
	s32 poc;
};

/* The fields 7.4.1.2.4 compares to find the first slice of a new picture. */
struct h264_peek {
	u32 first_mb;
	u32 type;
	u32 pps_id;
	u32 frame_num;
	u32 nal_ref_idc;
	bool idr;
	u32 idr_pic_id;
	u32 poc_lsb;
	s32 delta[3];
};

struct vdec_h264_ap_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	void __iomem *misc, *ld, *top, *cm, *ad, *av, *pp;
	struct vdec_pic_info pic;
	struct h264_sps *sps;
	struct h264_pps *pps;
	const struct h264_sps *act_sps;
	const struct h264_pps *act_pps;
	struct h264_slice sh;
	struct h264_pic dpb[H264_DPB];
	struct mtk_vcodec_mem mv[H264_DPB];
	struct mtk_vcodec_mem pred;
	struct mtk_vcodec_mem bs;
	bool bufs_valid;
	/* the picture being gathered: its slices staged in bs, its capture buffer */
	u32 au_len;
	u32 au_slices;
	u32 au_count;
	struct vdec_fb *au_fb;
	struct h264_peek au_first;
	/* the picture being decoded */
	int cur;
	bool active;
	bool have_start;
	u32 mbs_done;
	struct vdec_fb *fill;
	/* POC and frame_num state from the previous pictures */
	s32 prev_poc_msb;
	s32 prev_poc_lsb;
	u32 prev_frame_num;
	u32 prev_ref_frame_num;
	u32 prev_frame_num_offset;
	bool prev_mmco5;
	s32 prev_top_after_mmco5;
	s32 frame_num_offset;
	int max_lt_idx;		/* -1: no long-term frame indices */
	/* the lists as initialised, as slot indices */
	int list[2][H264_MAX_LIST];
	u32 nlist[2];
	/* output order: decoded frames not yet shown, then the display queue */
	struct vdec_fb *disp_q[2 * H264_DPB];
	unsigned int disp_head, disp_tail;
	struct vdec_fb *free_q[4 * H264_DPB];
	unsigned int free_head, free_tail;
	u32 frm_cnt;
};

/* Registers by window. */
#define MISC_SYS_SEL		0x084
#define MISC_SPEC_CON		0x0c8
#define MISC_FUNC_CON		0x0cc
#define MISC_DCM_CON		0x0ec
#define MISC_SRST		0x0f4
#define MISC_IRQ_CON		0x178
#define LD_FETCH		0x08c
#define LD_RPTR			0x0b0
#define LD_START		0x0b4
#define LD_END			0x0b8
#define LD_FETCH_STAT		0x0e8
#define LD_PROC_STAT		0x0f4
#define LD_SRST			0x108
#define LD_LIMIT		0x110
#define AD_PEEK			0x000
#define AD_CTRL			0x084
#define AD_SPS			0x088
#define AD_SHDR0		0x08c
#define AD_PPS0			0x090
#define AD_PPS1			0x094
#define AD_SHDR1		0x098
#define AD_SHDR2		0x09c
#define AD_MAX_PIC_NUM		0x0a0
#define AD_CUR_PIC_NUM		0x0a4
#define AD_P_PICNUM		0x0a8
#define AD_B0_PICNUM		0x128
#define AD_B1_PICNUM		0x1a8
#define AD_LIST_RST		0x228
#define AD_REORDER		0x22c
#define AD_PRED_WEIGHT		0x230
#define AD_CABAC_INIT		0x234
#define AD_START		0x238
#define AD_UE			0x23c
#define AD_SE			0x240
#define AD_BUSY			0x25c
#define AD_COMPLETE		0x278
#define AD_ERR_MASK		0x280
#define AD_ERR		0x284
#define AD_BS_RST		0x28c
#define CM_P_Y			0x3dc
#define CM_B0_Y			0x45c
#define CM_B1_Y			0x4dc
#define CM_REF_C_OFF		0x784	/* each list's chroma table follows its luma table by this */
#define AV_P			0x000
#define AV_B0			0x080
#define AV_B1			0x100
#define AV_COL			0x180
#define AV_POC			0x200
#define AV_MV_OUT		0x20c
#define AV_DIRECT		0x220

#define W(base, off, v)		writel(v, inst->base + (off))
#define R(base, off)		readl(inst->base + (off))

/* Bit reader over an RBSP held in memory: SPS and PPS. */
struct h264_rbsp {
	const u8 *p;
	u32 n;
	u32 pos;
	u32 zeros;
};

static u32 rb_bit(struct h264_rbsp *r)
{
	u32 byte = r->pos >> 3, bit;

	if (byte >= r->n)
		return 0;
	bit = (r->p[byte] >> (7 - (r->pos & 7))) & 1;
	r->pos++;
	if (!(r->pos & 7)) {
		r->zeros = r->p[byte] ? 0 : r->zeros + 1;
		/* emulation prevention: 00 00 03 */
		if (r->zeros == 2 && (r->pos >> 3) < r->n && r->p[r->pos >> 3] == 3) {
			r->pos += 8;
			r->zeros = 0;
		}
	}
	return bit;
}

static u32 rb_u(struct h264_rbsp *r, u32 n)
{
	u32 v = 0;

	while (n--)
		v = v << 1 | rb_bit(r);
	return v;
}

static u32 rb_ue(struct h264_rbsp *r)
{
	u32 lead = 0;

	while (lead < 32 && !rb_bit(r)) {
		if ((r->pos >> 3) >= r->n)
			return 0;
		lead++;
	}
	return lead ? (1U << lead) - 1 + rb_u(r, lead) : 0;
}

static s32 rb_se(struct h264_rbsp *r)
{
	u32 k = rb_ue(r);

	return k & 1 ? (s32)((k + 1) >> 1) : -(s32)(k >> 1);
}

static bool rb_more(struct h264_rbsp *r)
{
	u32 i, last = r->n;

	/* the last set bit of the RBSP is the stop bit */
	while (last && !r->p[last - 1])
		last--;
	if (!last)
		return false;
	for (i = 0; i < 8 && !(r->p[last - 1] & (1 << i)); i++)
		;
	return r->pos < (last - 1) * 8 + 7 - i;
}

/* Table 7-3 and 7-4, in the order they are coded (zig-zag). */
static const u8 h264_def4[2][16] = {
	{ 6, 13, 13, 20, 20, 20, 28, 28, 28, 28, 32, 32, 32, 37, 37, 42 },
	{ 10, 14, 14, 20, 20, 20, 24, 24, 24, 24, 27, 27, 27, 30, 30, 34 },
};

static const u8 h264_def8[2][64] = {
	{ 6, 10, 10, 13, 11, 13, 16, 16, 16, 16, 18, 18, 18, 18, 18, 23,
	  23, 23, 23, 23, 23, 25, 25, 25, 25, 25, 25, 25, 27, 27, 27, 27,
	  27, 27, 27, 27, 29, 29, 29, 29, 29, 29, 29, 31, 31, 31, 31, 31,
	  31, 33, 33, 33, 33, 33, 36, 36, 36, 36, 38, 38, 38, 40, 40, 42 },
	{ 9, 13, 13, 15, 13, 15, 17, 17, 17, 17, 19, 19, 19, 19, 19, 21,
	  21, 21, 21, 21, 21, 22, 22, 22, 22, 22, 22, 22, 24, 24, 24, 24,
	  24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 27, 27, 27, 27, 27,
	  27, 28, 28, 28, 28, 28, 30, 30, 30, 30, 32, 32, 32, 33, 33, 35 },
};

/* scaling_list(): false when the default list is to be used. */
static bool rb_scaling_list(struct h264_rbsp *r, u8 *list, u32 size)
{
	s32 last = 8, next = 8, delta;
	u32 j;

	for (j = 0; j < size; j++) {
		if (next) {
			delta = rb_se(r);
			next = (last + delta + 256) % 256;
			if (!j && !next)
				return false;
		}
		list[j] = next ? next : last;
		last = list[j];
	}
	return true;
}

/*
 * Lists 0..5 (4x4) and 6, 7 (8x8 luma). fb4/fb8 are the fall-back lists:
 * the defaults under rule A (SPS), the sequence lists under rule B (PPS).
 */
static void rb_scaling_matrix(struct h264_rbsp *r, u8 sl4[6][16], u8 sl8[2][64],
			      const u8 fb4[6][16], const u8 fb8[2][64], u32 n8, u32 chroma)
{
	u32 i, n = 6 + n8;
	u8 skip[64];

	for (i = 0; i < n; i++) {
		bool present = rb_u(r, 1);

		if (i < 6) {
			if (!present)
				memcpy(sl4[i], i == 0 || i == 3 ? fb4[i] : sl4[i - 1], 16);
			else if (!rb_scaling_list(r, sl4[i], 16))
				memcpy(sl4[i], h264_def4[i / 3], 16);
		} else if (i < 8) {
			if (!present)
				memcpy(sl8[i - 6], fb8[i - 6], 64);
			else if (!rb_scaling_list(r, sl8[i - 6], 64))
				memcpy(sl8[i - 6], h264_def8[i - 6], 64);
		} else if (present) {
			/* 4:4:4 chroma 8x8: parsed and not used */
			rb_scaling_list(r, skip, 64);
		}
	}
	if (n8 < 2)
		for (i = n8; i < 2; i++)
			memcpy(sl8[i], fb8[i], 64);
}

static void h264_default_lists(u8 d4[6][16], u8 d8[2][64])
{
	u32 i;

	for (i = 0; i < 6; i++)
		memcpy(d4[i], h264_def4[i / 3], 16);
	memcpy(d8, h264_def8, sizeof(h264_def8));
}

static void rb_hrd(struct h264_rbsp *r)
{
	u32 i, cnt = rb_ue(r) + 1;

	rb_u(r, 8);
	for (i = 0; i < cnt && i < 32; i++) {
		rb_ue(r);
		rb_ue(r);
		rb_u(r, 1);
	}
	rb_u(r, 20);
}

static void rb_vui(struct h264_rbsp *r, struct h264_sps *s)
{
	bool nal_hrd, vcl_hrd;

	if (rb_u(r, 1) && rb_u(r, 8) == 255)	/* aspect_ratio_info */
		rb_u(r, 32);
	if (rb_u(r, 1))				/* overscan_info */
		rb_u(r, 1);
	if (rb_u(r, 1)) {			/* video_signal_type */
		rb_u(r, 4);
		if (rb_u(r, 1))
			rb_u(r, 24);
	}
	if (rb_u(r, 1)) {			/* chroma_loc_info */
		rb_ue(r);
		rb_ue(r);
	}
	if (rb_u(r, 1)) {			/* timing_info */
		rb_u(r, 32);
		rb_u(r, 32);
		rb_u(r, 1);
	}
	nal_hrd = rb_u(r, 1);
	if (nal_hrd)
		rb_hrd(r);
	vcl_hrd = rb_u(r, 1);
	if (vcl_hrd)
		rb_hrd(r);
	if (nal_hrd || vcl_hrd)
		rb_u(r, 1);
	rb_u(r, 1);				/* pic_struct_present */
	if (rb_u(r, 1)) {			/* bitstream_restriction */
		rb_u(r, 1);
		rb_ue(r);
		rb_ue(r);
		rb_ue(r);
		rb_ue(r);
		s->max_reorder = rb_ue(r);
		s->max_dec_buf = rb_ue(r);
	}
}

static int h264_parse_sps(struct vdec_h264_ap_inst *inst, const u8 *p, u32 n, u32 *sps_id)
{
	struct h264_rbsp r = { p, n, 0, 0 };
	struct h264_sps s = { 0 };
	u32 id, i;

	s.profile_idc = rb_u(&r, 8);
	rb_u(&r, 8);
	s.level_idc = rb_u(&r, 8);
	id = rb_ue(&r);
	if (id >= H264_MAX_SPS)
		return -EINVAL;
	s.chroma_format_idc = 1;
	h264_default_lists(s.sl4, s.sl8);
	switch (s.profile_idc) {
	case 100: case 110: case 122: case 244: case 44:
	case 83: case 86: case 118: case 128: case 138: case 139: case 134: case 135:
		s.chroma_format_idc = rb_ue(&r);
		if (s.chroma_format_idc == 3)
			rb_u(&r, 1);
		s.bit_depth_luma = rb_ue(&r);
		s.bit_depth_chroma = rb_ue(&r);
		rb_u(&r, 1);
		s.scaling_present = rb_u(&r, 1);
		if (s.scaling_present) {
			u8 d4[6][16], d8[2][64];

			h264_default_lists(d4, d8);
			rb_scaling_matrix(&r, s.sl4, s.sl8, d4, d8,
					  s.chroma_format_idc == 3 ? 6 : 2, s.chroma_format_idc);
		}
		break;
	}
	s.log2_max_frame_num = rb_ue(&r) + 4;
	s.poc_type = rb_ue(&r);
	if (s.poc_type == 0) {
		s.log2_max_poc_lsb = rb_ue(&r) + 4;
	} else if (s.poc_type == 1) {
		s.delta_pic_order_always_zero = rb_u(&r, 1);
		s.offset_for_non_ref_pic = rb_se(&r);
		s.offset_for_top_to_bottom = rb_se(&r);
		s.num_ref_frames_in_poc_cycle = rb_ue(&r);
		if (s.num_ref_frames_in_poc_cycle > 255)
			return -EINVAL;
		for (i = 0; i < s.num_ref_frames_in_poc_cycle; i++)
			s.offset_for_ref_frame[i] = rb_se(&r);
	}
	s.max_num_ref_frames = rb_ue(&r);
	s.gaps_allowed = rb_u(&r, 1);
	s.mb_w = rb_ue(&r) + 1;
	s.map_h = rb_ue(&r) + 1;
	s.frame_mbs_only = rb_u(&r, 1);
	if (!s.frame_mbs_only)
		s.mbaff = rb_u(&r, 1);
	s.direct_8x8 = rb_u(&r, 1);
	if (rb_u(&r, 1)) {
		u32 cx = s.chroma_format_idc == 1 || s.chroma_format_idc == 2 ? 2 : 1;
		u32 cy = (s.chroma_format_idc == 1 ? 2 : 1) * (2 - s.frame_mbs_only);

		for (i = 0; i < 4; i++)
			s.crop[i] = rb_ue(&r) * (i < 2 ? cx : cy);
	}
	s.max_reorder = -1;
	s.max_dec_buf = -1;
	if (rb_u(&r, 1))
		rb_vui(&r, &s);
	if (s.chroma_format_idc != 1 || s.bit_depth_luma || s.bit_depth_chroma ||
	    s.max_num_ref_frames > 16 || s.log2_max_frame_num > 16) {
		mtk_vdec_err(inst->ctx, "H.264 SPS %u: profile %u chroma %u depth %u/%u not supported",
			     id, s.profile_idc, s.chroma_format_idc, s.bit_depth_luma + 8,
			     s.bit_depth_chroma + 8);
		return -EOPNOTSUPP;
	}
	s.valid = true;
	inst->sps[id] = s;
	*sps_id = id;
	return 0;
}

static int h264_parse_pps(struct vdec_h264_ap_inst *inst, const u8 *p, u32 n)
{
	struct h264_rbsp r = { p, n, 0, 0 };
	struct h264_pps s = { 0 };
	const struct h264_sps *sps;
	u32 id;

	id = rb_ue(&r);
	if (id >= H264_MAX_PPS)
		return -EINVAL;
	s.sps_id = rb_ue(&r);
	if (s.sps_id >= H264_MAX_SPS || !inst->sps[s.sps_id].valid)
		return -EINVAL;
	sps = &inst->sps[s.sps_id];
	s.cabac = rb_u(&r, 1);
	s.bottom_field_pic_order = rb_u(&r, 1);
	if (rb_ue(&r)) {
		mtk_vdec_err(inst->ctx, "H.264 PPS %u: slice groups (FMO) not supported", id);
		return -EOPNOTSUPP;
	}
	s.num_ref_idx_def[0] = rb_ue(&r) + 1;
	s.num_ref_idx_def[1] = rb_ue(&r) + 1;
	s.weighted_pred = rb_u(&r, 1);
	s.weighted_bipred_idc = rb_u(&r, 2);
	s.pic_init_qp_minus26 = rb_se(&r);
	rb_se(&r);
	s.chroma_qp_offset = rb_se(&r);
	s.deblock_ctrl = rb_u(&r, 1);
	s.constrained_intra = rb_u(&r, 1);
	s.redundant_pic_cnt = rb_u(&r, 1);
	s.second_chroma_qp_offset = s.chroma_qp_offset;
	memcpy(s.sl4, sps->sl4, sizeof(s.sl4));
	memcpy(s.sl8, sps->sl8, sizeof(s.sl8));
	if (rb_more(&r)) {
		s.transform_8x8 = rb_u(&r, 1);
		s.scaling_present = rb_u(&r, 1);
		if (s.scaling_present) {
			u8 f4[6][16], f8[2][64];

			/* rule B falls back on the sequence lists, or the defaults (A) */
			if (sps->scaling_present) {
				memcpy(f4, sps->sl4, sizeof(f4));
				memcpy(f8, sps->sl8, sizeof(f8));
			} else {
				h264_default_lists(f4, f8);
			}
			rb_scaling_matrix(&r, s.sl4, s.sl8, f4, f8,
					  s.transform_8x8 ? (sps->chroma_format_idc == 3 ? 6 : 2) : 0,
					  sps->chroma_format_idc);
		}
		s.second_chroma_qp_offset = rb_se(&r);
	}
	s.valid = true;
	inst->pps[id] = s;
	return 0;
}

/* The AVC VLD's bit reader: +0 peeks, +4n consumes n bits, ue/se ports. */
static u32 hw_u(struct vdec_h264_ap_inst *inst, u32 n)
{
	u32 v;

	if (!n)
		return 0;
	v = R(ad, AD_PEEK) >> (32 - n);
	R(ad, n << 2);
	return v;
}

static u32 hw_ue(struct vdec_h264_ap_inst *inst)
{
	return R(ad, AD_UE);
}

static s32 hw_se(struct vdec_h264_ap_inst *inst)
{
	return R(ad, AD_SE);
}

static void h264_hw_reset(struct vdec_h264_ap_inst *inst)
{
	u32 v;

	mtk_vcodec_write_vdecsys(inst->ctx, 0x000, 1);
	if (R(ld, LD_PROC_STAT) & BIT(15))
		readl_poll_timeout_atomic(inst->ld + LD_PROC_STAT, v, v & 1, 0, 2000);
	W(ld, LD_SRST, 0x101);
	W(misc, MISC_SYS_SEL, 2);
	W(misc, 0x000, (R(misc, 0x000) & 0xff400000) | 0x00801ff0);
	W(misc, MISC_SPEC_CON, 0x1f7);
	/* the UFO path: bit 30 clear keeps the compressor powered */
	W(misc, MISC_FUNC_CON, 0x13e20180);
	W(misc, MISC_IRQ_CON, 0x60);
	W(misc, MISC_IRQ_CON, 0x20);
	W(misc, MISC_SRST, 0);
	W(misc, MISC_SYS_SEL, 2);
	W(ld, LD_SRST, 0);
	mtk_vcodec_write_vdecsys(inst->ctx, 0x018, 1);
	W(misc, MISC_DCM_CON, 1);
	W(misc, 0x004, 0x10);
	W(misc, 0x160, 0x0065ff10);
}

/* H264_HAL_InitH264BarrelShift: the staged slice NAL from its start code. */
static int h264_init_bs(struct vdec_h264_ap_inst *inst, u32 len)
{
	u32 base = inst->bs.dma_addr, end = base + len + 0x100, v;

	W(ld, 0x0c0, 0x00040000);
	W(ad, AD_CTRL, 0xae00e007);
	W(top, 0x054, R(top, 0x054) | 1);
	W(cm, 0x024, 6);
	W(ld, LD_START, base >> 6);
	W(ld, LD_END, end >> 6);
	W(top, 0x028, inst->pred.dma_addr);
	W(ad, AD_BS_RST, 1);
	W(ad, AD_BS_RST, 0);
	if (R(ld, LD_PROC_STAT) & BIT(15))
		readl_poll_timeout_atomic(inst->ld + LD_PROC_STAT, v, v & 1, 0, 2000);
	W(ld, LD_LIMIT, R(ld, LD_LIMIT) | 1);
	W(ld, LD_RPTR, base);
	W(ld, LD_RPTR, base);
	W(ld, LD_LIMIT, end);
	W(ad, AD_BS_RST, 1);
	W(ld, LD_SRST, 0x100);
	W(ld, LD_SRST, 0);
	W(ld, 0x0cc, 0);
	W(ld, LD_FETCH, 0x00100000);
	if (readl_poll_timeout_atomic(inst->ld + LD_FETCH_STAT, v, v & 1, 0, 1000))
		return -ETIMEDOUT;
	W(ld, LD_FETCH, 0x00800000);
	W(ad, AD_BS_RST, 0);
	return 0;
}

static void h264_free_bufs(struct vdec_h264_ap_inst *inst)
{
	int i;

	for (i = 0; i < H264_DPB; i++)
		if (inst->mv[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->mv[i]);
	inst->bufs_valid = false;
}

static u32 h264_frame_h(const struct h264_sps *s)
{
	return s->map_h * (2 - s->frame_mbs_only) * 16;
}

/* MT21C, each plane followed by its block-length table, after 64x64-padded planes. */
static int h264_set_geometry(struct vdec_h264_ap_inst *inst, const struct h264_sps *s)
{
	struct vdec_pic_info *pic = &inst->pic;
	u32 w = s->mb_w * 16, h = h264_frame_h(s);
	u32 y = ALIGN(w, 64) * ALIGN(h, 64);
	u32 ytab = (((y + 0xff) >> 8) + 0xbf) & ~0x3fU;
	u32 mv = s->mb_w * (h / 16) * 64 + 0x200;
	int i, ret;

	pic->pic_w = w - s->crop[0] - s->crop[1];
	pic->pic_h = h - s->crop[2] - s->crop[3];
	pic->buf_w = w;
	pic->buf_h = ALIGN(h, 32);
	pic->fb_sz[0] = y + ytab;
	pic->fb_sz[1] = y / 2 + ((((ytab >> 1) | 0xf) + 0x80) & ~0x1fU);
	pic->cap_fourcc = V4L2_PIX_FMT_MT21C;

	h264_free_bufs(inst);
	for (i = 0; i < H264_DPB; i++) {
		inst->mv[i].size = ALIGN(mv, 0x1000);
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->mv[i]);
		if (ret)
			return ret;
	}
	inst->bufs_valid = true;
	return 0;
}

/* Output and buffer return, as the stateful layer collects them. */
static void h264_push_free(struct vdec_h264_ap_inst *inst, struct vdec_fb *fb)
{
	unsigned int i, next = (inst->free_tail + 1) % ARRAY_SIZE(inst->free_q);

	if (!fb || next == inst->free_head)
		return;
	for (i = inst->free_head; i != inst->free_tail; i = (i + 1) % ARRAY_SIZE(inst->free_q))
		if (inst->free_q[i] == fb)
			return;
	fb->status |= FB_ST_FREE;
	inst->free_q[inst->free_tail] = fb;
	inst->free_tail = next;
}

static void h264_push_disp(struct vdec_h264_ap_inst *inst, struct vdec_fb *fb)
{
	unsigned int next = (inst->disp_tail + 1) % ARRAY_SIZE(inst->disp_q);

	if (next == inst->disp_head) {
		mtk_vdec_err(inst->ctx, "H.264 output queue full, dropping a picture");
		return;
	}
	fb->status |= FB_ST_DISPLAY;
	inst->disp_q[inst->disp_tail] = fb;
	inst->disp_tail = next;
}

/* A slot leaves the DPB when it is neither a reference nor waiting for output. */
static void h264_slot_check(struct vdec_h264_ap_inst *inst, int i)
{
	struct h264_pic *p = &inst->dpb[i];

	if (!p->used || p->ref || p->output || i == inst->cur)
		return;
	if (p->fb && p->fb != inst->fill)
		h264_push_free(inst, p->fb);
	if (p->fb == inst->fill)
		inst->fill = NULL;
	memset(p, 0, sizeof(*p));
}

static void h264_unref(struct vdec_h264_ap_inst *inst, int i)
{
	inst->dpb[i].ref = REF_NONE;
	h264_slot_check(inst, i);
}

/* C.4.5.3: output the waiting frame with the smallest POC. */
static bool h264_bump(struct vdec_h264_ap_inst *inst)
{
	int i, min = -1;

	for (i = 0; i < H264_DPB; i++) {
		struct h264_pic *p = &inst->dpb[i];

		if (p->used && p->output && i != inst->cur &&
		    (min < 0 || p->poc < inst->dpb[min].poc))
			min = i;
	}
	if (min < 0)
		return false;
	inst->dpb[min].output = false;
	h264_push_disp(inst, inst->dpb[min].fb);
	h264_slot_check(inst, min);
	return true;
}

static void h264_bump_all(struct vdec_h264_ap_inst *inst)
{
	while (h264_bump(inst))
		;
}

static u32 h264_dpb_size(const struct h264_sps *s)
{
	static const struct { u8 level; u32 mbs; } max_dpb[] = {
		{ 9, 396 }, { 10, 396 }, { 11, 900 }, { 12, 2376 }, { 13, 2376 },
		{ 20, 2376 }, { 21, 4752 }, { 22, 8100 }, { 30, 8100 }, { 31, 18000 },
		{ 32, 20480 }, { 40, 32768 }, { 41, 32768 }, { 42, 34816 },
		{ 50, 110400 }, { 51, 184320 }, { 52, 184320 },
	};
	u32 i, mbs = 184320, size;

	for (i = 0; i < ARRAY_SIZE(max_dpb); i++)
		if (max_dpb[i].level == s->level_idc)
			mbs = max_dpb[i].mbs;
	size = mbs / (s->mb_w * s->map_h * (2 - s->frame_mbs_only));
	size = clamp(size, 1U, 16U);
	if (s->max_dec_buf >= 0)
		size = clamp_t(u32, s->max_dec_buf, 1, 16);
	return max(size, s->max_num_ref_frames);
}

/* Frames still to be output, ahead of the one just decoded. */
static void h264_output(struct vdec_h264_ap_inst *inst)
{
	const struct h264_sps *s = inst->act_sps;
	u32 reorder = s->max_reorder >= 0 ? s->max_reorder : h264_dpb_size(s);
	u32 waiting, used;
	int i;

	for (;;) {
		waiting = 0;
		used = 0;
		for (i = 0; i < H264_DPB; i++) {
			if (!inst->dpb[i].used || i == inst->cur)
				continue;
			used++;
			waiting += inst->dpb[i].output;
		}
		if (waiting <= reorder && used < H264_DPB - 1)
			break;
		if (!h264_bump(inst))
			break;
	}
}

static int h264_free_slot(struct vdec_h264_ap_inst *inst)
{
	int i;

	for (i = 0; i < H264_DPB; i++)
		if (!inst->dpb[i].used)
			return i;
	/* full of references: lose the oldest short-term one */
	for (i = 0; i < H264_DPB; i++)
		if (!inst->dpb[i].output && inst->dpb[i].ref != REF_LONG) {
			mtk_vdec_err(inst->ctx, "H.264 DPB full, dropping frame_num %u",
				     inst->dpb[i].frame_num);
			inst->dpb[i].ref = REF_NONE;
			h264_slot_check(inst, i);
			if (!inst->dpb[i].used)
				return i;
		}
	return -ENOSPC;
}

/* 8.2.5.3: sliding window. */
static void h264_sliding_window(struct vdec_h264_ap_inst *inst)
{
	u32 nref = 0, max = max(inst->act_sps->max_num_ref_frames, 1U);
	int i, old = -1;

	for (i = 0; i < H264_DPB; i++) {
		struct h264_pic *p = &inst->dpb[i];

		if (i == inst->cur || !p->ref)
			continue;
		nref++;
		if (p->ref == REF_SHORT &&
		    (old < 0 || p->frame_num_wrap < inst->dpb[old].frame_num_wrap))
			old = i;
	}
	if (nref >= max && old >= 0)
		h264_unref(inst, old);
}

static void h264_frame_num_wrap(struct vdec_h264_ap_inst *inst, u32 frame_num)
{
	u32 max = 1U << inst->act_sps->log2_max_frame_num;
	int i;

	for (i = 0; i < H264_DPB; i++) {
		struct h264_pic *p = &inst->dpb[i];

		if (p->ref == REF_SHORT)
			p->frame_num_wrap = p->frame_num > frame_num ?
					    (s32)p->frame_num - max : p->frame_num;
	}
}

/* 8.2.5.4: memory_management_control_operation for the current frame. */
static void h264_mmco(struct vdec_h264_ap_inst *inst)
{
	struct h264_slice *sh = &inst->sh;
	struct h264_pic *cur = &inst->dpb[inst->cur];
	u32 k;
	int i;

	for (k = 0; k < sh->nmmco; k++) {
		u32 op = sh->mmco[k].op, a = sh->mmco[k].a, b = sh->mmco[k].b;
		s32 pic_num = (s32)sh->frame_num - (s32)(a + 1);

		for (i = 0; i < H264_DPB; i++) {
			struct h264_pic *p = &inst->dpb[i];

			if (i == inst->cur || !p->ref)
				continue;
			switch (op) {
			case 1:
				if (p->ref == REF_SHORT && p->frame_num_wrap == pic_num)
					h264_unref(inst, i);
				break;
			case 2:
				if (p->ref == REF_LONG && p->lt_idx == a)
					h264_unref(inst, i);
				break;
			case 3:
				if (p->ref == REF_LONG && p->lt_idx == b)
					h264_unref(inst, i);
				break;
			case 4:
				if (p->ref == REF_LONG && (int)p->lt_idx >= (int)a)
					h264_unref(inst, i);
				break;
			case 5:
				h264_unref(inst, i);
				break;
			case 6:
				if (p->ref == REF_LONG && p->lt_idx == a)
					h264_unref(inst, i);
				break;
			}
		}
		if (op == 3) {
			for (i = 0; i < H264_DPB; i++)
				if (i != inst->cur && inst->dpb[i].ref == REF_SHORT &&
				    inst->dpb[i].frame_num_wrap == pic_num) {
					inst->dpb[i].ref = REF_LONG;
					inst->dpb[i].lt_idx = b;
				}
		} else if (op == 4) {
			inst->max_lt_idx = (int)a - 1;
		} else if (op == 5) {
			inst->max_lt_idx = -1;
		} else if (op == 6) {
			cur->ref = REF_LONG;
			cur->lt_idx = a;
		}
	}
}

/* 8.2.5.2: frames for the frame_num values a gap skipped. */
static void h264_fill_gap(struct vdec_h264_ap_inst *inst)
{
	struct h264_slice *sh = &inst->sh;
	u32 max = 1U << inst->act_sps->log2_max_frame_num;
	u32 fn = (inst->prev_ref_frame_num + 1) % max;
	int i, n = 0;

	if (sh->idr || sh->frame_num == inst->prev_ref_frame_num ||
	    sh->frame_num == fn || !inst->act_sps->gaps_allowed)
		return;
	for (; fn != sh->frame_num && n < 16; fn = (fn + 1) % max, n++) {
		h264_frame_num_wrap(inst, fn);
		h264_sliding_window(inst);
		i = h264_free_slot(inst);
		if (i < 0)
			return;
		inst->dpb[i] = (struct h264_pic){ .used = true, .non_existing = true,
						 .frame_num = fn, .ref = REF_SHORT };
		inst->prev_ref_frame_num = fn;
	}
}

/* 8.2.1: TopFieldOrderCnt and BottomFieldOrderCnt of a frame. */
static void h264_poc(struct vdec_h264_ap_inst *inst, s32 *top, s32 *bot)
{
	const struct h264_sps *s = inst->act_sps;
	struct h264_slice *sh = &inst->sh;
	u32 max_fn = 1U << s->log2_max_frame_num;
	s32 off, abs, exp = 0;
	u32 i;

	if (s->poc_type == 0) {
		s32 max = 1 << s->log2_max_poc_lsb, msb, plsb, pmsb;

		if (sh->idr) {
			pmsb = 0;
			plsb = 0;
		} else if (inst->prev_mmco5) {
			pmsb = 0;
			plsb = inst->prev_top_after_mmco5;
		} else {
			pmsb = inst->prev_poc_msb;
			plsb = inst->prev_poc_lsb;
		}
		if ((s32)sh->poc_lsb < plsb && plsb - (s32)sh->poc_lsb >= max / 2)
			msb = pmsb + max;
		else if ((s32)sh->poc_lsb > plsb && (s32)sh->poc_lsb - plsb > max / 2)
			msb = pmsb - max;
		else
			msb = pmsb;
		*top = msb + sh->poc_lsb;
		*bot = *top + sh->delta_poc_bottom;
		if (sh->nal_ref_idc) {
			inst->prev_poc_msb = msb;
			inst->prev_poc_lsb = sh->poc_lsb;
		}
		return;
	}

	if (sh->idr)
		off = 0;
	else if (inst->prev_mmco5)
		off = sh->frame_num < inst->prev_frame_num ? max_fn : 0;
	else
		off = inst->prev_frame_num_offset +
		      (inst->prev_frame_num > sh->frame_num ? max_fn : 0);
	inst->frame_num_offset = off;

	if (s->poc_type == 2) {
		s32 t = sh->idr ? 0 : 2 * (off + (s32)sh->frame_num) - !sh->nal_ref_idc;

		*top = t;
		*bot = t;
		return;
	}

	/* type 1 */
	abs = s->num_ref_frames_in_poc_cycle ? off + sh->frame_num : 0;
	if (!sh->nal_ref_idc && abs > 0)
		abs--;
	if (abs > 0) {
		s32 delta = 0, cycle = (abs - 1) / s->num_ref_frames_in_poc_cycle;
		u32 in_cycle = (abs - 1) % s->num_ref_frames_in_poc_cycle;

		for (i = 0; i < s->num_ref_frames_in_poc_cycle; i++)
			delta += s->offset_for_ref_frame[i];
		exp = cycle * delta;
		for (i = 0; i <= in_cycle; i++)
			exp += s->offset_for_ref_frame[i];
	}
	if (!sh->nal_ref_idc)
		exp += s->offset_for_non_ref_pic;
	*top = exp + sh->delta_poc[0];
	*bot = *top + s->offset_for_top_to_bottom + sh->delta_poc[1];
}

static int h264_cmp_desc_pn(const void *a, const void *b, const void *priv)
{
	const struct h264_pic *d = priv;

	return d[*(int *)b].frame_num_wrap - d[*(int *)a].frame_num_wrap;
}

static int h264_cmp_lt(const void *a, const void *b, const void *priv)
{
	const struct h264_pic *d = priv;

	return (int)d[*(int *)a].lt_idx - (int)d[*(int *)b].lt_idx;
}

static int h264_cmp_poc_desc(const void *a, const void *b, const void *priv)
{
	const struct h264_pic *d = priv;

	return d[*(int *)b].poc - d[*(int *)a].poc;
}

static int h264_cmp_poc_asc(const void *a, const void *b, const void *priv)
{
	const struct h264_pic *d = priv;

	return d[*(int *)a].poc - d[*(int *)b].poc;
}

static void h264_sort(struct vdec_h264_ap_inst *inst, int *v, u32 n,
		      int (*cmp)(const void *, const void *, const void *))
{
	u32 i, j;

	/* insertion sort, stable */
	for (i = 1; i < n; i++)
		for (j = i; j > 0 && cmp(&v[j - 1], &v[j], inst->dpb) > 0; j--)
			swap(v[j - 1], v[j]);
}

/* 8.2.4.2.1 and 8.2.4.2.3: the initial lists, for frames. */
static void h264_init_lists(struct vdec_h264_ap_inst *inst)
{
	struct h264_pic *d = inst->dpb;
	s32 cur = d[inst->cur].poc;
	int st[H264_DPB], lt[H264_DPB], lo[H264_DPB], hi[H264_DPB];
	u32 nst = 0, nlt = 0, nlo = 0, nhi = 0, i, n;

	for (i = 0; i < H264_DPB; i++) {
		if (i == inst->cur || !d[i].ref)
			continue;
		if (d[i].ref == REF_LONG)
			lt[nlt++] = i;
		else
			st[nst++] = i;
	}
	h264_sort(inst, lt, nlt, h264_cmp_lt);

	if (inst->sh.type != H264_B) {
		h264_sort(inst, st, nst, h264_cmp_desc_pn);
		n = 0;
		for (i = 0; i < nst; i++)
			inst->list[0][n++] = st[i];
		for (i = 0; i < nlt; i++)
			inst->list[0][n++] = lt[i];
		inst->nlist[0] = n;
		inst->nlist[1] = 0;
	}

	/* the B lists are programmed for every picture */
	for (i = 0; i < nst; i++) {
		if (d[st[i]].poc < cur)
			lo[nlo++] = st[i];
		else
			hi[nhi++] = st[i];
	}
	h264_sort(inst, lo, nlo, h264_cmp_poc_desc);
	h264_sort(inst, hi, nhi, h264_cmp_poc_asc);
	if (inst->sh.type == H264_B) {
		n = 0;
		for (i = 0; i < nlo; i++)
			inst->list[0][n++] = lo[i];
		for (i = 0; i < nhi; i++)
			inst->list[0][n++] = hi[i];
		for (i = 0; i < nlt; i++)
			inst->list[0][n++] = lt[i];
		inst->nlist[0] = n;
		n = 0;
		for (i = 0; i < nhi; i++)
			inst->list[1][n++] = hi[i];
		for (i = 0; i < nlo; i++)
			inst->list[1][n++] = lo[i];
		for (i = 0; i < nlt; i++)
			inst->list[1][n++] = lt[i];
		inst->nlist[1] = n;
		if (n > 1 && !memcmp(inst->list[0], inst->list[1], n * sizeof(int)))
			swap(inst->list[1][0], inst->list[1][1]);
	}
	/* a P picture's B lists: sorted by POC all the same */
	if (inst->sh.type != H264_B) {
		inst->nlist[1] = 0;
		n = 0;
		for (i = 0; i < nlo; i++)
			inst->list[1][n++] = lo[i];
		for (i = 0; i < nhi; i++)
			inst->list[1][n++] = hi[i];
		for (i = 0; i < nlt; i++)
			inst->list[1][n++] = lt[i];
	}
}

static u32 h264_y(struct vdec_h264_ap_inst *inst, int i)
{
	struct h264_pic *p = &inst->dpb[i];
	struct vdec_fb *fb = p->fb ? p->fb : inst->fill ? inst->fill : inst->dpb[inst->cur].fb;

	return fb->base_y.dma_addr;
}

static u32 h264_c(struct vdec_h264_ap_inst *inst, int i)
{
	struct h264_pic *p = &inst->dpb[i];
	struct vdec_fb *fb = p->fb ? p->fb : inst->fill ? inst->fill : inst->dpb[inst->cur].fb;

	return fb->base_c.dma_addr;
}

/* The AVCMV word of a reference: index, parity, long-term and (for B) POC. */
static u32 h264_mv_word(struct vdec_h264_ap_inst *inst, int i, bool bottom, bool poc)
{
	struct h264_pic *p = &inst->dpb[i];
	u32 v = (u32)i << 23 | (p->ref == REF_LONG) << 20 | p->mbaff << 18;

	if (p->top <= p->bot)
		v |= BIT(21);
	if (bottom)
		v |= BIT(22);
	if (poc)
		v |= (bottom ? p->bot : p->top) & 0x3ffff;
	return v;
}

static u32 h264_picnum(struct vdec_h264_ap_inst *inst, int i)
{
	struct h264_pic *p = &inst->dpb[i];

	if (p->ref == REF_LONG)
		return (p->lt_idx & 0x7ffff) | BIT(19);
	return p->frame_num_wrap & 0x7ffff;
}

/* InitPRefList, SetPRefPicListReg(_Extra), InitBRefList, SetBRefPicListReg(_Extra). */
static void h264_set_lists(struct vdec_h264_ap_inst *inst)
{
	static const u32 y_reg[3] = { CM_P_Y, CM_B0_Y, CM_B1_Y };
	static const u32 pn_reg[3] = { AD_P_PICNUM, AD_B0_PICNUM, AD_B1_PICNUM };
	static const u32 av_reg[3] = { AV_P, AV_B0, AV_B1 };
	struct vdec_fb *cur = inst->dpb[inst->cur].fb;
	struct vdec_fb *fill = inst->fill ? inst->fill : cur;
	u32 mv_cur = inst->mv[inst->cur].dma_addr >> 4, k = inst->act_sps->direct_8x8 ? 2 : 4;
	u32 ufo[3] = { 0 }, v, i, l;
	const int *lists[3];
	u32 n[3];

	W(cm, 0xa60, 0x10);
	W(cm, 0xb48, 1);
	W(cm, 0x564, 0);
	W(ad, AD_LIST_RST, 1);
	readl_poll_timeout_atomic(inst->ad + AD_LIST_RST, v, !(v & 1), 0, 1000);
	W(ad, AD_MAX_PIC_NUM, 1U << inst->act_sps->log2_max_frame_num);
	W(ad, AD_CUR_PIC_NUM, inst->sh.frame_num);
	W(cm, 0x568, 0);
	W(cm, 0x56c, 0);

	/* P, B0, B1: P is list 0 except for a B picture, where it is unused */
	lists[0] = inst->list[0];
	n[0] = inst->sh.type == H264_B ? 0 : inst->nlist[0];
	if (inst->sh.type == H264_B) {
		lists[1] = inst->list[0];
		n[1] = inst->nlist[0];
		lists[2] = inst->list[1];
		n[2] = inst->nlist[1];
	} else {
		/* POC order for both, as the vendor programs a P picture's B lists */
		lists[1] = inst->list[1];
		lists[2] = inst->list[1];
		n[1] = n[2] = 0;
		for (i = 0; i < H264_DPB; i++)
			if (i != inst->cur && inst->dpb[i].ref)
				n[1]++;
		n[2] = n[1];
	}
	if (inst->sh.type != H264_B)
		n[0] = inst->nlist[0];

	for (l = 0; l < 3; l++) {
		for (i = 0; i < H264_MAX_LIST; i++) {
			W(cm, y_reg[l] + 4 * i, fill->base_y.dma_addr);
			W(cm, y_reg[l] + CM_REF_C_OFF + 4 * i, fill->base_c.dma_addr);
			W(ad, pn_reg[l] + 4 * i, H264_NO_REF);
		}
		for (i = 0; i < 32; i++)
			W(av, av_reg[l] + 4 * i, 0);
	}
	for (i = 0; i < 32; i++)
		W(av, AV_COL + 4 * i, mv_cur);

	for (l = 0; l < 3; l++)
		for (i = 0; i < n[l] && i < 16; i++) {
			int s = lists[l][i];

			W(cm, y_reg[l] + 4 * i, h264_y(inst, s));
			W(cm, y_reg[l] + CM_REF_C_OFF + 4 * i, h264_c(inst, s));
			W(ad, pn_reg[l] + 4 * i, h264_picnum(inst, s));
			W(av, av_reg[l] + 8 * i, h264_mv_word(inst, s, false, l > 0));
			W(av, av_reg[l] + 8 * i + 4, h264_mv_word(inst, s, true, l > 0));
			if (l == 2) {
				W(av, AV_COL + 8 * i, inst->mv[s].dma_addr >> 4);
				W(av, AV_COL + 8 * i + 4, (inst->mv[s].dma_addr >> 4) + k);
			}
			ufo[l] |= BIT(i);
		}
	W(cm, 0xb38, ufo[0]);
	W(cm, 0xb3c, ufo[1]);
	W(cm, 0xb40, ufo[2]);
	W(cm, 0xa60, 0x11);
	if (k == 2)
		W(av, AV_DIRECT, R(av, AV_DIRECT) | 0x20);
	if (h264_ap_trace) {
		char buf[3][64];

		for (l = 0; l < 3; l++) {
			int o = 0;

			buf[l][0] = 0;
			for (i = 0; i < n[l] && i < 6; i++)
				o += scnprintf(buf[l] + o, sizeof(buf[l]) - o, " %d/%d",
					       lists[l][i], inst->dpb[lists[l][i]].poc);
		}
		pr_info("XDH264D lists P:%s B0:%s B1:%s\n", buf[0], buf[1], buf[2]);
	}
}

/* H264_HAL_WriteScalingList, for lists 0..5 (4x4) and 6, 7 (8x8). */
static void h264_set_scaling(struct vdec_h264_ap_inst *inst)
{
	const struct h264_pps *pps = inst->act_pps;
	u32 i, k, n, base;
	const u8 *l;

	for (i = 0; i < 8; i++) {
		l = i < 6 ? pps->sl4[i] : pps->sl8[i - 6];
		n = i < 6 ? 4 : 16;
		base = i < 6 ? i * 16 : i == 6 ? 0x60 : 0xa0;
		for (k = 0; k < n; k++) {
			W(ld, 0x260, 0x200 + base + 4 * k);
			W(ld, 0x264, l[4 * k] << 24 | l[4 * k + 1] << 16 | l[4 * k + 2] << 8 |
				     l[4 * k + 3]);
			W(ld, 0x260, 0x100 + base + 4 * k);
		}
	}
}

/* SetSPSAVLD, SetPPSAVLD, SetSHDRAVLD1. */
static void h264_set_headers(struct vdec_h264_ap_inst *inst)
{
	const struct h264_sps *s = inst->act_sps;
	const struct h264_pps *p = inst->act_pps;
	struct h264_slice *sh = &inst->sh;
	bool scaling = s->scaling_present || p->scaling_present;

	W(ad, AD_SPS, s->chroma_format_idc | (s->log2_max_frame_num - 4) << 2 |
	  s->poc_type << 6 | (s->poc_type ? 0 : s->log2_max_poc_lsb - 4) << 8 |
	  s->delta_pic_order_always_zero << 12 | (s->max_num_ref_frames & 0x1f) << 13 |
	  s->frame_mbs_only << 18 | s->mbaff << 19 | s->direct_8x8 << 20 | BIT(21));
	W(top, 0x068, (s->mb_w - 1) | (s->map_h - 1) << 16);
	W(top, 0x100, 0);
	W(ad, AD_PPS0, p->cabac | p->bottom_field_pic_order << 1 | p->weighted_pred << 2 |
	  p->weighted_bipred_idc << 3 | (p->pic_init_qp_minus26 & 0x3f) << 5 |
	  (p->chroma_qp_offset & 0x1f) << 11 | p->deblock_ctrl << 16 |
	  p->constrained_intra << 17 | p->transform_8x8 << 18 |
	  (p->second_chroma_qp_offset & 0x1f) << 19);
	W(ad, AD_PPS1, (p->num_ref_idx_def[0] - 1) | (p->num_ref_idx_def[1] - 1) << 5 |
	  (scaling ? 0xff << 10 : 0) | scaling << 18);
	W(ad, AD_SHDR0, (R(ad, AD_SHDR0) & 0xfffe0000) | (sh->first_mb & 0x1fff));
	W(ad, AD_SHDR1, (R(ad, AD_SHDR1) & 0x1fff) | sh->slice_type << 13 |
	  sh->direct_spatial << 19 | ((sh->num_ref_idx[0] - 1) & 0x1f) << 20 |
	  ((sh->num_ref_idx[1] - 1) & 0x1f) << 25);
}

/* The slice header up to num_ref_idx_active, through the AVC VLD. */
static int h264_parse_slice_head(struct vdec_h264_ap_inst *inst)
{
	struct h264_slice *sh = &inst->sh;
	const struct h264_sps *s;
	const struct h264_pps *p;

	sh->first_mb = hw_ue(inst);
	sh->slice_type = hw_ue(inst);
	if (sh->slice_type > 9)
		return -EINVAL;
	sh->type = sh->slice_type % 5;
	if (sh->type == H264_SP || sh->type == H264_SI)
		return -EOPNOTSUPP;
	sh->pps_id = hw_ue(inst);
	if (sh->pps_id >= H264_MAX_PPS || !inst->pps[sh->pps_id].valid)
		return -EINVAL;
	p = &inst->pps[sh->pps_id];
	s = &inst->sps[p->sps_id];
	if (!s->valid)
		return -EINVAL;
	inst->act_pps = p;
	inst->act_sps = s;
	sh->frame_num = hw_u(inst, s->log2_max_frame_num);
	if (!s->frame_mbs_only && hw_u(inst, 1)) {
		mtk_vdec_err(inst->ctx, "H.264 field pictures are not supported");
		return -EOPNOTSUPP;
	}
	if (sh->idr)
		sh->idr_pic_id = hw_ue(inst);
	sh->delta_poc_bottom = 0;
	sh->delta_poc[0] = sh->delta_poc[1] = 0;
	if (s->poc_type == 0) {
		sh->poc_lsb = hw_u(inst, s->log2_max_poc_lsb);
		if (p->bottom_field_pic_order)
			sh->delta_poc_bottom = hw_se(inst);
	} else if (s->poc_type == 1 && !s->delta_pic_order_always_zero) {
		sh->delta_poc[0] = hw_se(inst);
		if (p->bottom_field_pic_order)
			sh->delta_poc[1] = hw_se(inst);
	}
	if (p->redundant_pic_cnt && hw_ue(inst))
		return -EAGAIN;		/* a redundant slice: the primary one is enough */
	sh->direct_spatial = sh->type == H264_B ? hw_u(inst, 1) : 0;
	sh->num_ref_idx[0] = p->num_ref_idx_def[0];
	sh->num_ref_idx[1] = sh->type == H264_B ? p->num_ref_idx_def[1] : 1;
	if (sh->type == H264_P || sh->type == H264_B) {
		if (hw_u(inst, 1)) {
			sh->num_ref_idx[0] = hw_ue(inst) + 1;
			if (sh->type == H264_B)
				sh->num_ref_idx[1] = hw_ue(inst) + 1;
		}
	}
	if (sh->type == H264_I)
		sh->num_ref_idx[0] = sh->num_ref_idx[1] = 1;
	if (sh->num_ref_idx[0] > 32 || sh->num_ref_idx[1] > 32)
		return -EINVAL;
	return 0;
}

/* After the lists: the hardware's own parse, then the rest of the header. */
static int h264_parse_slice_tail(struct vdec_h264_ap_inst *inst, bool first)
{
	struct h264_slice *sh = &inst->sh;
	const struct h264_pps *p = inst->act_pps;
	u32 v, i;

	if (sh->type == H264_P || sh->type == H264_B) {
		W(ad, AD_REORDER, 1);
		if (readl_poll_timeout_atomic(inst->ad + AD_REORDER, v, v, 0, 1500))
			return -ETIMEDOUT;
	}
	if ((p->weighted_pred && sh->type == H264_P) ||
	    (p->weighted_bipred_idc == 1 && sh->type == H264_B)) {
		W(misc, 0x0f0, R(misc, 0x0f0) | 1);
		W(ad, AD_PRED_WEIGHT, 1);
		if (readl_poll_timeout_atomic(inst->ad + AD_PRED_WEIGHT, v, v, 0, 1500))
			return -ETIMEDOUT;
	}
	if (sh->nal_ref_idc) {
		if (sh->idr) {
			bool nop = hw_u(inst, 1), lt = hw_u(inst, 1);

			if (first) {
				sh->no_output_of_prior_pics = nop;
				sh->long_term_reference = lt;
			}
		} else {
			bool adaptive = hw_u(inst, 1);
			u32 n = 0;

			while (adaptive && n < ARRAY_SIZE(sh->mmco)) {
				u32 op = hw_ue(inst), a = 0, b = 0;

				if (!op)
					break;
				if (op == 1 || op == 3)
					a = hw_ue(inst);
				if (op == 2)
					a = hw_ue(inst);
				if (op == 3 || op == 6)
					b = hw_ue(inst);
				if (op == 4)
					a = hw_ue(inst);
				if (op == 6)
					a = b;
				if (op > 6)
					return -EINVAL;
				if (first) {
					sh->mmco[n].op = op;
					sh->mmco[n].a = a;
					sh->mmco[n].b = b;
				}
				n++;
			}
			if (first) {
				sh->adaptive = adaptive;
				sh->nmmco = n;
				sh->mmco5 = false;
				for (i = 0; i < n; i++)
					sh->mmco5 |= sh->mmco[i].op == 5;
			}
		}
	}
	sh->cabac_init_idc = p->cabac && sh->type != H264_I ? hw_ue(inst) : 0;
	sh->qp_delta = hw_se(inst);
	sh->disable_deblock = 0;
	sh->alpha = sh->beta = 0;
	if (p->deblock_ctrl) {
		sh->disable_deblock = hw_ue(inst);
		if (sh->disable_deblock != 1) {
			sh->alpha = hw_se(inst);
			sh->beta = hw_se(inst);
		}
	}
	return 0;
}

/* H264_HAL_DecStart with the firmware's output program. */
static void h264_dec_start(struct vdec_h264_ap_inst *inst)
{
	const struct h264_sps *s = inst->act_sps;
	struct h264_slice *sh = &inst->sh;
	struct vdec_fb *fb = inst->dpb[inst->cur].fb;
	u32 y = fb->base_y.dma_addr, c = fb->base_c.dma_addr;
	u32 w = s->mb_w * 16, h = h264_frame_h(s), mbw = s->mb_w, mbh = h / 16;
	u32 ylen = ALIGN(w, 64) * ALIGN(h, 64), v, i;
	u32 mv_lo = U32_MAX, mv_hi = 0;

	W(misc, 0x004, 3);
	W(cm, 0x090, 4);
	W(top, 0x058, 0xffffffff);
	W(cm, 0x208, w);
	W(cm, 0x20c, h);
	W(misc, 0x004, 0x10);
	W(top, 0x070, w | h << 16);
	W(ad, AD_ERR_MASK, 0xbfdfb0f7);
	W(cm, 0x220, 1);
	/* compressed MT21C: each plane's length table after 64x64-padded planes */
	W(cm, 0xaf0, (mbw - 1) << 16 | (DIV_ROUND_UP(inst->pic.pic_h, 16) - 1));
	W(cm, 0xa60, R(cm, 0xa60) | 1);
	W(cm, 0xae8, y + ylen);
	W(cm, 0xaec, c + ylen / 2);
	W(cm, 0xce4, ylen);
	W(cm, 0xce8, ylen / 2);
	W(cm, 0xb5c, 1);
	W(cm, 0x224, y >> 9);
	W(cm, 0x228, c >> 8);
	W(cm, 0x250, 1);
	W(cm, 0x238, 3);
	W(cm, 0x260, mbw - 1);
	W(cm, 0x264, mbh - 1);
	W(cm, 0x22c, mbw);
	W(cm, 0x850, max(y + inst->pic.fb_sz[0], c + inst->pic.fb_sz[1]) >> 4);
	W(cm, 0x854, min(y, c) >> 4);
	W(cm, 0x858, 1);
	W(cm, 0x5e4, 0x20000);
	W(cm, 0x560, y);
	W(cm, 0x578, 1);
	W(cm, 0x980, mbw);
	W(ad, 0x2c8, 0xf9040039);
	W(av, AV_MV_OUT, inst->mv[inst->cur].dma_addr >> 4);
	W(ad, AD_SHDR2, (sh->qp_delta & 0x7f) | (sh->disable_deblock & 3) << 7 |
	  (sh->alpha & 0xf) << 9 | (sh->beta & 0xf) << 13 | (sh->nal_ref_idc & 3) << 17 |
	  sh->idr << 19 | (sh->cabac_init_idc & 3) << 20);
	if (inst->act_pps->cabac) {
		W(ad, AD_CABAC_INIT, 1);
		readl_poll_timeout_atomic(inst->ad + AD_BUSY, v, !(v & BIT(25)), 0, 2000);
	}
	W(cm, 0x5e4, R(cm, 0x5e4) | 0x1000);
	W(cm, 0x920, R(cm, 0x920) | 0x01000000);
	W(cm, 0x768, (R(cm, 0x768) & ~7U) | 4);
	W(misc, 0x0f0, R(misc, 0x0f0) | 1);
	W(top, 0x06c, mbw * mbh);
	W(top, 0x050, 0xffffffff);
	W(cm, 0xa20, 0);
	W(cm, 0xa24, 0);
	W(ad, 0x2d0, 0x101);
	W(ad, 0x2d4, 0xc210);
	R(ad, AD_PEEK);
	W(misc, 0x028, R(misc, 0x028) | 1);
	W(misc, 0x03c, min(y, c));
	W(misc, 0x040, max(y + inst->pic.fb_sz[0], c + inst->pic.fb_sz[1]));
	for (i = 0; i < H264_DPB; i++) {
		mv_lo = min_t(u32, mv_lo, inst->mv[i].dma_addr);
		mv_hi = max_t(u32, mv_hi, inst->mv[i].dma_addr + inst->mv[i].size);
	}
	W(misc, 0x054, mv_lo);
	W(misc, 0x058, mv_hi);
	W(ad, AD_CTRL, 0xae80e007);
	W(ad, AD_START, 1);
}

/* WaitISR's tail, then the vendor's verdict and the macroblock counter. */
static bool h264_wait(struct vdec_h264_ap_inst *inst)
{
	u32 err, x, y, mbh = h264_frame_h(inst->act_sps) / 16;
	bool irq;

	irq = !mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
					    WAIT_INTR_TIMEOUT_MS, 0);
	W(misc, MISC_SPEC_CON, 0xf7);
	W(misc, MISC_FUNC_CON, 0x13a20100);
	mtk_vcodec_write_vdecsys(inst->ctx, 0x000, 1);
	err = R(ad, AD_ERR_MASK) & R(ad, AD_ERR);
	x = R(cm, 0x028);
	y = R(cm, 0x02c);
	if (!irq || (err && !(err == 8 && (R(ad, AD_COMPLETE) & BIT(31)))))
		mtk_vdec_err(inst->ctx, "H.264 picture %u slice at mb %u: %s err 0x%x at %u,%u",
			     inst->frm_cnt, inst->sh.first_mb, irq ? "decoded" : "no interrupt",
			     err, x, y);
	return x >= inst->act_sps->mb_w - 1 && y >= mbh - 1;
}

/* The picture is done: mark it (8.2.5) and queue it for output. */
static void h264_finish(struct vdec_h264_ap_inst *inst)
{
	struct h264_slice *sh = &inst->sh;
	struct h264_pic *cur = &inst->dpb[inst->cur];
	int i;

	if (!inst->active)
		return;
	inst->active = false;
	if (sh->nal_ref_idc) {
		if (sh->idr) {
			inst->max_lt_idx = sh->long_term_reference ? 0 : -1;
			cur->ref = sh->long_term_reference ? REF_LONG : REF_SHORT;
			cur->lt_idx = 0;
		} else {
			cur->ref = REF_SHORT;
			if (sh->adaptive)
				h264_mmco(inst);
			else
				h264_sliding_window(inst);
		}
		inst->prev_ref_frame_num = sh->frame_num;
	}
	if (sh->mmco5) {
		s32 t = min(cur->top, cur->bot);

		/* 8.2.1: after MMCO 5 the picture counts from 0 */
		cur->top -= t;
		cur->bot -= t;
		cur->poc = 0;
		inst->prev_top_after_mmco5 = cur->top;
		inst->prev_ref_frame_num = 0;
		cur->frame_num = 0;
	}
	inst->prev_mmco5 = sh->mmco5;
	inst->prev_frame_num = sh->mmco5 ? 0 : sh->frame_num;
	inst->prev_frame_num_offset = sh->mmco5 ? 0 : inst->frame_num_offset;
	cur->output = true;
	inst->fill = cur->fb;
	i = inst->cur;
	inst->cur = -1;
	h264_output(inst);
	h264_slot_check(inst, i);
	inst->frm_cnt++;
}

/* The first slice of a picture: the frame store, POC, marking state, lists. */
static int h264_start_picture(struct vdec_h264_ap_inst *inst, struct vdec_fb *fb)
{
	struct h264_slice *sh = &inst->sh;
	struct h264_pic *cur;
	s32 top, bot;
	int i;

	if (sh->idr) {
		/* IDR: what came before is output first, or dropped */
		if (sh->no_output_of_prior_pics)
			for (i = 0; i < H264_DPB; i++)
				inst->dpb[i].output = false;
		else
			h264_bump_all(inst);
		for (i = 0; i < H264_DPB; i++)
			h264_unref(inst, i);
		inst->prev_ref_frame_num = 0;
	} else {
		h264_fill_gap(inst);
	}
	if (inst->prev_mmco5 && !sh->idr)
		h264_bump_all(inst);

	i = h264_free_slot(inst);
	if (i < 0)
		return i;
	inst->cur = i;
	cur = &inst->dpb[i];
	memset(cur, 0, sizeof(*cur));
	cur->used = true;
	cur->fb = fb;
	cur->frame_num = sh->frame_num;
	cur->mbaff = inst->act_sps->mbaff;
	h264_poc(inst, &top, &bot);
	cur->top = top;
	cur->bot = bot;
	cur->poc = min(top, bot);
	inst->active = true;
	return 0;
}

static int h264_peek(struct vdec_h264_ap_inst *inst, const u8 *nal, u32 n, struct h264_peek *pk)
{
	struct h264_rbsp r = { nal + 1, n - 1, 0, 0 };
	const struct h264_sps *s;
	const struct h264_pps *p;

	memset(pk, 0, sizeof(*pk));
	pk->nal_ref_idc = (nal[0] >> 5) & 3;
	pk->idr = (nal[0] & 0x1f) == 5;
	pk->first_mb = rb_ue(&r);
	pk->type = rb_ue(&r) % 5;
	pk->pps_id = rb_ue(&r);
	if (pk->pps_id >= H264_MAX_PPS || !inst->pps[pk->pps_id].valid)
		return -EINVAL;
	p = &inst->pps[pk->pps_id];
	s = &inst->sps[p->sps_id];
	if (!s->valid)
		return -EINVAL;
	pk->frame_num = rb_u(&r, s->log2_max_frame_num);
	if (!s->frame_mbs_only && rb_u(&r, 1))
		return -EOPNOTSUPP;
	if (pk->idr)
		pk->idr_pic_id = rb_ue(&r);
	if (s->poc_type == 0) {
		pk->poc_lsb = rb_u(&r, s->log2_max_poc_lsb);
		if (p->bottom_field_pic_order)
			pk->delta[0] = rb_se(&r);
	} else if (s->poc_type == 1 && !s->delta_pic_order_always_zero) {
		pk->delta[1] = rb_se(&r);
		if (p->bottom_field_pic_order)
			pk->delta[2] = rb_se(&r);
	}
	return 0;
}

static bool h264_new_picture(const struct h264_peek *a, const struct h264_peek *b)
{
	return !b->first_mb || a->frame_num != b->frame_num || a->pps_id != b->pps_id ||
	       !a->nal_ref_idc != !b->nal_ref_idc || a->idr != b->idr ||
	       (a->idr && a->idr_pic_id != b->idr_pic_id) || a->poc_lsb != b->poc_lsb ||
	       memcmp(a->delta, b->delta, sizeof(a->delta));
}

/* Append a slice to the picture being gathered: start code, then the NAL. */
static int h264_gather(struct vdec_h264_ap_inst *inst, const u8 *nal, u32 n)
{
	size_t need = inst->au_len + 3 + n + 4 + H264_BS_SLACK;

	if (need > inst->bs.size) {
		struct mtk_vcodec_mem old = inst->bs;
		int ret;

		inst->bs.va = NULL;
		inst->bs.size = max_t(size_t, ALIGN(need * 2, 4096), H264_BS_MIN);
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->bs);
		if (ret) {
			inst->bs = old;
			return ret;
		}
		if (old.va) {
			memcpy(inst->bs.va, old.va, inst->au_len);
			mtk_vcodec_mem_free(inst->ctx, &old);
		}
	}
	memcpy(inst->bs.va + inst->au_len, "\0\0\1", 3);
	memcpy(inst->bs.va + inst->au_len + 3, nal, n);
	inst->au_len += 3 + n;
	inst->au_slices++;
	return 0;
}

/*
 * One hardware run for the whole picture, as the vendor decodes: the CPU
 * reads the first slice header, the AVC VLD the ones after it. An access
 * unit delimiter after the last slice ends the picture.
 */
static int h264_decode_au(struct vdec_h264_ap_inst *inst)
{
	struct h264_slice *sh = &inst->sh;
	struct vdec_fb *fb = inst->au_fb;
	u32 len = inst->au_len, hdr;
	bool done;
	int ret, tries;

	if (!inst->au_slices)
		return 0;
	inst->au_fb = NULL;
	inst->au_slices = 0;
	inst->au_len = 0;
	memcpy(inst->bs.va + len, "\0\0\1\x09", 4);
	memset(inst->bs.va + len + 4, 0, H264_BS_SLACK);

	for (tries = 0; tries < 5; tries++) {
		h264_hw_reset(inst);
		ret = h264_init_bs(inst, len + 4);
		if (!ret)
			break;
	}
	if (ret)
		goto drop;
	hdr = hw_u(inst, 32);
	if ((hdr & ~0xffU) != 0x100) {
		mtk_vdec_err(inst->ctx, "H.264: reader at %08x, not a start code", hdr);
		ret = -EINVAL;
		goto drop;
	}
	sh->nal_ref_idc = (hdr >> 5) & 3;
	sh->idr = (hdr & 0x1f) == 5;
	ret = h264_parse_slice_head(inst);
	if (ret) {
		mtk_vdec_err(inst->ctx, "H.264 slice header: %d (mb %u type %u pps %u)", ret,
			     sh->first_mb, sh->slice_type, sh->pps_id);
		goto drop;
	}
	if (!inst->have_start && sh->type != H264_I) {
		ret = 0;	/* wait for an intra picture */
		goto drop;
	}
	inst->have_start = true;
	sh->nmmco = 0;
	sh->adaptive = false;
	sh->mmco5 = false;
	sh->no_output_of_prior_pics = false;
	sh->long_term_reference = false;
	ret = h264_start_picture(inst, fb);
	if (ret)
		goto drop;
	h264_frame_num_wrap(inst, sh->frame_num);
	h264_init_lists(inst);
	h264_set_lists(inst);
	W(av, AV_POC, inst->dpb[inst->cur].poc & 0x3ffff);
	W(av, AV_POC + 4, inst->dpb[inst->cur].top & 0x3ffff);
	W(av, AV_POC + 8, inst->dpb[inst->cur].bot & 0x3ffff);
	if (inst->act_sps->scaling_present || inst->act_pps->scaling_present)
		h264_set_scaling(inst);
	h264_set_headers(inst);
	ret = h264_parse_slice_tail(inst, true);
	if (ret) {
		mtk_vdec_err(inst->ctx, "H.264 slice header tail: %d", ret);
		/* the frame store is taken: decode what we can */
	}
	if (h264_ap_trace)
		pr_info("XDH264D pic %u slices %u type %u ref %u frame_num %u poc %d/%d slot %d qp %d\n",
			inst->frm_cnt, inst->au_count, sh->slice_type, sh->nal_ref_idc,
			sh->frame_num, inst->dpb[inst->cur].top, inst->dpb[inst->cur].bot,
			inst->cur, 26 + inst->act_pps->pic_init_qp_minus26 + sh->qp_delta);
	h264_dec_start(inst);
	done = h264_wait(inst);
	if (vdec_regdump_due()) {
		pr_info("vdecdump h264ap pic %u y %llx c %llx mv %llx pred %llx done %u\n",
			inst->frm_cnt, (u64)fb->base_y.dma_addr, (u64)fb->base_c.dma_addr,
			(u64)inst->mv[inst->cur].dma_addr, (u64)inst->pred.dma_addr, done);
		vdec_regdump_some(inst->ctx, "h264ap", 0x6f | BIT(11));
	}
	h264_finish(inst);
	return 0;
drop:
	h264_push_free(inst, fb);
	return ret;
}

static int vdec_h264_ap_decode(void *h, struct mtk_vcodec_mem *bs, struct vdec_fb *fb,
			       bool *res_chg)
{
	struct vdec_h264_ap_inst *inst = h;
	struct h264_peek pk;
	const u8 *p;
	u32 n, i, start, end;
	int ret = 0;

	*res_chg = false;
	if (!bs) {
		/* flush: the picture gathered, then everything held */
		h264_decode_au(inst);
		h264_bump_all(inst);
		for (i = 0; i < H264_DPB; i++) {
			inst->dpb[i].ref = REF_NONE;
			inst->dpb[i].output = false;
			h264_slot_check(inst, i);
		}
		inst->have_start = false;
		return 0;
	}

	p = bs->va;
	n = bs->size;
	for (i = 0; i + 3 <= n; ) {
		u8 type;

		if (p[i] || p[i + 1] || p[i + 2] != 1) {
			i++;
			continue;
		}
		start = i + 3;
		for (end = start; end + 3 <= n; end++)
			if (!p[end] && !p[end + 1] && (p[end + 2] == 1 ||
			    (!p[end + 2] && end + 3 < n && p[end + 3] == 1)))
				break;
		if (end + 3 > n)
			end = n;
		i = end;
		if (end <= start + 1)
			continue;
		type = p[start] & 0x1f;
		if (type == 1 || type == 5) {
			ret = h264_peek(inst, p + start, end - start, &pk);
			if (ret) {
				mtk_vdec_err(inst->ctx, "H.264 slice: %d", ret);
				continue;
			}
			if (inst->au_slices && h264_new_picture(&inst->au_first, &pk))
				h264_decode_au(inst);
			if (!inst->au_slices) {
				if (!fb || !inst->bufs_valid)
					continue;
				inst->au_fb = fb;
				inst->au_first = pk;
				inst->au_count = 0;
				fb = NULL;
			}
			inst->au_count++;
			ret = h264_gather(inst, p + start, end - start);
			if (ret)
				goto out;
			continue;
		}
		/* any other NAL ends the picture being gathered */
		if (type >= 6 && type <= 18)
			h264_decode_au(inst);
		switch (type) {
		case 7: {
			const struct h264_sps *s;
			u32 id;

			ret = h264_parse_sps(inst, p + start + 1, end - start - 1, &id);
			if (ret)
				goto out;
			/* a new size takes new capture buffers */
			s = &inst->sps[id];
			if (!inst->bufs_valid || s->mb_w * 16 != inst->pic.buf_w ||
			    ALIGN(h264_frame_h(s), 32) != inst->pic.buf_h ||
			    s->mb_w * 16 - s->crop[0] - s->crop[1] != inst->pic.pic_w ||
			    h264_frame_h(s) - s->crop[2] - s->crop[3] != inst->pic.pic_h) {
				ret = h264_set_geometry(inst, s);
				if (ret)
					goto out;
				*res_chg = true;
				h264_push_free(inst, fb);
				return 0;
			}
			break;
		}
		case 8:
			ret = h264_parse_pps(inst, p + start + 1, end - start - 1);
			if (ret)
				goto out;
			break;
		default:
			break;
		}
	}
out:
	/* a capture buffer no picture took goes straight back */
	h264_push_free(inst, fb);
	return ret;
}

static int vdec_h264_ap_get_param(void *h, enum vdec_get_param_type type, void *out)
{
	struct vdec_h264_ap_inst *inst = h;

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
		if (inst->free_head == inst->free_tail) {
			*(struct vdec_fb **)out = NULL;
			break;
		}
		*(struct vdec_fb **)out = inst->free_q[inst->free_head];
		inst->free_head = (inst->free_head + 1) % ARRAY_SIZE(inst->free_q);
		break;
	case GET_PARAM_PIC_INFO:
		*(struct vdec_pic_info *)out = inst->pic;
		break;
	case GET_PARAM_CROP_INFO: {
		struct v4l2_rect *cr = out;
		const struct h264_sps *s = inst->act_sps;

		cr->left = s ? s->crop[0] : 0;
		cr->top = s ? s->crop[2] : 0;
		cr->width = inst->pic.pic_w;
		cr->height = inst->pic.pic_h;
		break;
	}
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = H264_DPB;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static void vdec_h264_ap_deinit(void *h)
{
	struct vdec_h264_ap_inst *inst = h;

	h264_free_bufs(inst);
	if (inst->pred.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->pred);
	if (inst->bs.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->bs);
	kvfree(inst->sps);
	kvfree(inst->pps);
	kfree(inst);
}

static int vdec_h264_ap_init(struct mtk_vcodec_dec_ctx *ctx)
{
	void __iomem **rb = ctx->dev->reg_base;
	struct vdec_h264_ap_inst *inst;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;
	inst->ctx = ctx;
	inst->misc = mtk_vcodec_get_reg_addr(rb, VDEC_MISC);
	inst->ld = mtk_vcodec_get_reg_addr(rb, VDEC_LD);
	inst->top = mtk_vcodec_get_reg_addr(rb, VDEC_TOP);
	inst->cm = mtk_vcodec_get_reg_addr(rb, VDEC_CM);
	inst->ad = mtk_vcodec_get_reg_addr(rb, VDEC_AD);
	inst->av = mtk_vcodec_get_reg_addr(rb, VDEC_AV);
	inst->pp = mtk_vcodec_get_reg_addr(rb, VDEC_PP);
	inst->sps = kvcalloc(H264_MAX_SPS, sizeof(*inst->sps), GFP_KERNEL);
	inst->pps = kvcalloc(H264_MAX_PPS, sizeof(*inst->pps), GFP_KERNEL);
	inst->pred.size = H264_PRED_SZ;
	if (!inst->misc || !inst->ld || !inst->top || !inst->cm || !inst->ad || !inst->av ||
	    !inst->sps || !inst->pps || mtk_vcodec_mem_alloc(ctx, &inst->pred)) {
		vdec_h264_ap_deinit(inst);
		return -ENOMEM;
	}
	inst->cur = -1;
	inst->max_lt_idx = -1;
	ctx->ap_driven = true;
	ctx->drv_handle = inst;
	return 0;
}

const struct vdec_common_if vdec_h264_ap_if = {
	.init		= vdec_h264_ap_init,
	.decode		= vdec_h264_ap_decode,
	.get_param	= vdec_h264_ap_get_param,
	.deinit		= vdec_h264_ap_deinit,
};
