/* SPDX-License-Identifier: GPL-2.0 */
/*
 * H.264 FMO for a decoder that knows only raster slices: each slice of a
 * slice group is cut into its runs of consecutive macroblocks, and every run
 * becomes a slice of its own. Exact only when no macroblock has a neighbour
 * in the same slice but another run; anything else is refused.
 */
#ifndef _VDEC_H264_FMO_H_
#define _VDEC_H264_FMO_H_

#define H264_FMO_MAX_GROUPS	8

struct h264_fmo_params {
	/* sequence */
	u32 mb_w, mb_h;
	u32 log2_max_frame_num;
	u32 poc_type;
	u32 log2_max_poc_lsb;
	bool delta_pic_order_always_zero;
	bool frame_mbs_only;
	/* picture */
	u32 num_groups;
	u32 map_type;
	u32 run_length[H264_FMO_MAX_GROUPS];		/* type 0 */
	u32 top_left[H264_FMO_MAX_GROUPS];		/* type 2 */
	u32 bottom_right[H264_FMO_MAX_GROUPS];
	bool cabac;
	bool bottom_field_pic_order;
	u32 num_ref_idx_def;
	bool weighted_pred;
	s32 pic_init_qp;
	bool deblock_ctrl;
	bool redundant_pic_cnt;
	bool transform_8x8;
};

/* Called once per run with an escaped NAL unit (header byte included). */
typedef int (*h264_fmo_emit_t)(void *ctx, const u8 *nal, u32 n, u32 first_mb);

/* Parses the PPS slice-group fields after num_slice_groups_minus1. */
int h264_fmo_parse_groups(struct h264_fmo_params *fp, u32 num_groups,
			  u32 (*ue)(void *r), void *r);

int h264_fmo_split(const struct h264_fmo_params *fp, const u8 *nal, u32 n,
		   h264_fmo_emit_t emit, void *ctx);

#endif
